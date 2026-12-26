//! The estimator of a flight: one for each IMU, and the choice between them if there are several.

use strapdown::uom::si::f64::Length;
use strapdown::{
    Aligner, Alignment, AngularRate, Body, Estimator, ExcessNoise, ImuId, ImuTrouble, InsNoise, MeasurementReport,
    Micros, NavError, NavSolution, NotAligned, PositionOrigin, RedundancyConfig, RedundantAlignment, RedundantIns,
    SensorEvent, StartState, Vec3,
};
use strapdown_cli::config::Date;
use strapdown_cli::replay::AnyIns;

use super::error::{FlightError, Section};
use super::recorder;
use crate::config::{EstimatorConfig, FlightConfig};

/// What the estimators begin with, one for each IMU.
#[derive(Clone, Debug)]
pub(super) struct Starts {
    first: ImuStart,
    spares: Vec<ImuStart>,
}

/// What the estimator of one IMU begins with.
#[derive(Clone, Copy, Debug)]
struct ImuStart {
    state: StartState,
    /// The noise of the IMU, if it was measured.
    noise: Option<InsNoise>,
}

impl AsRef<StartState> for Starts {
    fn as_ref(&self) -> &StartState {
        &self.first.state
    }
}

impl Starts {
    fn of_several<const SPARES: usize>(
        alignment: &RedundantAlignment<SPARES>,
        now: Micros,
    ) -> Result<Self, NotAligned> {
        let start = alignment.start(now)?;
        // An IMU that isn't noisier has the stated noise here, which changes nothing.
        let of = |imu: ImuId, state: &StartState| ImuStart {
            state: *state,
            noise: alignment.noise_of(imu),
        };
        let spares = (1..).map(ImuId).zip(&start.spares);
        Ok(Self {
            first: of(ImuId::FIRST, &start.first),
            spares: spares.map(|(imu, state)| of(imu, state)).collect(),
        })
    }

    /// The same for all, for estimators that aren't told anything of the biases.
    fn alike(start: &StartState, imus: usize) -> Self {
        let start = ImuStart {
            state: *start,
            noise: None,
        };
        Self {
            first: start,
            spares: vec![start; imus.saturating_sub(1)],
        }
    }
}

/// The `settings` with a noise that was measured.
fn with_noise(settings: &EstimatorConfig, noise: Option<&InsNoise>) -> EstimatorConfig {
    let mut settings = settings.clone();
    if let Some(noise) = noise {
        settings.accel_noise_m_s2_per_sqrt_hz = Some(noise.accel.si());
        settings.gyro_noise_rad_s_per_sqrt_hz = Some(noise.gyro.si());
    }
    settings
}

/// The alignment for the IMUs that the vehicle has.
#[derive(Clone, Debug)]
pub(super) enum AnyAligner {
    One(Box<Alignment>),
    Two(Box<RedundantAlignment<1>>),
    Three(Box<RedundantAlignment<2>>),
}

impl AnyAligner {
    /// Of an alignment for each IMU.
    pub(super) fn new(alignments: Vec<Alignment>) -> Result<Self, NavError> {
        let invalid = NavError::Invalid { what: "number of imus" };
        let mut alignments = alignments.into_iter();
        let first = alignments.next().ok_or(invalid)?;
        let spares: Vec<_> = alignments.collect();
        if spares.is_empty() {
            return Ok(Self::One(Box::new(first)));
        }
        let spares = match <[Alignment; 1]>::try_from(spares) {
            Ok(spare) => return Ok(Self::Two(Box::new(RedundantAlignment::new(first, spare)))),
            Err(spares) => spares,
        };
        let spares = spares.try_into().map_err(|_| invalid)?;
        Ok(Self::Three(Box::new(RedundantAlignment::new(first, spares))))
    }
}

impl Aligner for AnyAligner {
    type Start = Starts;

    fn handle(&mut self, event: &SensorEvent) -> Result<(), NavError> {
        match self {
            Self::One(alignment) => alignment.handle(event),
            Self::Two(alignment) => alignment.handle(event),
            Self::Three(alignment) => alignment.handle(event),
        }
    }

    fn start(&self, now: Micros) -> Result<Starts, NotAligned> {
        Ok(match self {
            Self::One(alignment) => Starts {
                first: ImuStart {
                    state: alignment.start(now)?,
                    noise: alignment.excess_noise().map(|_| alignment.noise()),
                },
                spares: Vec::new(),
            },
            Self::Two(alignment) => Starts::of_several(alignment, now)?,
            Self::Three(alignment) => Starts::of_several(alignment, now)?,
        })
    }

    fn start_over(&mut self) {
        match self {
            Self::One(alignment) => alignment.start_over(),
            Self::Two(alignment) => alignment.start_over(),
            Self::Three(alignment) => alignment.start_over(),
        }
    }

    fn take_positions_from(&mut self, origin: PositionOrigin) {
        match self {
            Self::One(alignment) => alignment.take_positions_from(origin),
            Self::Two(alignment) => alignment.take_positions_from(origin),
            Self::Three(alignment) => alignment.take_positions_from(origin),
        }
    }

    fn position_from(&self) -> PositionOrigin {
        match self {
            Self::One(alignment) => alignment.position_from(),
            Self::Two(alignment) => alignment.position_from(),
            Self::Three(alignment) => alignment.position_from(),
        }
    }

    fn excess_noise(&self) -> Option<(ImuId, ExcessNoise)> {
        match self {
            Self::One(alignment) => Aligner::excess_noise(alignment.as_ref()),
            Self::Two(alignment) => alignment.excess_noise(),
            Self::Three(alignment) => alignment.excess_noise(),
        }
    }
}

/// The estimator for the IMUs that the vehicle has.
#[derive(Clone, Debug)]
pub(super) enum Navigation {
    /// It is nothing but the one estimator, so a flight with one IMU is as if there was no choice.
    One(Box<AnyIns>),
    Two(Box<RedundantIns<AnyIns, 1>>),
    Three(Box<RedundantIns<AnyIns, 2>>),
}

impl Navigation {
    /// The estimators with these `settings`, one for each IMU, that begin at `starts`.
    pub(super) fn new(settings: &[EstimatorConfig], starts: &Starts, date: Date) -> Result<Self, NavError> {
        let make = |settings: &EstimatorConfig, start: &ImuStart| {
            AnyIns::new(&with_noise(settings, start.noise.as_ref()), &start.state, Some(date))
        };
        let config = RedundancyConfig::default();
        let first = &starts.first;
        match (settings, starts.spares.as_slice()) {
            ([one], []) => Ok(Self::One(Box::new(make(one, first)?))),
            ([one, two], [second]) => Ok(Self::Two(Box::new(RedundantIns::new(
                make(one, first)?,
                [make(two, second)?],
                config,
            )?))),
            ([one, two, three], [second, third]) => {
                let spares = [make(two, second)?, make(three, third)?];
                Ok(Self::Three(Box::new(RedundantIns::new(
                    make(one, first)?,
                    spares,
                    config,
                )?)))
            }
            _ => Err(NavError::Invalid { what: "number of imus" }),
        }
    }

    /// Which IMU the solution goes by.
    pub(super) fn selected(&self) -> ImuId {
        match self {
            Self::One(_) => ImuId::FIRST,
            Self::Two(ins) => ins.selected(),
            Self::Three(ins) => ins.selected(),
        }
    }

    /// What is wrong with an IMU, if it is known.
    pub(super) fn trouble(&self, imu: ImuId) -> Option<ImuTrouble> {
        match self {
            Self::One(_) => None,
            Self::Two(ins) => ins.trouble(imu),
            Self::Three(ins) => ins.trouble(imu),
        }
    }

    fn estimator(&self) -> &dyn Estimator {
        match self {
            Self::One(ins) => ins.as_ref(),
            Self::Two(ins) => ins.as_ref(),
            Self::Three(ins) => ins.as_ref(),
        }
    }

    fn estimator_mut(&mut self) -> &mut dyn Estimator {
        match self {
            Self::One(ins) => ins.as_mut(),
            Self::Two(ins) => ins.as_mut(),
            Self::Three(ins) => ins.as_mut(),
        }
    }
}

impl Estimator for Navigation {
    fn handle(&mut self, event: &SensorEvent, report: &mut dyn FnMut(MeasurementReport)) -> Result<(), NavError> {
        self.estimator_mut().handle(event, report)
    }

    fn solution(&self) -> NavSolution {
        self.estimator().solution()
    }

    fn advance(&mut self, now: Micros) -> Result<(), NavError> {
        self.estimator_mut().advance(now)
    }

    fn finish(&mut self, report: &mut dyn FnMut(MeasurementReport)) -> Result<(), NavError> {
        self.estimator_mut().finish(report)
    }

    fn lasting_position_error(&self) -> [Length; 3] {
        self.estimator().lasting_position_error()
    }

    fn rate(&self) -> Option<Vec3<Body, AngularRate>> {
        self.estimator().rate()
    }

    fn goes_by_imu(&self) -> bool {
        self.estimator().goes_by_imu()
    }
}

/// The estimator that `config` asks for, at `start`.
pub(super) fn estimator(config: &FlightConfig, start: &StartState) -> Result<Navigation, FlightError> {
    let section = Section::new("[estimator]");
    let name = config.estimator.name();
    if name.trim().is_empty() {
        return Err(section.refuse("name: it is empty"));
    }
    if recorder::OTHER_LINES.contains(&name) {
        return Err(section.refuse(format!("name: the plots have another line called `{name}`")));
    }
    let sensors = config.sensors_on_board();
    for (sensor, is_used, exists) in [
        ("baro", config.estimator.baro, sensors.baro.is_some()),
        ("mag", config.estimator.mag, sensors.mag.is_some()),
    ] {
        if is_used && !exists {
            return Err(section.refuse(format!("{sensor}: `[sensors]` has no such sensor")));
        }
    }
    let settings = sensors.estimators(&config.estimator, &config.for_every_imu);
    let starts = Starts::alike(start, settings.len());
    Navigation::new(&settings, &starts, config.source.date).map_err(|error| section.refuse(error))
}
