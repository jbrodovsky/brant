//! The estimator of a flight: one for each IMU, and the choice between them if there are several.

use std::iter;

use brant_flight::{LocalAlignment, OutsideLimits};
use strapdown::uom::si::f64::Length;
use strapdown::{
    Aligner, Alignment, AngularRate, Body, Estimator, ExcessNoise, ImuId, ImuTrouble, InsNoise, LocalNavigator,
    MeasurementReport, Micros, NavError, NavSolution, NotAligned, PlanarNavigator, PositionOrigin, RedundancyConfig,
    RedundantAlignment, RedundantIns, SensorEvent, StartState, Vec3,
};
use strapdown_cli::config::{Date, Scheme};
use strapdown_cli::replay::{AnyIns, AnyScheme};

use super::error::{FlightError, Section};
use super::link::LeavesOut;
use super::recorder;
use super::sensors::MOST_RECEIVERS;
use crate::config::{EstimatorConfig, FlightConfig, ImuKey, SensorsConfig};
use crate::imu_noise::{ImuNoise, ImuNoiseRecord};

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
    pub(super) fn alike(start: &StartState, imus: usize) -> Self {
        let start = ImuStart {
            state: *start,
            noise: None,
        };
        Self {
            first: start,
            spares: vec![start; imus.saturating_sub(1)],
        }
    }

    /// The noise that the estimators with these `settings` are told, one for each IMU.
    pub(super) fn noise(&self, settings: &[EstimatorConfig]) -> Result<ImuNoiseRecord, NavError> {
        let starts = iter::once(&self.first).chain(&self.spares);
        let imus = (0..).map(ImuId).zip(settings).zip(starts);
        let noise = imus.map(|((imu, settings), start)| ImuNoise::new(imu, settings, start.noise.as_ref()));
        Ok(ImuNoiseRecord {
            time: self.first.state.time,
            imus: noise.collect::<Result<_, _>>()?,
        })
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
    /// In a frame that is nowhere on the Earth.
    Local(Box<LocalAlignment>),
}

impl AnyAligner {
    /// Of an alignment for each IMU.
    pub(super) fn new(alignments: Vec<Alignment>) -> Result<Self, NavError> {
        const WRONG_NUMBER: NavError = NavError::Invalid { what: "number of imus" };
        let mut alignments = alignments.into_iter();
        let one = alignments.next().ok_or(WRONG_NUMBER)?;
        let spares: Vec<_> = alignments.collect();
        Ok(match spares.len() {
            0 => Self::One(Box::new(one)),
            1 => Self::Two(Box::new(RedundantAlignment::new(
                one,
                spares.try_into().map_err(|_| WRONG_NUMBER)?,
            ))),
            _ => Self::Three(Box::new(RedundantAlignment::new(
                one,
                spares.try_into().map_err(|_| WRONG_NUMBER)?,
            ))),
        })
    }
}

impl Aligner for AnyAligner {
    type Start = Starts;

    fn handle(&mut self, event: &SensorEvent) -> Result<(), NavError> {
        match self {
            Self::One(alignment) => alignment.handle(event),
            Self::Two(alignment) => alignment.handle(event),
            Self::Three(alignment) => alignment.handle(event),
            Self::Local(alignment) => alignment.handle(event),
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
            Self::Local(alignment) => Starts::alike(&alignment.start(now)?, 1),
        })
    }

    fn start_over(&mut self) {
        match self {
            Self::One(alignment) => alignment.start_over(),
            Self::Two(alignment) => alignment.start_over(),
            Self::Three(alignment) => alignment.start_over(),
            Self::Local(alignment) => alignment.start_over(),
        }
    }

    fn start_over_after(&mut self, end: &NavSolution) {
        match self {
            Self::One(alignment) => alignment.start_over_after(end),
            Self::Two(alignment) => alignment.start_over_after(end),
            Self::Three(alignment) => alignment.start_over_after(end),
            Self::Local(alignment) => alignment.start_over_after(end),
        }
    }

    fn take_positions_from(&mut self, origin: PositionOrigin) {
        match self {
            Self::One(alignment) => alignment.take_positions_from(origin),
            Self::Two(alignment) => alignment.take_positions_from(origin),
            Self::Three(alignment) => alignment.take_positions_from(origin),
            Self::Local(alignment) => alignment.take_positions_from(origin),
        }
    }

    fn position_from(&self) -> PositionOrigin {
        match self {
            Self::One(alignment) => alignment.position_from(),
            Self::Two(alignment) => alignment.position_from(),
            Self::Three(alignment) => alignment.position_from(),
            Self::Local(alignment) => alignment.position_from(),
        }
    }

    fn excess_noise(&self) -> Option<(ImuId, ExcessNoise)> {
        match self {
            Self::One(alignment) => Aligner::excess_noise(alignment.as_ref()),
            Self::Two(alignment) => alignment.excess_noise(),
            Self::Three(alignment) => alignment.excess_noise(),
            Self::Local(alignment) => Aligner::excess_noise(alignment.as_ref()),
        }
    }
}

/// The estimator for the IMUs that the vehicle has.
#[derive(Clone, Debug)]
pub(super) enum Navigation {
    /// It is nothing but the one estimator, so a flight with one IMU is as if there was no choice.
    One(Box<AnyIns>),
    /// Several of them that share an IMU, with several GNSS receivers.
    Several(Box<AnyScheme>),
    Two(Box<RedundantIns<AnyIns, 1>>),
    Three(Box<RedundantIns<AnyIns, 2>>),
    /// In three dimensions, nowhere on the Earth.
    Local(Box<LocalNavigator>),
    /// On a plane that is nowhere on the Earth.
    Planar(Box<PlanarNavigator>),
}

impl Navigation {
    /// The estimators with these `settings`, one for each IMU, that begin at `starts`.
    pub(super) fn new(settings: &[EstimatorConfig], starts: &Starts, date: Option<Date>) -> Result<Self, NavError> {
        let make = |settings: &EstimatorConfig, start: &ImuStart| {
            AnyIns::new(&with_noise(settings, start.noise.as_ref()), &start.state, date)
        };
        let config = RedundancyConfig::default();
        let first = &starts.first;
        match (settings, starts.spares.as_slice()) {
            ([one], []) if one.scheme != Scheme::Single => {
                let config = with_noise(one, first.noise.as_ref());
                Ok(Self::Several(Box::new(AnyScheme::new(&config, &first.state, date)?)))
            }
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
            Self::One(_) | Self::Several(_) | Self::Local(_) | Self::Planar(_) => ImuId::FIRST,
            Self::Two(ins) => ins.selected(),
            Self::Three(ins) => ins.selected(),
        }
    }

    /// What is wrong with an IMU, if it is known.
    pub(super) fn trouble(&self, imu: ImuId) -> Option<ImuTrouble> {
        match self {
            Self::One(_) | Self::Several(_) | Self::Local(_) | Self::Planar(_) => None,
            Self::Two(ins) => ins.trouble(imu),
            Self::Three(ins) => ins.trouble(imu),
        }
    }

    fn estimator(&self) -> &dyn Estimator {
        match self {
            Self::One(ins) => ins.as_ref(),
            Self::Several(ins) => ins.as_ref(),
            Self::Two(ins) => ins.as_ref(),
            Self::Three(ins) => ins.as_ref(),
            Self::Local(navigator) => navigator.as_ref(),
            Self::Planar(navigator) => navigator.as_ref(),
        }
    }

    fn estimator_mut(&mut self) -> &mut dyn Estimator {
        match self {
            Self::One(ins) => ins.as_mut(),
            Self::Several(ins) => ins.as_mut(),
            Self::Two(ins) => ins.as_mut(),
            Self::Three(ins) => ins.as_mut(),
            Self::Local(navigator) => navigator.as_mut(),
            Self::Planar(navigator) => navigator.as_mut(),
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

impl LeavesOut for Navigation {
    fn receivers_left_out(&self) -> [Option<Micros>; 3] {
        match self {
            Self::Several(ins) => [0, 1, 2].map(|receiver| ins.left_out_since(receiver)),
            _ => [None; 3],
        }
    }
}

/// What the estimators of a vehicle are made of, one for each of its IMUs.
#[derive(Clone, Debug)]
pub(super) struct EstimatorSetup<'a> {
    /// The settings of the one for the first IMU.
    pub(super) config: &'a EstimatorConfig,
    /// What of them holds for every IMU.
    pub(super) for_every_imu: &'a [ImuKey],
    /// All sensors on board.
    pub(super) sensors: SensorsConfig,
    /// The day, for the Earth's magnetic field. There is none in a local frame.
    pub(super) date: Option<Date>,
}

impl<'a> EstimatorSetup<'a> {
    /// That of a flight on `date`.
    pub(super) fn of(config: &'a FlightConfig, date: Option<Date>) -> Self {
        Self {
            config: &config.estimator,
            for_every_imu: &config.for_every_imu,
            sensors: config.sensors_on_board(),
            date,
        }
    }

    /// The settings for the estimator of each IMU.
    pub(super) fn settings(&self) -> Vec<EstimatorConfig> {
        self.sensors.estimators(self.config, self.for_every_imu)
    }

    /// Refuses a name that the plots can't show.
    pub(super) fn check_name(&self) -> Result<(), FlightError> {
        let section = Section::new("[estimator]");
        let name = self.config.name();
        if name.trim().is_empty() {
            return Err(section.refuse("name: it is empty"));
        }
        if recorder::OTHER_LINES.contains(&name) {
            return Err(section.refuse(format!("name: the plots have another line called `{name}`")));
        }
        Ok(())
    }

    /// What the autopilot believes of the messages from outside. The further GNSS receivers of the vehicle are none.
    pub(super) fn outside(&self) -> OutsideLimits {
        OutsideLimits {
            more_receivers: self.sensors.receivers().saturating_sub(1),
            ..OutsideLimits::default()
        }
    }

    /// Refuses several navigators for a vehicle that lacks the sensors for them.
    pub(super) fn check_scheme(&self) -> Result<(), FlightError> {
        let scheme = self.config.scheme;
        let fewest = match scheme {
            Scheme::Single => return Ok(()),
            Scheme::Cascaded => 2,
            Scheme::Federated => MOST_RECEIVERS,
        };
        let (section, name) = (Section::new("[estimator]"), scheme.name());
        let receivers = self.sensors.receivers();
        if receivers < fewest {
            return Err(section.refuse(format!(
                "scheme: `{name}` needs {fewest} GNSS receivers, and the vehicle has {receivers}. Say so with `receivers` in \
                 `[sensors.gnss]`"
            )));
        }
        if self.sensors.imu.len() > 1 {
            return Err(section.refuse(format!(
                "scheme: `{name}` is for one IMU. With several, each has a navigator of its own already"
            )));
        }
        Ok(())
    }

    /// The noise that the estimators are told which [`make`](Self::make) makes.
    pub(super) fn noise(&self, start: &StartState) -> Result<ImuNoiseRecord, FlightError> {
        let settings = self.settings();
        let noise = Starts::alike(start, settings.len()).noise(&settings);
        noise.map_err(|error| Section::new("[estimator]").refuse(error))
    }

    /// The estimators, which all begin at `start`.
    pub(super) fn make(&self, start: &StartState) -> Result<Navigation, FlightError> {
        self.check_name()?;
        self.check_scheme()?;
        let section = Section::new("[estimator]");
        for (sensor, is_used, exists) in [
            ("baro", self.config.baro, self.sensors.baro.is_some()),
            ("mag", self.config.mag, self.sensors.mag.is_some()),
            ("airspeed", self.config.airspeed, self.sensors.airspeed.is_some()),
        ] {
            if is_used && !exists {
                return Err(section.refuse(format!("{sensor}: `[sensors]` has no such sensor")));
            }
        }
        let settings = self.settings();
        let starts = Starts::alike(start, settings.len());
        Navigation::new(&settings, &starts, self.date).map_err(|error| section.refuse(error))
    }
}

#[cfg(test)]
mod tests {
    use std::path::Path;

    use strapdown::StateLayout;

    use crate::fly::Sources;
    use crate::fly::made_up;
    use crate::fly::world::{estimator_start, start_sigmas};
    use crate::states;

    use super::*;

    /// The states of the filters that a flight with this config runs with, IMU by IMU.
    fn layouts_of(config: &FlightConfig) -> Vec<StateLayout> {
        let start = estimator_start(
            &made_up::moment(0).truth.state,
            &made_up::plane(),
            Sources::All,
            start_sigmas(),
        );
        let date = Date {
            year: 2026,
            month: 6,
            day: 21,
        };
        let navigation = EstimatorSetup::of(config, Some(date)).make(&start).unwrap();
        let of_imu = |imu: u8| match &navigation {
            Navigation::One(ins) => (imu == 0).then(|| ins.layout()),
            Navigation::Two(ins) => ins.estimator(ImuId(imu)).map(AnyIns::layout),
            Navigation::Three(ins) => ins.estimator(ImuId(imu)).map(AnyIns::layout),
            Navigation::Several(_) | Navigation::Local(_) | Navigation::Planar(_) => None,
        };
        (0..3).filter_map(of_imu).collect()
    }

    /// Whoever asks which states there are gets those of the filters that fly, for one IMU and for several.
    #[test]
    fn the_states_that_are_told_are_those_of_the_filters_that_run() {
        let folder = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples");
        for (name, imus) in [("multirotor", 1), ("fixed-wing", 1), ("three-imus", 3)] {
            let mut config = FlightConfig::read(&folder.join(name).with_extension("toml")).unwrap();
            for imu_calibration in [false, true] {
                config.estimator.imu_calibration = imu_calibration;
                let told = states::of_a_flight(&config).unwrap();
                let real = layouts_of(&config);
                assert_eq!((told.len(), real.len()), (imus, imus), "{name}");
                for (told, real) in told.iter().zip(&real) {
                    let told: Vec<_> = (told.filter.states.iter())
                        .map(|state| (state.index, state.block, state.component, state.unit))
                        .collect();
                    let real: Vec<_> = (real.states())
                        .map(|state| (state.index, state.block.name(), state.component, state.unit))
                        .collect();
                    assert_eq!(told, real, "{name}");
                }
            }
        }
    }
}
