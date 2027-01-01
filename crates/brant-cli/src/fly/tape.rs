//! Keeps all that the autopilot is given on a mission, so that a microcontroller can fly on the same, and what it made of each
//! step.

use brant_board::{
    ArmingSettings, ControllerSettings, EstimatorSettings, FenceSettings, GuidanceSettings, HeadingSettings,
    InsSettings, Item, LONGEST_ITEM, LateMeasurements, LimitSettings, Measured, Plain, Sensors, Settings, StepValues,
    ToldPosition, VehicleSettings, write_item,
};
use brant_flight::{AttitudeTuning, CommanderStatus, Fences, aerosonde, x500};
use strapdown::uom::si::angle::degree;
use strapdown::uom::si::f64::Angle;
use strapdown::{Geodetic, HeadingOrigin, Micros, NavSolution, PositionOrigin, SensorEvent, StartState};
use strapdown_cli::config::{BlocksConfig, EstimatorKind, LateMeasurements as Late, Scheme};
use strapdown_cli::magnetic_field::earth_magnetic_field;

use super::error::{FlightError, Section};
use super::flight_record::ActuatorSettings;
use super::gains;
use super::mission::Briefing;
use super::world;
use super::world::Start;
use crate::config::{ControllerConfig, EstimatorConfig, FlightConfig, VehicleKind};

/// From a start whose heading is known no better than this, an estimator with `heading_search` tries several.
const MOST_HEADING_DEG: f64 = 22.5;

/// What the autopilot was given on a mission, and what it made of it.
#[derive(Debug)]
pub(crate) struct Recorded {
    /// The record, as the program on the chip reads it.
    pub(crate) record: Vec<u8>,
    /// What came of each step.
    pub(crate) steps: Vec<StepValues>,
}

/// Runs along with a mission.
#[derive(Debug, Default)]
pub(super) struct Tape {
    fences: Vec<Item>,
    items: Vec<u8>,
    steps: Vec<StepValues>,
    start: Option<StartState>,
    /// Whether something came that a chip can't be given.
    is_spoiled: bool,
}

impl Plain for ActuatorSettings {
    fn plain(&self) -> [f64; 4] {
        match self {
            Self::Multirotor(speeds) => speeds.plain(),
            Self::FixedWing(actuators) => actuators.plain(),
            Self::PropellerBoat(speeds) => [speeds.left.value, speeds.right.value, 0.0, 0.0],
        }
    }
}

impl Tape {
    /// The fences of the mission, before the first step.
    pub(super) fn keep_fences(&mut self, fences: &Fences) {
        self.fences = fences
            .iter()
            .map(|fence| Item::Fence(FenceSettings::of(fence)))
            .collect();
    }

    /// What the autopilot is given for its step at the time `now`.
    pub(super) fn give(&mut self, now: Micros, events: &[SensorEvent]) {
        for event in events {
            match Measured::try_from(event) {
                Ok(measured) => self.add(&Item::Event(measured)),
                Err(_) => self.is_spoiled = true,
            }
        }
        self.add(&Item::Step(now.0));
    }

    /// What it made of that.
    pub(super) fn take(
        &mut self,
        now: Micros,
        status: &CommanderStatus,
        actuators: [f64; 4],
        solution: Option<&NavSolution>,
    ) {
        self.steps.push(StepValues::new(now, status, actuators, solution));
    }

    /// The bytes that came over the line after that.
    pub(super) fn hear(&mut self, bytes: &[u8]) {
        for item in Item::lines(bytes) {
            self.add(&item);
        }
    }

    /// Where the estimator of the flight began.
    pub(super) const fn begin(&mut self, start: StartState) {
        self.start = Some(start);
    }

    fn add(&mut self, item: &Item) {
        match write_item(item, &mut [0; LONGEST_ITEM]) {
            Ok(bytes) => self.items.extend_from_slice(bytes),
            Err(_) => self.is_spoiled = true,
        }
    }

    /// The whole record, which begins with the `settings`.
    pub(super) fn finish(self, mut settings: Settings, config: &FlightConfig) -> Result<Recorded, FlightError> {
        const WHAT: &str = "the program for a board doesn't take in what one of these sensors measures";
        let refuse = || Section::new("[sensors]").refuse(WHAT);
        if let Some(start) = self.start
            && config.estimator.mag
        {
            settings.estimator.field_in_flight = Some(field_at(&start.position, config)?);
        }
        let mut whole = Self {
            is_spoiled: self.is_spoiled,
            ..Self::default()
        };
        whole.add(&Item::Settings(settings));
        for fence in &self.fences {
            whole.add(fence);
        }
        whole.items.extend(self.items);
        if whole.is_spoiled {
            return Err(refuse());
        }
        Ok(Recorded {
            record: whole.items,
            steps: self.steps,
        })
    }
}

/// The magnetic field of the Earth at `position`, in tesla.
fn field_at(
    position: &strapdown::Vec3<strapdown::Ecef, strapdown::Position>,
    config: &FlightConfig,
) -> Result<[f64; 3], FlightError> {
    let date = world::simulator_source(&config.source)?.date;
    let field = earth_magnetic_field(position, world::date(date)?);
    let field = field.map_err(|error| Section::new("[source]").refuse(error))?;
    Ok((*field.si()).into())
}

/// What the autopilot for `config` is told before a mission that begins at `start`.
pub(super) fn settings(config: &FlightConfig, start: &Start, briefing: &Briefing) -> Result<Settings, FlightError> {
    let estimator = EstimatorSetupForABoard::of(config)?.settings(config, start, briefing)?;
    let (vehicle, usual) = match config.vehicle.kind() {
        VehicleKind::Multirotor => (
            VehicleSettings::of_multirotor(&gains::multirotor(&config.vehicle)),
            x500::TUNING,
        ),
        VehicleKind::FixedWing => (
            VehicleSettings::of_fixed_wing(&gains::fixed_wing(&config.vehicle)),
            aerosonde::TUNING,
        ),
    };
    let heights = briefing.fences.height_limits();
    Ok(Settings {
        vehicle,
        controller: controller(&config.controller, &usual)?,
        guidance: GuidanceSettings::of(&briefing.law),
        estimator,
        arming: arming(config, briefing),
        origin: plain_place(&start.place),
        heights_m: [heights.floor(), heights.ceiling()].map(|height| height.map(|height| height.value)),
    })
}

fn arming(config: &FlightConfig, briefing: &Briefing) -> ArmingSettings {
    let Briefing {
        start,
        health_limits,
        lost_limits,
        ..
    } = briefing;
    ArmingSettings {
        to_take_off: LimitSettings::of(health_limits),
        to_go_on: LimitSettings::of(&lost_limits.uncertainty),
        lasting_us: lost_limits.lasting.0,
        most_imu_noise: config.arming.most_noise(),
        needs_barometer: config.estimator.baro,
        position: match &start.position_from {
            PositionOrigin::Stated(stated) => Some(ToldPosition {
                place: plain_place(&stated.place),
                sigma: stated.sigma.value,
            }),
            _ => None,
        },
        heading: match &start.heading_from {
            HeadingOrigin::Stated(stated) => HeadingSettings::Told {
                heading: stated.heading.value,
                sigma: stated.sigma.value,
            },
            HeadingOrigin::EarthRate => HeadingSettings::EarthRate,
            _ => HeadingSettings::Magnetometer,
        },
    }
}

fn plain_place(place: &Geodetic) -> [f64; 3] {
    [place.latitude().value, place.longitude().value, place.height().value]
}

fn controller(config: &ControllerConfig, usual: &AttitudeTuning) -> Result<ControllerSettings, FlightError> {
    let AttitudeTuning {
        attitude,
        rate,
        integral,
    } = gains::tuning(config, usual)?;
    Ok(match config {
        ControllerConfig::Geometric { .. } => ControllerSettings::Geometric { attitude, rate },
        ControllerConfig::Pid { .. } => ControllerSettings::Pid {
            attitude,
            rate,
            integral,
        },
    })
}

/// The settings of an estimator that the program for a board can make.
struct EstimatorSetupForABoard(EstimatorConfig);

impl EstimatorSetupForABoard {
    /// Refuses what that program has no filter for.
    fn of(config: &FlightConfig) -> Result<Self, FlightError> {
        let section = Section::new("[estimator]");
        let sensors = config.sensors_on_board();
        if sensors.receivers() > 1 || sensors.imu.len() > 1 {
            let problem = "the program for a board is for one IMU and one GNSS receiver";
            return Err(Section::new("[sensors]").refuse(problem));
        }
        let setup = super::EstimatorSetup::of(config, None);
        let [estimator] = <[EstimatorConfig; 1]>::try_from(setup.settings())
            .map_err(|_| section.refuse("the program for a board is for one IMU"))?;
        let is_more = estimator.scheme != Scheme::Single
            || estimator.blocks != BlocksConfig::NONE
            || estimator.own_states.is_some()
            || estimator.imu_calibration
            || estimator.standstill;
        let reasons = [
            (
                estimator.kind != EstimatorKind::Ekf,
                "the program for a board has only the extended Kalman filter, `ekf`",
            ),
            (
                is_more,
                "the program for a board has no `scheme`, `blocks`, `imu_calibration` or `standstill`",
            ),
            (
                !estimator.baro && !estimator.mag && !estimator.airspeed,
                "the program for a board needs `baro`, `mag` or `airspeed`",
            ),
        ];
        reasons
            .iter()
            .find(|(is_so, _)| *is_so)
            .map_or(Ok(Self(estimator)), |(_, reason)| Err(section.refuse(reason)))
    }

    fn settings(
        &self,
        config: &FlightConfig,
        start: &Start,
        briefing: &Briefing,
    ) -> Result<EstimatorSettings, FlightError> {
        let section = Section::new("[estimator]");
        let estimator = &self.0;
        let ins = estimator.ins_config().map_err(|error| section.refuse(error))?;
        let sigmas = &briefing.start_sigmas;
        let most = Angle::new::<degree>(MOST_HEADING_DEG);
        if estimator.heading_search
            && matches!(&briefing.start.heading_from, HeadingOrigin::Stated(stated) if stated.sigma > most)
        {
            return Err(section.refuse("heading_search: the program for a board tries only one heading"));
        }
        Ok(EstimatorSettings {
            ins: InsSettings::of(&ins)
                .ok_or_else(|| section.refuse("it has a setting that the program for a board doesn't know"))?,
            field_at_rest: field_at(&start.place.to_ecef(), config)?,
            field_in_flight: None,
            bias_sigmas: [
                sigmas.accel_bias.value,
                sigmas.gyro_bias.value,
                sigmas.baro_bias.value,
                sigmas.mag_bias.value,
            ],
            gnss_scale: estimator.gnss_scale,
            sensors: Sensors {
                baro: estimator.baro,
                mag: estimator.mag,
                airspeed: estimator.airspeed,
            },
            late: match estimator.late_measurements {
                Late::Rollback => LateMeasurements::Rollback,
                Late::DelayedHorizon => LateMeasurements::DelayedHorizon,
                Late::Unused => {
                    return Err(section.refuse("late_measurements: the program for a board can't leave them out"));
                }
            },
        })
    }
}
