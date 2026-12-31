//! The simulated world of a flight: the wind, the sensors, and the vehicle in steady flight.

use std::path::Path;

use brant_flight::PathPoint;
use brant_world::{Surroundings, WorldError};
use strapdown::nalgebra::{UnitQuaternion, Vector3};
use strapdown::uom::si::f64::{Acceleration, Angle, AngularVelocity, Length, MagneticFluxDensity, Velocity};
use strapdown::uom::si::magnetic_flux_density::microtesla;
use strapdown::uom::si::{acceleration, angle, angular_velocity, length, velocity};
use strapdown::{
    Geodetic, LatitudeLongitude, LinearVelocity, Micros, Ned, Rot, SensorEvent, SensorSample, StartBiases, StartSigmas,
    StartState, TangentPlane, Vec3, earth_rate,
};
use strapdown_physics::{
    BodyState, Earth, Environment, FlightDynamics, GustConditions, Gusts, Seed, Simulator, SimulatorConfig, Wind,
};

use super::error::{FlightError, Section};
use super::gnss_drift::GnssDrift;
use super::local::POSE;
use super::sensors;
use super::sources::{ErrorSource, Sources};
use super::vehicle::{SimulatedVehicle, SteadyFlight};
use crate::around;
use crate::config::{
    Date, FlightConfig, FlightSource, GnssDriftConfig, ImuFailureConfig, OutageConfig, SensorsConfig, StartConfig,
    WindConfig,
};
use strapdown_cli::magnetic_field::earth_magnetic_field;

/// The fields of a simulated flight source.
pub(super) struct SimulatorFields<'a> {
    pub(super) seed: u64,
    pub(super) date: Option<Date>,
    pub(super) start: Option<StartConfig>,
    pub(super) surroundings: Option<&'a Path>,
    pub(super) wind: WindConfig,
    pub(super) gnss_outage: Option<OutageConfig>,
    pub(super) mag_outage: Option<OutageConfig>,
    pub(super) gnss_drift: Option<GnssDriftConfig>,
    pub(super) imu_failure: &'a [ImuFailureConfig],
}

/// Extracts the simulated world settings from `source`, refusing a recording.
pub(super) fn simulator_source(source: &FlightSource) -> Result<SimulatorFields<'_>, FlightError> {
    match source {
        FlightSource::Simulator {
            seed,
            date,
            start,
            surroundings,
            wind,
            gnss_outage,
            mag_outage,
            gnss_drift,
            imu_failure,
        } => Ok(SimulatorFields {
            seed: *seed,
            date: *date,
            start: *start,
            surroundings: surroundings.as_deref(),
            wind: *wind,
            gnss_outage: *gnss_outage,
            mag_outage: *mag_outage,
            gnss_drift: *gnss_drift,
            imu_failure,
        }),
        FlightSource::Recording { .. } | FlightSource::Hardware { .. } => {
            Err(Section::new("[source]").refuse("kind: a simulated flight needs `kind = \"simulator\"`"))
        }
    }
}

/// The start of a flight as the config has it, checked.
pub(super) struct Start {
    /// Touches the Earth at the height of the start, so the vehicle begins at its origin.
    pub(super) plane: TangentPlane,
    pub(super) place: Geodetic,
    pub(super) course: Angle,
    pub(super) speed: Velocity,
}

impl Start {
    /// The start in the air that `config` asks for, for the vehicle `V`. Whether it can fly at this speed isn't checked.
    pub(super) fn in_the_air<V: SimulatedVehicle>(config: &StartConfig) -> Result<Self, FlightError> {
        Self::new(config, V::START_SPEED)
    }

    /// The start on the ground that `config` asks for. The speed is the one at the end of the launcher.
    pub(super) fn on_the_ground<V: SimulatedVehicle>(config: &StartConfig) -> Result<Self, FlightError> {
        if V::LAUNCH_SPEED.is_none() && config.speed_m_s.is_some_and(|speed| speed != 0.0) {
            let section = Section::new("[source.start]");
            return Err(section.refuse("speed_m_s: a multirotor begins its mission at rest"));
        }
        Self::new(config, V::LAUNCH_SPEED.unwrap_or_default())
    }

    /// Where the flight that `config` is about begins, in the air or on the ground.
    pub(super) fn of_the_flight(config: &StartConfig) -> Result<Self, FlightError> {
        Self::new(config, 0.0)
    }

    /// The start of a boat that is moored where `config` says.
    pub(super) fn on_the_water(config: &StartConfig) -> Result<Self, FlightError> {
        if config.speed_m_s.is_some_and(|speed| speed != 0.0) {
            let section = Section::new("[source.start]");
            return Err(section.refuse("speed_m_s: a boat begins its mission at rest"));
        }
        Self::new(config, 0.0)
    }

    fn new(config: &StartConfig, default_speed: f64) -> Result<Self, FlightError> {
        let section = Section::new("[source.start]");
        let place = LatitudeLongitude {
            latitude: Angle::new::<angle::degree>(section.within(
                "latitude_deg",
                config.latitude_deg,
                &(-90.0..=90.0),
            )?),
            longitude: Angle::new::<angle::degree>(section.within(
                "longitude_deg",
                config.longitude_deg,
                &(-180.0..=180.0),
            )?),
        };
        let height = section.height(config.height_m)?;
        let place = Geodetic::new(place, height).map_err(|error| section.refuse(error))?;
        let course = section.within("course_deg", config.course_deg, &(-360.0..=360.0))?;
        let speed = section.zero_or_more("speed_m_s", config.speed_m_s.unwrap_or(default_speed))?;
        Ok(Self {
            plane: TangentPlane::new(place),
            place,
            course: Angle::new::<angle::degree>(course),
            speed: Velocity::new::<velocity::meter_per_second>(speed),
        })
    }

    /// The place without its height.
    pub(super) fn below(&self) -> LatitudeLongitude {
        LatitudeLongitude {
            latitude: self.place.latitude(),
            longitude: self.place.longitude(),
        }
    }

    /// Where the first leg begins.
    pub(super) fn point(&self) -> PathPoint {
        PathPoint {
            north: Length::default(),
            east: Length::default(),
            height: self.place.height(),
        }
    }
}

/// The start on the Earth that a config has. Without one, the error also suggests a local frame if that `would_do` for the config.
pub(super) fn stated(config: Option<StartConfig>, would_do: impl FnOnce() -> bool) -> Result<StartConfig, FlightError> {
    config.ok_or_else(|| {
        let missing = "it is missing. On the Earth, the start needs `latitude_deg`, `longitude_deg`, `height_m` and `course_deg`";
        let other_way = if would_do() {
            ". A vehicle in a room or a harbour without GNSS has none: use `--planar`, or `frame = \"local\"` in `[navigation]`, \
             and `[navigation.pose]`"
        } else {
            ""
        };
        Section::new("[source.start]").refuse(format!("{missing}{other_way}"))
    })
}

/// The day of a flight on the Earth, from its `config`.
pub(super) fn date(config: Option<Date>) -> Result<Date, FlightError> {
    config.ok_or_else(|| {
        let problem = "missing field `date`. On the Earth, the magnetic field depends on the day, such as 2026-06-21";
        Section::new("[source]").refuse(problem)
    })
}

/// The wind without its gusts.
pub(super) fn mean_wind(config: &WindConfig) -> Result<Vec3<Ned, LinearVelocity>, FlightError> {
    match *config {
        WindConfig::None {} => Ok(Vec3::zeros()),
        WindConfig::Steady {
            to_north_m_s,
            to_east_m_s,
        }
        | WindConfig::Gusts {
            to_north_m_s,
            to_east_m_s,
            ..
        } => {
            let section = Section::new("[source.wind]");
            Ok(Vec3::north_east_down::<velocity::meter_per_second>(
                section.finite("to_north_m_s", to_north_m_s)?,
                section.finite("to_east_m_s", to_east_m_s)?,
                0.0,
            ))
        }
    }
}

pub(super) fn wind(config: &WindConfig, seed: u64) -> Result<Wind, FlightError> {
    let mean = mean_wind(config)?;
    match *config {
        WindConfig::None {} => Ok(Wind::Calm),
        WindConfig::Steady { .. } => Ok(Wind::Steady(mean)),
        WindConfig::Gusts {
            speed_at_20_feet_m_s,
            height_above_ground_m,
            airspeed_m_s,
            ..
        } => {
            let section = Section::new("[source.wind]");
            let speed = |number| Velocity::new::<velocity::meter_per_second>(number);
            let conditions = GustConditions {
                mean,
                speed_at_20_feet: speed(section.zero_or_more("speed_at_20_feet_m_s", speed_at_20_feet_m_s)?),
                height_above_ground: Length::new::<length::meter>(
                    section.more_than_zero("height_above_ground_m", height_above_ground_m)?,
                ),
                airspeed: speed(section.more_than_zero("airspeed_m_s", airspeed_m_s)?),
            };
            // Only the largest height is left to refuse.
            let gusts = Gusts::new(conditions, Seed::single(seed)).map_err(|_| {
                section.refuse("height_above_ground_m: the gusts are known up to 304.8 m, or 1000 feet")
            })?;
            Ok(Wind::Gusts(gusts))
        }
    }
}

/// When a sensor gives nothing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Outage {
    pub(super) begin: Micros,
    pub(super) end: Micros,
}

impl Outage {
    /// The one of `config`, which is under `key` in the `section`.
    fn new(section: &Section, key: &str, config: OutageConfig) -> Result<Self, FlightError> {
        let begin = section.zero_or_more(&format!("{key}.begin_s"), config.begin_s)?;
        let duration = section.more_than_zero(&format!("{key}.duration_s"), config.duration_s)?;
        let micros = |seconds| {
            Micros::from_seconds(seconds)
                .ok_or_else(|| section.refuse(format!("{key}: it can't be counted in microseconds")))
        };
        Ok(Self {
            begin: micros(begin)?,
            end: micros(begin + duration)?,
        })
    }

    pub(super) fn contains(&self, time: Micros) -> bool {
        (self.begin..self.end).contains(&time)
    }
}

/// The outages of a flight, and a receiver that goes wrong.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct Outages {
    pub(super) gnss: Option<Outage>,
    pub(super) mag: Option<Outage>,
    /// Of what shows the position and the heading in a local frame.
    pub(super) pose: Option<Outage>,
    /// Of the barometer and the range finder.
    pub(super) height: Option<Outage>,
    /// A receiver that is wrong, and doesn't fall silent.
    drift: Option<GnssDrift>,
}

impl Outages {
    /// Those of a config, which has them as `gnss_outage` and `mag_outage`.
    pub(crate) fn new(gnss: Option<OutageConfig>, mag: Option<OutageConfig>) -> Result<Self, FlightError> {
        let section = Section::new("[source]");
        let outage =
            |key, config: Option<OutageConfig>| config.map(|config| Outage::new(&section, key, config)).transpose();
        Ok(Self {
            gnss: outage("gnss_outage", gnss)?,
            mag: outage("mag_outage", mag)?,
            ..Self::default()
        })
    }

    /// Those of `source`, for a vehicle with so many GNSS `receivers`.
    pub(super) fn of(source: &SimulatorFields<'_>, receivers: u8) -> Result<Self, FlightError> {
        let drift = source.gnss_drift.as_ref();
        Ok(Self {
            drift: drift.map(|drift| GnssDrift::new(drift, receivers)).transpose()?,
            ..Self::new(source.gnss_outage, source.mag_outage)?
        })
    }

    /// Those of a local frame, which has them as `pose_outage` and `height_outage`.
    pub(super) fn without(pose: Option<OutageConfig>, height: Option<OutageConfig>) -> Result<Self, FlightError> {
        let section = Section::new("[navigation]");
        let outage =
            |key, config: Option<OutageConfig>| config.map(|config| Outage::new(&section, key, config)).transpose();
        Ok(Self {
            pose: outage("pose_outage", pose)?,
            height: outage("height_outage", height)?,
            ..Self::default()
        })
    }

    /// What comes of an `event`, or `None` if its sensor had an outage when it measured.
    pub(super) fn change(&self, mut event: SensorEvent) -> Option<SensorEvent> {
        if let Some(drift) = &self.drift {
            drift.change(&mut event);
        }
        (!self.withhold(&event)).then_some(event)
    }

    /// Whether the sensor of an `event` had an outage when it measured.
    pub(crate) fn withhold(&self, event: &SensorEvent) -> bool {
        let outage = match event.sample {
            SensorSample::Gnss(_) => self.gnss,
            sample if is_from_a_further_receiver(&sample) => self.gnss,
            SensorSample::Mag(_) => self.mag,
            SensorSample::Position(_) | SensorSample::Heading(_) => self.pose,
            SensorSample::Baro(_) | SensorSample::Range(_) => self.height,
            _ => None,
        };
        outage.is_some_and(|outage| outage.contains(event.measured_at))
    }
}

/// Whether a simulated `sample` is from a GNSS receiver other than the first.
pub(super) fn is_from_a_further_receiver(sample: &SensorSample) -> bool {
    match sample {
        SensorSample::Position(fix) => fix.source != POSE,
        SensorSample::Velocity(fix) => fix.source != POSE,
        _ => false,
    }
}

/// The air, the Earth and its field around the vehicle that starts at `start`.
fn environment(source: &SimulatorFields<'_>, start: &Start) -> Result<Environment, FlightError> {
    let magnetic_field = earth_magnetic_field(&start.place.to_ecef(), date(source.date)?)
        .map_err(|error| Section::new("[source]").refuse(error))?;
    Ok(Environment {
        earth: Earth::wgs84(),
        wind: wind(&source.wind, source.seed)?,
        magnetic_field,
    })
}

/// What the vehicle can run into.
pub(super) fn surroundings(source: &SimulatorFields<'_>) -> Result<Surroundings, FlightError> {
    around::read(source.surroundings).map_err(|error| broken_surroundings(&error))
}

/// The same for a flight in a room, whose ground is level.
pub(super) fn surroundings_in_a_room(source: &SimulatorFields<'_>) -> Result<Surroundings, FlightError> {
    around::read_on_level_ground(source.surroundings).map_err(|error| broken_surroundings(&error))
}

fn broken_surroundings(error: &WorldError) -> FlightError {
    Section::new("[source]").refuse(format!("surroundings: {error}"))
}

/// The vehicle at rest at `start` before its mission, with everything around it. It is refused if it lacks a sensor without
/// which it would never get ready.
pub(super) fn simulator_at_rest<V: SimulatedVehicle>(
    config: &FlightConfig,
    source: &SimulatorFields<'_>,
    start: &Start,
    sources: Sources,
) -> Result<Simulator<V::Airframe, 4>, FlightError> {
    let on_board = config.sensors_on_board();
    let positions_from_outside = config
        .mavlink
        .as_ref()
        .is_some_and(|mavlink| mavlink.odometry.is_some());
    sensors::check_for_mission(&on_board, positions_from_outside)?;
    standing::<V>(&on_board, source, start, sources)
}

/// The same with the sensors that are `on_board`, whether it would ever get ready with them or not.
pub(super) fn standing<V: SimulatedVehicle>(
    on_board: &SensorsConfig,
    source: &SimulatorFields<'_>,
    start: &Start,
    sources: Sources,
) -> Result<Simulator<V::Airframe, 4>, FlightError> {
    let sensors = sensors::suite(on_board, sources, source.seed)?;
    let dynamics =
        V::at_rest(environment(source, start)?, start).map_err(|error| Section::new("[source.start]").refuse(error))?;
    let off = V::for_airframe(&V::actuators_off());
    Simulator::new(dynamics, sensors, off, SimulatorConfig::default())
        .map_err(|error| Section::new("[source]").refuse(error))
}

/// The vehicle in `steady_flight` from `start`, with everything around it.
pub(super) fn simulator<V: SimulatedVehicle>(
    config: &FlightConfig,
    source: &SimulatorFields<'_>,
    start: &Start,
    steady_flight: &SteadyFlight<V>,
    sources: Sources,
) -> Result<Simulator<V::Airframe, 4>, FlightError> {
    let section = Section::new("[source]");
    let position = start.place.to_ecef();
    let environment = environment(source, start)?;
    let attitude = start.place.ned_to_ecef() * steady_flight.attitude;
    let state = BodyState {
        position,
        velocity: start.place.ned_to_ecef() * steady_flight.velocity,
        attitude,
        // It turns with the Earth.
        rate: attitude.inverse() * earth_rate(),
    };
    let sensors = sensors::suite(&config.sensors_on_board(), sources, source.seed)?;
    let airframe = V::airframe().map_err(|error| section.refuse(error))?;
    let dynamics = FlightDynamics::new(airframe, environment, state, steady_flight.lag, Micros(0));
    let actuators = V::for_airframe(&steady_flight.actuators);
    Simulator::new(dynamics, sensors, actuators, SimulatorConfig::default()).map_err(|error| section.refuse(error))
}

/// How far the estimator's start is from the true one, and how large the biases of the sensors are. The estimator is told the same,
/// unless `[start_uncertainty]` says otherwise.
pub(super) fn start_sigmas() -> StartSigmas {
    StartSigmas {
        position: Length::new::<length::meter>(2.0),
        velocity: Velocity::new::<velocity::meter_per_second>(0.2),
        tilt: Angle::new::<angle::degree>(1.0),
        heading: Angle::new::<angle::degree>(2.0),
        accel_bias: Acceleration::new::<acceleration::meter_per_second_squared>(0.03),
        gyro_bias: AngularVelocity::new::<angular_velocity::radian_per_second>(1e-3),
        // The barometer's 500 Pa.
        baro_bias: Length::new::<length::meter>(42.0),
        mag_bias: MagneticFluxDensity::new::<microtesla>(1.0),
    }
}

/// Where the estimator starts: one standard deviation away from the true state in each direction. That is the same in
/// every flight, whatever its seed. Without that source of errors, it starts at the true state.
pub(super) fn estimator_start(
    truth: &BodyState,
    plane: &TangentPlane,
    sources: Sources,
    sigmas: StartSigmas,
) -> StartState {
    let axes = plane.axes();
    let share = if sources.has(ErrorSource::Start) { 1.0 } else { 0.0 };
    let turn = Vector3::new(1.0, -1.0, 2.0).map(f64::to_radians) * share;
    StartState {
        time: Micros(0),
        position: truth.position + axes * Vec3::north_east_down::<length::meter>(2.0, -2.0, 2.0) * share,
        velocity: truth.velocity + axes * Vec3::north_east_down::<velocity::meter_per_second>(-0.2, 0.2, 0.2) * share,
        attitude: Rot::from_raw(UnitQuaternion::from_scaled_axis(axes.raw() * turn) * truth.attitude.raw()),
        sigmas,
        biases: StartBiases::default(),
    }
}
