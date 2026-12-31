//! The two vehicles that fly: for each, the simulated airframe and the autopilot's parts and settings that fit it.

use std::ops::RangeInclusive;

use brant_flight::{
    AttitudeThrust, ControlFault, FixedWing, FixedWingActuators, FixedWingPilot, FromPath, Manoeuvres, Multirotor,
    MultirotorPilot, PathLaws, Vehicle, aerosonde, x500,
};
use brant_world::Footprint;
use strapdown::nalgebra::{SVector, Vector3};
use strapdown::uom::si::f64::{Angle, AngularVelocity, Length, Velocity};
use strapdown::uom::si::{angle, angular_velocity, length, velocity};
use strapdown::{Body, Geodetic, LinearVelocity, Micros, NavError, Ned, RollPitchHeading, Rot, Vec3};
use strapdown_physics as physics;
use strapdown_physics::{Airframe, Environment, FlightDynamics, Ground, Launcher};

use super::error::FlightError;
use super::flight_record::ActuatorSettings;
use super::gains;
use super::mission_total::Medium;
use super::parts::AnyAttitudeLaw;
use super::world::Start;
use crate::config::{FlightConfig, FlightVehicleConfig};

/// The least speed over the ground at which an aircraft must be able to fly straight against the wind, in m/s.
const LEAST_HEADWAY: f64 = 1.0;

/// A vehicle that a config can choose.
pub(super) trait SimulatedVehicle {
    /// How it moves in the simulator.
    type Airframe: Airframe<4>;
    /// How the autopilot controls it.
    type Control: Vehicle<Command: FromPath, Motion = AttitudeThrust>;
    /// How it flies the parts of a mission.
    type Pilot: Manoeuvres<Actuators = Actuators<Self>, Command: FromPath, Motion = AttitudeThrust> + Clone;

    /// The speed at which it starts if the config doesn't say, in m/s.
    const START_SPEED: f64;
    /// How fast it leaves its launcher if the config doesn't say, in m/s over the ground. `None` for a vehicle that takes
    /// off by itself.
    const LAUNCH_SPEED: Option<f64>;

    fn airframe() -> Result<Self::Airframe, NavError>;

    /// The vehicle at rest before a mission. It is on the ground at `start`, or on a launcher there.
    fn at_rest(environment: Environment, start: &Start) -> Result<FlightDynamics<Self::Airframe, 4>, NavError>;

    /// How it flies missions.
    fn mission_style() -> MissionStyle;

    /// The room that it takes up around its center of mass.
    fn body() -> brant_world::Body;

    /// Its control, which gets it to where it should be as quickly as `vehicle` says.
    fn control(vehicle: &FlightVehicleConfig) -> Result<Self::Control, ControlFault>;

    fn pilot(control: Self::Control) -> Result<Self::Pilot, ControlFault>;

    /// What its actuators are set to while it is disarmed.
    fn actuators_off() -> Actuators<Self>;

    /// The attitude controller of `config`, with gains for this vehicle where it states none.
    fn attitude_law(config: &FlightConfig) -> Result<AnyAttitudeLaw, FlightError>;

    /// The path laws with settings for this vehicle at `speed`.
    fn path_laws(speed: Velocity) -> Result<PathLaws, ControlFault>;

    /// The speeds at which it can fly along any course at this `height`, in a wind of `wind_speed`.
    fn speeds(
        control: &Self::Control,
        height: Length,
        wind_speed: Velocity,
    ) -> Result<RangeInclusive<Velocity>, ControlFault>;

    /// How fast it can climb while it flies at this `speed` and `height`. A descent is a climb below zero.
    fn climb_rates(
        control: &Self::Control,
        speed: Velocity,
        height: Length,
    ) -> Result<RangeInclusive<Velocity>, ControlFault>;

    /// The speed over the ground of a leg that is flown at `speed` straight against the wind. With a wind from behind,
    /// `headwind` is below zero.
    fn ground_speed(speed: Velocity, headwind: Velocity) -> Velocity;

    /// How the vehicle flies along `course` at `speed` in this `wind`.
    fn steady_flight(
        control: &Self::Control,
        course: Angle,
        speed: Velocity,
        wind: Vec3<Ned, LinearVelocity>,
    ) -> SteadyFlight<Self>;

    /// What the airframe is told if the autopilot wants `actuators`.
    fn for_airframe(actuators: &Actuators<Self>) -> <Self::Airframe as Airframe<4>>::Actuators;

    /// What the log says if the autopilot wants `actuators`.
    fn for_log(actuators: &Actuators<Self>) -> ActuatorSettings;
}

/// What a mission has to leave room for, beside the way itself.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct MissionStyle {
    /// The speed of a mission.
    pub(crate) speed: Velocity,
    /// How far a landing takes the vehicle from its place. The ground has to be level there.
    pub(crate) landing_area: Length,
    /// Whether it circles round a place to stay there.
    pub(crate) circles: bool,
    pub(crate) medium: Medium,
}

/// What the autopilot sets the actuators of `V` to.
pub(super) type Actuators<V> = <<V as SimulatedVehicle>::Control as Vehicle>::Actuators;

/// How a flight starts.
pub(super) struct SteadyFlight<V: SimulatedVehicle + ?Sized> {
    pub(super) attitude: Rot<Body, Ned>,
    /// Over the ground.
    pub(super) velocity: Vec3<Ned, LinearVelocity>,
    pub(super) actuators: Actuators<V>,
    /// What lags behind the actuators, once it has caught up with them.
    pub(super) lag: SVector<f64, 4>,
}

/// PX4's x500. Its speeds are those over the ground.
#[derive(Debug)]
pub(super) struct X500;

impl SimulatedVehicle for X500 {
    type Airframe = physics::Multirotor;
    type Control = Multirotor;
    type Pilot = MultirotorPilot;

    const START_SPEED: f64 = 0.0;
    const LAUNCH_SPEED: Option<f64> = None;

    fn airframe() -> Result<physics::Multirotor, NavError> {
        physics::Multirotor::x500()
    }

    fn at_rest(environment: Environment, start: &Start) -> Result<FlightDynamics<physics::Multirotor, 4>, NavError> {
        let ground = Ground::grass(start.place.height());
        let motors = SVector::zeros();
        FlightDynamics::on_ground(
            Self::airframe()?,
            environment,
            ground,
            start.below(),
            start.course,
            motors,
            Micros(0),
        )
    }

    fn mission_style() -> MissionStyle {
        MissionStyle {
            speed: x500::manoeuvres().line_speed,
            landing_area: Length::default(),
            circles: false,
            medium: Medium::Air,
        }
    }

    /// Up to the tips of its rotors, which have a diameter of 25 cm and are 25 cm from its middle.
    fn body() -> brant_world::Body {
        let metres = Length::new::<length::meter>;
        brant_world::Body {
            footprint: Footprint::Round(metres(0.38)),
            below: metres(0.15),
            above: metres(0.1),
        }
    }

    fn control(vehicle: &FlightVehicleConfig) -> Result<Multirotor, ControlFault> {
        Multirotor::new(&x500::properties(), &gains::multirotor(vehicle))
    }

    fn pilot(control: Multirotor) -> Result<MultirotorPilot, ControlFault> {
        MultirotorPilot::new(control, x500::manoeuvres())
    }

    fn actuators_off() -> [AngularVelocity; 4] {
        [AngularVelocity::default(); 4]
    }

    fn attitude_law(config: &FlightConfig) -> Result<AnyAttitudeLaw, FlightError> {
        let limits = gains::Limits {
            usual: x500::TUNING,
            inertia_kg_m2: x500::inertia_kg_m2(),
            response: ("velocity_time_s", gains::multirotor(&config.vehicle).velocity_time),
            has_wings: false,
        };
        gains::attitude_law(
            &config.controller,
            &limits,
            |tuning| x500::geometric_with(tuning).map(AnyAttitudeLaw::Geometric),
            |tuning| x500::pid_with(tuning).map(AnyAttitudeLaw::Pid),
        )
    }

    fn path_laws(speed: Velocity) -> Result<PathLaws, ControlFault> {
        x500::path_laws(speed)
    }

    /// The simulated rotors pull as strongly at any height. The wind may come from ahead, and adds to the airspeed
    /// then.
    fn speeds(control: &Multirotor, _: Length, wind_speed: Velocity) -> Result<RangeInclusive<Velocity>, ControlFault> {
        Ok(Velocity::default()..=control.max_airspeed() - wind_speed)
    }

    fn climb_rates(control: &Multirotor, speed: Velocity, _: Length) -> Result<RangeInclusive<Velocity>, ControlFault> {
        let most = control.max_climb_rate(speed);
        Ok(-most..=most)
    }

    fn ground_speed(speed: Velocity, _: Velocity) -> Velocity {
        speed
    }

    /// It is level, and its nose points along the course. In wind it isn't quite steady: it tilts first.
    fn steady_flight(
        _: &Multirotor,
        course: Angle,
        speed: Velocity,
        _: Vec3<Ned, LinearVelocity>,
    ) -> SteadyFlight<Self> {
        SteadyFlight {
            attitude: Rot::from_roll_pitch_heading(RollPitchHeading {
                heading: course,
                ..RollPitchHeading::default()
            }),
            velocity: along(course, speed),
            actuators: [x500::hover_speed(); 4],
            lag: SVector::repeat(x500::hover_speed().get::<angular_velocity::radian_per_second>()),
        }
    }

    fn for_airframe(actuators: &[AngularVelocity; 4]) -> [AngularVelocity; 4] {
        *actuators
    }

    fn for_log(actuators: &[AngularVelocity; 4]) -> ActuatorSettings {
        ActuatorSettings::Multirotor(*actuators)
    }
}

/// The Aerosonde. Its speeds are those through the air.
#[derive(Debug)]
pub(super) struct Aerosonde;

impl SimulatedVehicle for Aerosonde {
    type Airframe = physics::Aerosonde;
    type Control = FixedWing;
    type Pilot = FixedWingPilot;

    const START_SPEED: f64 = 25.0;
    const LAUNCH_SPEED: Option<f64> = Some(24.0);

    fn airframe() -> Result<physics::Aerosonde, NavError> {
        physics::Aerosonde::new()
    }

    /// On a rail of 4 m that points up by 15 degrees. The aircraft is 1.5 m above the ground there.
    fn at_rest(environment: Environment, start: &Start) -> Result<FlightDynamics<physics::Aerosonde, 4>, NavError> {
        let meters = |number| Length::new::<length::meter>(number);
        let launcher = Launcher {
            place: Geodetic::new(start.below(), start.place.height() + meters(1.5))?,
            elevation: Angle::new::<angle::degree>(15.0),
            course: start.course,
            length: meters(4.0),
            speed: start.speed,
        };
        let still = physics::Aerosonde::settled(&Self::for_airframe(&Self::actuators_off()));
        FlightDynamics::on_launcher(Self::airframe()?, environment, launcher, still, Micros(0))?
            .with_ground(Ground::grass(start.place.height()))
    }

    fn mission_style() -> MissionStyle {
        let procedures = aerosonde::procedures();
        MissionStyle {
            speed: procedures.airspeed,
            landing_area: procedures.landing_area(),
            circles: true,
            medium: Medium::Air,
        }
    }

    /// Its wing has a span of 2.9 m. It counts as level, also in a turn.
    fn body() -> brant_world::Body {
        let metres = Length::new::<length::meter>;
        brant_world::Body {
            footprint: Footprint::Box {
                ahead: metres(0.85),
                aside: metres(1.45),
            },
            below: metres(0.15),
            above: metres(0.3),
        }
    }

    fn control(vehicle: &FlightVehicleConfig) -> Result<FixedWing, ControlFault> {
        FixedWing::new(&aerosonde::properties(), &gains::fixed_wing(vehicle))
    }

    fn pilot(control: FixedWing) -> Result<FixedWingPilot, ControlFault> {
        FixedWingPilot::new(control, aerosonde::procedures())
    }

    fn actuators_off() -> FixedWingActuators {
        FixedWingActuators::default()
    }

    fn attitude_law(config: &FlightConfig) -> Result<AnyAttitudeLaw, FlightError> {
        let limits = gains::Limits {
            usual: aerosonde::TUNING,
            inertia_kg_m2: aerosonde::inertia_kg_m2(),
            response: ("course_time_s", gains::fixed_wing(&config.vehicle).course_time),
            has_wings: true,
        };
        gains::attitude_law(
            &config.controller,
            &limits,
            |tuning| aerosonde::geometric_with(tuning).map(AnyAttitudeLaw::Geometric),
            |tuning| aerosonde::pid_with(tuning).map(AnyAttitudeLaw::Pid),
        )
    }

    fn path_laws(speed: Velocity) -> Result<PathLaws, ControlFault> {
        aerosonde::path_laws(speed)
    }

    /// It must also be faster than the wind, or it doesn't get on against it.
    fn speeds(
        control: &FixedWing,
        height: Length,
        wind_speed: Velocity,
    ) -> Result<RangeInclusive<Velocity>, ControlFault> {
        let least_headway = Velocity::new::<velocity::meter_per_second>(LEAST_HEADWAY);
        let slowest = control.min_airspeed(height)?.max(wind_speed + least_headway);
        Ok(slowest..=control.max_airspeed(height)?)
    }

    fn climb_rates(
        control: &FixedWing,
        speed: Velocity,
        height: Length,
    ) -> Result<RangeInclusive<Velocity>, ControlFault> {
        Ok(-control.max_descent_rate(speed, height)?..=control.max_climb_rate(speed, height)?)
    }

    fn ground_speed(speed: Velocity, headwind: Velocity) -> Velocity {
        speed - headwind
    }

    /// Its nose points into the wind by as much as it takes to stay on the course.
    fn steady_flight(
        control: &FixedWing,
        course: Angle,
        speed: Velocity,
        wind: Vec3<Ned, LinearVelocity>,
    ) -> SteadyFlight<Self> {
        let trim = control.level_flight(speed);
        // How fast the wind blows to the right of the course.
        let wind_to_the_right = wind.si().dot(&direction(course + Angle::HALF_TURN / 2.0));
        let into_the_wind = libm::asin(-wind_to_the_right / speed.get::<velocity::meter_per_second>());
        let heading = course + Angle::new::<angle::radian>(into_the_wind);
        let actuators = FixedWingActuators {
            elevator: trim.elevator,
            throttle: trim.throttle,
            ..aerosonde::cruise_actuators()
        };
        SteadyFlight {
            attitude: Rot::from_roll_pitch_heading(RollPitchHeading {
                pitch: trim.pitch,
                heading,
                ..RollPitchHeading::default()
            }),
            velocity: along(heading, speed) + wind,
            actuators,
            lag: physics::Aerosonde::settled(&Self::for_airframe(&actuators)),
        }
    }

    fn for_airframe(actuators: &FixedWingActuators) -> physics::FixedWingActuators {
        let FixedWingActuators {
            elevator,
            aileron,
            rudder,
            throttle,
        } = *actuators;
        physics::FixedWingActuators {
            elevator,
            aileron,
            rudder,
            throttle,
        }
    }

    fn for_log(actuators: &FixedWingActuators) -> ActuatorSettings {
        ActuatorSettings::FixedWing(*actuators)
    }
}

/// The level direction at `angle` clockwise from north, as a unit vector to the north, to the east and down.
fn direction(angle: Angle) -> Vector3<f64> {
    let angle = angle.get::<angle::radian>();
    Vector3::new(libm::cos(angle), libm::sin(angle), 0.0)
}

fn along(course: Angle, speed: Velocity) -> Vec3<Ned, LinearVelocity> {
    Vec3::from_si(direction(course) * speed.get::<velocity::meter_per_second>())
}
