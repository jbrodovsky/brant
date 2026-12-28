//! What flies the vehicle, made of Brant's parts. To swap one, change its line in [`commander`].

use core::f64::consts::SQRT_2;

pub use brant_flight::MeasuredStart;
use brant_flight::orientate::vehicle::path::LineOfSight;
use brant_flight::regulate::geometric::{AttitudeController, AttitudeGains};
use brant_flight::{
    Commander, CommanderConfig, ControlFault, MeasuredAlignment, Multirotor, MultirotorManoeuvres, MultirotorPilot,
    MultirotorProperties, MultirotorResponse, NavigationFrame, OutsideLimits, PathFollower, lost_limits, torque_limits,
    x500,
};
use strapdown::estimate::covariance::Dense;
use strapdown::estimate::gaussian::Ekf;
use strapdown::nalgebra::{Matrix3, Vector3};
use strapdown::uom::si::f64::{AngularVelocity, Force, Length, Mass, MassRate, Time, Velocity};
use strapdown::uom::si::{angular_velocity, force, length, mass, mass_rate, time, torque, velocity};
use strapdown::{
    Alignment, AlignmentConfig, DelayedHorizonIns, HealthLimits, Ins, InsConfig, NavError, NavState19, Vec3,
};

use crate::{numbers, world};

const GRAVITY: f64 = 9.81;

/// How many steps the filter of the [`Navigation`] stays behind. A fix may come 200 ms late, which is 20 steps of 10 ms, and
/// each sample of the barometer and the magnetometer in that time takes one more.
const STEPS_BEHIND: usize = 32;
/// How many measurements can wait for the filter: more than all sensors give in the time that it is behind.
const MOST_WAITING: usize = 24;
/// How many times the noise in [`world::ins_config`] the IMU may have at rest. The navigation is told what was measured
/// then. With more, or if the vehicle moves, it isn't armed. With 1, no noisier IMU flies.
const MOST_IMU_NOISE: f64 = 5.0;

/// Inertial navigation with a barometer and a magnetometer. Its filter stays behind, so that the fixes of a real receiver,
/// which come late, are still on time for it.
pub type Navigation = DelayedHorizonIns<Ekf<NavState19<f64>>, f64, 4, 19, STEPS_BEHIND, MOST_WAITING>;
/// The autopilot, which flies whole missions. `F` makes its [`Navigation`] when it is armed.
pub type Autopilot<F> =
    Commander<Navigation, LineOfSight<f64>, AttitudeController<f64>, MultirotorPilot, F, MeasuredAlignment>;

/// Puts the autopilot together. `velocity_time` is in seconds, and `make_navigation` is usually [`navigation`].
///
/// # Errors
///
/// Returns a [`ControlFault`] if the numbers don't fit together, which says which one is wrong.
pub fn commander<F>(velocity_time: f64, make_navigation: F) -> Result<Autopilot<F>, ControlFault>
where
    F: Fn(&MeasuredStart) -> Result<Navigation, NavError>,
{
    let ins = world::ins_config();
    let alignment = AlignmentConfig {
        most_noise: MOST_IMU_NOISE,
        ..AlignmentConfig::new(&ins.noise, world::bias_sigmas())
    };
    let config = CommanderConfig {
        frame: NavigationFrame::Geodetic,
        actuators_off: [AngularVelocity::default(); 4],
        samples_per_command: 5,
        health_limits: HealthLimits::default(),
        lost_limits: lost_limits(),
        return_height: Length::new::<length::meter>(10.0),
        outside: OutsideLimits::default(),
    };
    Commander::new(
        MeasuredAlignment::from(Alignment::new(ins, alignment)?),
        make_navigation,
        // It aims 6 m ahead: what it flies in 1.25 s.
        PathFollower::new(LineOfSight::new(6.25)?),
        attitude_law(velocity_time)?,
        MultirotorPilot::new(Multirotor::new(&properties(), &response(velocity_time))?, manoeuvres())?,
        config,
    )
}

/// The navigation of a flight that begins at `start`, with the noise that the IMU had there.
///
/// # Errors
///
/// Returns a [`NavError`] if the numbers of `start` can't be.
pub fn navigation(start: &MeasuredStart) -> Result<Navigation, NavError> {
    let state = &start.state;
    let filter = Ekf::new(state.mean(), Dense::new(state.covariance()?)?)?.with_covariance_reset(true);
    let config = InsConfig {
        noise: start.noise,
        ..world::ins_config()
    };
    Ins::new(filter, state.time, config)?.with_delayed_horizon()
}

/// What the control knows about the vehicle.
fn properties() -> MultirotorProperties {
    MultirotorProperties {
        mass: Mass::new::<mass::kilogram>(numbers::MASS_KG),
        rotor_offset: Length::new::<length::meter>(numbers::ROTOR_OFFSET_M),
        max_rotor_speed: AngularVelocity::new::<angular_velocity::radian_per_second>(numbers::MAX_ROTOR_SPEED_RAD_S),
        max_rotor_thrust: Force::new::<force::newton>(numbers::MAX_ROTOR_THRUST_N),
        torque_per_thrust: Length::new::<length::meter>(numbers::TORQUE_PER_THRUST_M),
        max_drag_per_airspeed: MassRate::new::<mass_rate::kilogram_per_second>(numbers::MAX_DRAG_PER_AIRSPEED),
    }
}

/// How quickly the vehicle gets to where it should be. Each time is as many times the `velocity_time` as for the x500.
fn response(velocity_time: f64) -> MultirotorResponse {
    let seconds = Time::new::<time::second>;
    let position_time = 3.0 * velocity_time;
    MultirotorResponse {
        position_time: seconds(position_time),
        velocity_time: seconds(velocity_time),
        wind_time: seconds(10.0 * velocity_time),
        // As fast as it can still stop in that time, with a tenth to spare.
        approach_speed: Velocity::new::<velocity::meter_per_second>(0.9 * position_time * stopping_acceleration()),
    }
}

/// The acceleration with which the vehicle can stop in every direction, in m/s^2: see [`MultirotorResponse`].
fn stopping_acceleration() -> f64 {
    let thrust = 4.0 * numbers::MAX_ROTOR_THRUST_N / numbers::MASS_KG;
    (0.9 * thrust - GRAVITY)
        .min(GRAVITY - 0.1 * thrust)
        .min(GRAVITY / SQRT_2)
}

/// How the vehicle takes off, flies along lines and lands. These fit most small quadrotors.
fn manoeuvres() -> MultirotorManoeuvres {
    let thrust_per_weight = 4.0 * numbers::MAX_ROTOR_THRUST_N / (numbers::MASS_KG * GRAVITY);
    MultirotorManoeuvres {
        // To stay level, the motors need a tenth of their thrust, which is more of the weight if they are strong.
        let_go_thrust: (0.11 * thrust_per_weight).max(0.2),
        idle_speed: 0.15 * AngularVelocity::new::<angular_velocity::radian_per_second>(numbers::MAX_ROTOR_SPEED_RAD_S),
        ..x500::manoeuvres()
    }
}

/// Turns the vehicle a little more than twice as fast as it corrects its velocity, without swinging.
fn attitude_law(velocity_time: f64) -> Result<AttitudeController<f64>, ControlFault> {
    let [roll, pitch, yaw] = numbers::INERTIA_KG_M2;
    let turning = 2.35 / velocity_time;
    let inertia = roll.max(pitch);
    let gains = AttitudeGains {
        attitude: inertia * turning * turning,
        rate: 2.0 * inertia * turning,
    };
    Ok(AttitudeController::new(
        gains,
        Matrix3::from_diagonal(&Vector3::new(roll, pitch, yaw)),
        torque_limits(spare_torque())?,
    )?)
}

/// The torque that the motors have to spare in a hover.
fn spare_torque() -> Vec3<strapdown::Body, strapdown::TorqueVector> {
    let hover = numbers::MASS_KG * GRAVITY / 4.0;
    let spare = 4.0 * hover.min(numbers::MAX_ROTOR_THRUST_N - hover);
    let lean = spare * numbers::ROTOR_OFFSET_M;
    Vec3::forward_right_down::<torque::newton_meter>(lean, lean, spare * numbers::TORQUE_PER_THRUST_M)
}
