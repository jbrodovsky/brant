//! The simulated world: the vehicle on the grass in a steady wind, and its sensors.
//!
//! On a real vehicle, drivers take the place of all this. They make the same sensor events, and take the same speeds for
//! the motors.

use strapdown::nalgebra::{Matrix3, SVector, Vector3};
use strapdown::uom::si::f64::{
    Acceleration, Angle, AngularVelocity, Force, Length, MagneticFluxDensity, Mass, MassRate, Pressure, Time, Velocity,
};
use strapdown::uom::si::{
    acceleration, angle, angular_velocity, force, length, magnetic_flux_density, mass, mass_rate, pressure, time,
    velocity,
};
use strapdown::{
    AccelBiasWalk, BaroBiasWalk, BiasSigmas, GyroBiasWalk, InsConfig, InsNoise, LastingGnssError, LatitudeLongitude,
    MagBiasWalk, MagneticField, Micros, NavError, Ned, Vec3, WindWalk,
};
use strapdown_physics::{
    BaroErrors, Earth, Environment, Feet, FlightDynamics, GnssErrors, Ground, ImuErrors, MagErrors, MassProperties,
    Multirotor, Rotors, Seed, SensorErrors, SensorSuite, Simulator, SimulatorConfig, Wind,
};

use crate::numbers;

/// The time from one IMU sample to the next. The autopilot takes a step with each.
pub const SAMPLE: Micros = Micros(4_000);
/// To the north and to the east, in m/s.
const WIND_M_S: [f64; 2] = [3.0, -4.0];

/// The simulator.
pub type World = Simulator<Multirotor, 4>;

/// The vehicle on the ground, with its motors off and its nose to the north. Another `seed` gives other sensor errors.
///
/// # Errors
///
/// Returns a [`NavError`] if one of the [`numbers`] can't be.
pub fn standing(seed: u64) -> Result<World, NavError> {
    standing_with(sensor_errors(), seed)
}

/// As [`standing`], with sensors that make these errors. The autopilot isn't told of them.
///
/// # Errors
///
/// Returns a [`NavError`] if a number can't be.
// Inlined, everything that it takes to make the world would stay on the stack for the whole flight.
#[inline(never)]
pub fn standing_with(errors: SensorErrors, seed: u64) -> Result<World, NavError> {
    let below = LatitudeLongitude {
        latitude: Angle::new::<angle::degree>(45.0),
        longitude: Angle::new::<angle::degree>(10.0),
    };
    let height = Length::new::<length::meter>(100.0);
    let [north, east] = WIND_M_S;
    let environment = Environment {
        earth: Earth::wgs84(),
        wind: Wind::Steady(Vec3::north_east_down::<velocity::meter_per_second>(north, east, 0.0)),
        magnetic_field: magnetic_field(),
    };
    let dynamics = FlightDynamics::on_ground(
        airframe()?,
        environment,
        Ground::grass(height),
        below,
        Angle::default(),
        SVector::zeros(),
        Micros(0),
    )?;
    let sensors = SensorSuite::new(errors, Seed::single(seed))?;
    let off = [AngularVelocity::default(); 4];
    Simulator::new(dynamics, sensors, off, SimulatorConfig::default())
}

fn airframe() -> Result<Multirotor, NavError> {
    let meters = Length::new::<length::meter>;
    let seconds = Time::new::<time::second>;
    let [roll, pitch, yaw] = numbers::INERTIA_KG_M2;
    let [front, side, below] = numbers::FEET_M.map(meters);
    let [speed_up_time, slow_down_time] = numbers::ROTOR_TIMES_S.map(seconds);
    Ok(Multirotor {
        mass: MassProperties::new(
            Mass::new::<mass::kilogram>(numbers::MASS_KG),
            Matrix3::from_diagonal(&Vector3::new(roll, pitch, yaw)),
        )?,
        rotors: Rotors {
            offset: meters(numbers::ROTOR_OFFSET_M),
            height: meters(numbers::ROTOR_HEIGHT_M),
            max_speed: AngularVelocity::new::<angular_velocity::radian_per_second>(numbers::MAX_ROTOR_SPEED_RAD_S),
            max_thrust: Force::new::<force::newton>(numbers::MAX_ROTOR_THRUST_N),
            torque_per_thrust: meters(numbers::TORQUE_PER_THRUST_M),
            max_drag_per_airspeed: MassRate::new::<mass_rate::kilogram_per_second>(numbers::MAX_DRAG_PER_AIRSPEED),
            speed_up_time,
            slow_down_time,
        },
        feet: Feet { front, side, below },
    })
}

fn magnetic_field() -> Vec3<Ned, MagneticField> {
    Vec3::north_east_down::<magnetic_flux_density::microtesla>(21.0, 1.5, 43.0)
}

/// How far off the sensors may be from the start on.
pub fn bias_sigmas() -> BiasSigmas {
    BiasSigmas {
        accel: Acceleration::new::<acceleration::meter_per_second_squared>(0.03),
        gyro: AngularVelocity::new::<angular_velocity::radian_per_second>(1e-3),
        baro: Length::new::<length::meter>(100.0),
        mag: MagneticFluxDensity::new::<magnetic_flux_density::microtesla>(1.0),
    }
}

/// A Bosch BMI088 on a vehicle that shakes it.
fn imu_errors() -> ImuErrors {
    ImuErrors {
        accel_turn_on: bias_sigmas().accel,
        gyro_turn_on: bias_sigmas().gyro,
        accel_bias_walk: AccelBiasWalk::per_root_second::<acceleration::meter_per_second_squared>(1e-4),
        gyro_bias_walk: GyroBiasWalk::per_root_second::<angular_velocity::radian_per_second>(1e-6),
        ..ImuErrors::bmi088().with_vibration(5.0)
    }
}

/// The settings of the navigation, which knows how much noise the sensors make. For a real IMU, take the numbers of its
/// data sheet, and several times its noise for the vibration.
pub fn ins_config() -> InsConfig {
    let imu = imu_errors();
    InsConfig {
        magnetic_field: Some(magnetic_field()),
        // The simulated errors of the receiver are new in every fix. Leave this out for a real one, whose errors last.
        lasting_gnss_error: LastingGnssError::NONE,
        ..InsConfig::new(InsNoise {
            accel: imu.accel_noise,
            gyro: imu.gyro_noise,
            accel_bias: imu.accel_bias_walk,
            gyro_bias: imu.gyro_bias_walk,
            baro_bias: BaroBiasWalk::per_root_hour::<length::meter>(6.0),
            mag_bias: MagBiasWalk::per_root_hour::<magnetic_flux_density::microtesla>(0.0),
            // Only for an airspeed sensor, which this vehicle has not.
            wind: WindWalk::LIGHT_TURBULENCE,
            blocks: strapdown::BlockNoise::DEFAULT,
        })
    }
}

/// The errors of the simulated sensors.
pub fn sensor_errors() -> SensorErrors {
    let meters = Length::new::<length::meter>;
    let meters_per_second = Velocity::new::<velocity::meter_per_second>;
    let pascals = Pressure::new::<pressure::pascal>;
    let microteslas = MagneticFluxDensity::new::<magnetic_flux_density::microtesla>;
    SensorErrors {
        gnss: Some(GnssErrors {
            position_ned: [1.5, 1.5, 3.0].map(meters),
            velocity_ned: [0.1, 0.1, 0.2].map(meters_per_second),
            interval: Micros(1_000_000),
            first_at: Micros(1_002_000),
            lever_arm: Vec3::zeros(),
            lasting: None,
            gaps: None,
            sky: None,
        }),
        // A receiver calculates for 50 to 200 ms before a fix comes out.
        gnss_delay: Micros(200_000),
        baro: Some(BaroErrors {
            noise: pascals(2.0),
            bias: pascals(500.0),
            bias_time_constant: Time::new::<time::hour>(24.0),
            limit: pascals(125_000.0),
            interval: Micros(40_000),
            first_at: Micros(1_000),
            delay: Micros(0),
        }),
        mag: Some(MagErrors {
            noise: microteslas(0.5),
            bias: bias_sigmas().mag,
            bias_time_constant: Time::new::<time::hour>(1_000.0),
            limit: microteslas(4_900.0),
            interval: Micros(100_000),
            first_at: Micros(3_000),
            delay: Micros(0),
        }),
        ..SensorErrors::new(imu_errors())
    }
}
