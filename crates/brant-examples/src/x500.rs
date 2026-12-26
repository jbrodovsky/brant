//! A simulated x500 in the air, for the programs that fly.

use brant_flight::{PathPoint, x500};
use strapdown::estimate::covariance::Dense;
use strapdown::estimate::gaussian::Ekf;
use strapdown::nalgebra::SVector;
use strapdown::uom::si::f64::{Angle, AngularVelocity, Length, MagneticFluxDensity, Pressure, Time};
use strapdown::uom::si::{angular_velocity, length, magnetic_flux_density, pressure, time, velocity};
use strapdown::{
    Geodetic, Ins, InsConfig, LatitudeLongitude, MagneticField, Micros, NavError, NavState15, NavState19, Ned,
    RollPitchHeading, Rot, StartSigmas, StartState, TangentPlane, Vec3, earth_rate,
};
use strapdown_physics::{
    BaroErrors, BodyState, Earth, Environment, FlightDynamics, GnssErrors, Ground, MagErrors, Multirotor, Seed,
    SensorErrors, SensorSuite, Simulator, SimulatorConfig, Wind,
};

use crate::setup::{gnss_errors, imu_errors, ins_config, meters, place, start_near, start_sigmas};

/// The time from one IMU sample to the next.
pub const SAMPLE: Micros = Micros(4_000);

/// The simulated world: an x500, its sensors and the wind.
pub type World = Simulator<Multirotor, 4>;

/// An INS that also uses a barometer and a magnetometer.
pub type Navigation = Ins<Ekf<NavState19<f64>>, f64, 4, 19>;

/// The plane on which the vehicle flies. It touches the Earth at the [`place`].
///
/// # Errors
///
/// None in practice: the numbers are good.
pub fn plane() -> Result<TangentPlane, strapdown::NavError> {
    Ok(TangentPlane::new(place()?))
}

/// A point on the [`plane`], with its height above the ellipsoid. All in metres.
pub fn point(north: f64, east: f64, height: f64) -> PathPoint {
    PathPoint {
        north: meters(north),
        east: meters(east),
        height: meters(height),
    }
}

/// The magnetic field of the Earth at the [`place`], in µT.
pub fn magnetic_field() -> Vec3<Ned, MagneticField> {
    Vec3::north_east_down::<magnetic_flux_density::microtesla>(21.0, 1.5, 43.0)
}

/// The Earth, with a wind of 5 m/s.
fn environment() -> Environment {
    Environment {
        earth: Earth::wgs84(),
        wind: Wind::Steady(Vec3::north_east_down::<velocity::meter_per_second>(3.0, -4.0, 0.0)),
        magnetic_field: magnetic_field(),
    }
}

/// Usual sensors for a small multirotor.
pub fn sensor_errors() -> SensorErrors {
    let baro = BaroErrors {
        noise: Pressure::new::<pressure::pascal>(2.0),
        bias: Pressure::new::<pressure::pascal>(500.0),
        bias_time_constant: Time::new::<time::hour>(24.0),
        limit: Pressure::new::<pressure::pascal>(125_000.0),
        interval: Micros(40_000),
        first_at: Micros(1_000),
        delay: Micros(0),
    };
    let mag = MagErrors {
        noise: MagneticFluxDensity::new::<magnetic_flux_density::microtesla>(0.5),
        bias: start_sigmas().mag_bias,
        bias_time_constant: Time::new::<time::hour>(1_000.0),
        limit: MagneticFluxDensity::new::<magnetic_flux_density::microtesla>(4_900.0),
        interval: Micros(100_000),
        first_at: Micros(3_000),
        delay: Micros(0),
    };
    SensorErrors {
        gnss: Some(GnssErrors {
            first_at: Micros(1_002_000),
            ..gnss_errors()
        }),
        baro: Some(baro),
        mag: Some(mag),
        ..SensorErrors::new(imu_errors())
    }
}

// --8<-- [start:hovering]
/// An x500 that hovers 150 m above the ellipsoid with its nose to the north, in a wind of 5 m/s.
///
/// # Errors
///
/// None in practice: the numbers are good.
pub fn hovering(seed: u64) -> Result<World, Box<dyn std::error::Error>> {
    let plane = plane()?;
    let attitude = plane.axes() * Rot::from_roll_pitch_heading(RollPitchHeading::default());
    let at_rest = BodyState {
        position: plane.to_ecef(&Vec3::north_east_down::<length::meter>(0.0, 0.0, -50.0)),
        velocity: Vec3::zeros(),
        attitude,
        rate: attitude.inverse() * earth_rate(),
    };
    let rotor_speeds = SVector::repeat(x500::hover_speed().get::<angular_velocity::radian_per_second>());
    let dynamics = FlightDynamics::new(Multirotor::x500()?, environment(), at_rest, rotor_speeds, Micros(0));
    let sensors = SensorSuite::new(sensor_errors(), Seed::single(seed))?;
    Ok(Simulator::new(
        dynamics,
        sensors,
        [x500::hover_speed(); 4],
        SimulatorConfig::default(),
    )?)
}
// --8<-- [end:hovering]

/// An x500 that stands on the grass at the [`place`], with its motors off and its nose to the north, in the same wind.
///
/// # Errors
///
/// None in practice: the numbers are good.
pub fn standing(seed: u64) -> Result<World, Box<dyn std::error::Error>> {
    Ok(standing_beside(seed, 0.0, 0.0)?)
}

/// The same, but so many metres to the north and to the east of the [`place`].
///
/// # Errors
///
/// Returns a [`NavError`] if there is no such place.
pub fn standing_beside(seed: u64, north: f64, east: f64) -> Result<World, NavError> {
    let place = place()?;
    let beside = plane()?.to_ecef(&Vec3::north_east_down::<length::meter>(north, east, 0.0));
    let beside = Geodetic::from_ecef(&beside)?;
    let below = LatitudeLongitude {
        latitude: beside.latitude(),
        longitude: beside.longitude(),
    };
    let dynamics = FlightDynamics::on_ground(
        Multirotor::x500()?,
        environment(),
        Ground::grass(place.height()),
        below,
        Angle::default(),
        SVector::zeros(),
        Micros(0),
    )?;
    let sensors = SensorSuite::new(sensor_errors(), Seed::single(seed))?;
    let off = [AngularVelocity::default(); 4];
    Simulator::new(dynamics, sensors, off, SimulatorConfig::default())
}

/// The same, but in a hall: without wind, a magnetometer and a receiver, and with its nose to `heading`.
///
/// # Errors
///
/// None in practice: the numbers are good.
pub fn standing_in_a_hall(seed: u64, heading: Angle) -> Result<World, NavError> {
    let place = place()?;
    let below = LatitudeLongitude {
        latitude: place.latitude(),
        longitude: place.longitude(),
    };
    let environment = Environment {
        wind: Wind::Calm,
        ..environment()
    };
    let ground = Ground::grass(place.height());
    let (airframe, still) = (Multirotor::x500()?, SVector::zeros());
    let dynamics = FlightDynamics::on_ground(airframe, environment, ground, below, heading, still, Micros(0))?;
    let sensors = SensorErrors {
        gnss: None,
        mag: None,
        ..sensor_errors()
    };
    let sensors = SensorSuite::new(sensors, Seed::single(seed))?;
    let off = [AngularVelocity::default(); 4];
    Simulator::new(dynamics, sensors, off, SimulatorConfig::default())
}

/// An INS that starts a little beside the true state of `world`.
///
/// # Errors
///
/// None in practice: the numbers are good.
pub fn navigation(world: &World) -> Result<Navigation, Box<dyn std::error::Error>> {
    let truth = world.state();
    let state = NavState15::new(truth.position, truth.velocity, truth.attitude);
    let start = StartState {
        // The bias of the barometer: 500 Pa.
        sigmas: StartSigmas {
            baro_bias: meters(42.0),
            ..start_sigmas()
        },
        ..start_near(&state, world.time())?
    };
    Ok(navigation_from(&start)?)
}

/// The settings of an INS that also uses a barometer and a magnetometer.
pub fn navigation_config() -> InsConfig {
    InsConfig {
        magnetic_field: Some(magnetic_field()),
        ..ins_config()
    }
}

/// An INS that starts from `start`.
///
/// # Errors
///
/// Returns a [`NavError`] if the numbers of `start` can't be.
pub fn navigation_from(start: &StartState) -> Result<Navigation, NavError> {
    // --8<-- [start:filter]
    let filter: Ekf<NavState19<f64>> =
        Ekf::new(start.mean(), Dense::new(start.covariance()?)?)?.with_covariance_reset(true);
    let ins = Ins::new(filter, start.time, navigation_config())?;
    // --8<-- [end:filter]
    Ok(ins)
}

/// Where the vehicle of `world` is.
///
/// # Errors
///
/// None in practice: the position is near the plane.
pub fn position(world: &World) -> Result<PathPoint, strapdown::NavError> {
    let position = &world.state().position;
    let [north, east, _]: [f64; 3] = plane()?.to_local(position).get::<length::meter>().into();
    let height: Length = Geodetic::from_ecef(position)?.height();
    Ok(PathPoint {
        north: meters(north),
        east: meters(east),
        height,
    })
}
