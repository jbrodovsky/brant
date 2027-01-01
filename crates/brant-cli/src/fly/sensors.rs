//! The sensors of a flight, as `strapdown-physics` simulates them.

use strapdown::uom::si::f64::{Angle, AngularVelocity, Length, MagneticFluxDensity, Pressure, Time, Velocity};
use strapdown::uom::si::magnetic_flux_density::microtesla;
use strapdown::uom::si::pressure::pascal;
use strapdown::uom::si::{acceleration, angle, angular_velocity, length, time, velocity};
use strapdown::{AccelBiasWalk, AccelNoise, GyroBiasWalk, GyroNoise, Micros, SourceId, Vec3};
use strapdown_physics::{
    AirspeedErrors, BaroErrors, GnssErrors, GnssLastingErrors, ImuErrors, MagErrors, OdometryErrors, PoseErrors,
    RangeErrors, Seed, SensorErrors, SensorSuite,
};

use super::error::{FlightError, Section};
use super::local::POSE;
use super::sources::Sources;
use super::world::start_sigmas;
use crate::config::{
    AirspeedConfig, BaroConfig, BaroModel, GnssConfig, GnssModel, ImuConfig, LastingErrorConfig, MagConfig, MagModel,
    OdometryKind, OdometrySensorConfig, PoseSensorConfig, RangeConfig, SensorsConfig,
};

/// The most GNSS receivers of a vehicle.
pub(super) const MOST_RECEIVERS: u8 = 3;

/// The simulated sensors that `config` asks for, with only these `sources` of errors.
pub(super) fn suite(config: &SensorsConfig, sources: Sources, seed: u64) -> Result<SensorSuite, FlightError> {
    let errors = sources.limit(all_errors(config)?);
    SensorSuite::new(errors, Seed::single(seed)).map_err(|error| Section::new("[sensors]").refuse(error))
}

/// The simulated sensors that `config` asks for, and something that sees the `pose` of the vehicle.
pub(super) fn suite_with(
    config: &SensorsConfig,
    pose: Option<PoseErrors>,
    seed: u64,
) -> Result<SensorSuite, FlightError> {
    let errors = SensorErrors {
        pose,
        ..all_errors(config)?
    };
    SensorSuite::new(errors, Seed::single(seed)).map_err(|error| Section::new("[sensors]").refuse(error))
}

pub(crate) fn all_errors(config: &SensorsConfig) -> Result<SensorErrors, FlightError> {
    let section = Section::new("[sensors]");
    let (imu, spare_imus) = all_imu_errors(&config.imu)?;
    if config.lidar.is_some() {
        return Err(section.refuse("lidar: a flight can't use one yet"));
    }
    if let Some(tags) = &config.tags {
        crate::tags::tag_locator(tags).map_err(|error| Section::new("[sensors.tags]").refuse(error))?;
    }
    let gnss = config.gnss.as_ref().map(gnss_errors).transpose()?;
    let gnss_delay = config.gnss.as_ref().map_or(Ok(Micros(0)), gnss_delay)?;
    Ok(SensorErrors {
        gnss,
        more_gnss: [1, 2].map(|others| gnss.filter(|_| config.receivers() > others)),
        gnss_delay,
        baro: config.baro.as_ref().map(baro_errors).transpose()?,
        mag: config.mag.as_ref().map(mag_errors).transpose()?,
        airspeed: config.airspeed.as_ref().map(airspeed_errors).transpose()?,
        range: config.range.as_ref().map(range_errors).transpose()?,
        odometry: both_odometry_errors(&config.odometry)?,
        spare_imus,
        ..SensorErrors::new(imu)
    })
}

/// The errors of what shows the position and the heading in a local frame.
pub(super) fn pose_errors(config: &PoseSensorConfig) -> Result<PoseErrors, FlightError> {
    let section = Section::new("[navigation.pose]");
    let heading = section.more_than_zero("heading_deg", config.heading_deg)?;
    Ok(PoseErrors {
        source: POSE,
        position: meters(section.more_than_zero("position_m", config.position_m)?),
        heading: Some(Angle::new::<angle::degree>(heading)),
        lever_arm: Vec3::zeros(),
        interval: interval(&section, Some(config.interval_s), Micros(0))?,
        // Between two samples of the IMU.
        first_at: Micros(1_000),
        delay: delay(&section, config.delay_s)?,
    })
}

/// Refuses sensors with which a vehicle on the ground can't find out where it is and where it points. It would wait for them
/// and never take off.
pub(super) fn check_for_mission(config: &SensorsConfig, positions_from_outside: bool) -> Result<(), FlightError> {
    let refuse = |problem: &str| Err(Section::new("[sensors]").refuse(problem));
    if config.mag.is_none() {
        return refuse(
            "mag: a flight from the ground needs a magnetometer to find its heading before it takes off, also if its \
             estimator doesn't use it in the air. Add `[sensors.mag]`, or `[mag]` in a file of its own",
        );
    }
    if config.gnss.is_none() && !positions_from_outside {
        return refuse(
            "gnss: a flight from the ground needs its position before it takes off. Add `[sensors.gnss]`, or `[gnss]` in \
             a file of its own, or let another program send it, with `[mavlink.odometry]`",
        );
    }
    Ok(())
}

/// The errors of the first IMU and of the spare ones.
fn all_imu_errors(configs: &[ImuConfig]) -> Result<(ImuErrors, [Option<ImuErrors>; 2]), FlightError> {
    let numbered = |number, config| imu_errors(&Section::new(&format!("`[[sensors.imu]]` number {number}")), config);
    match configs {
        [] => Err(Section::new("[sensors]").refuse(
            "imu: a flight needs an IMU, because the autopilot's estimator can't move on with odometry yet. Add \
             `[sensors.imu]`, or `[imu]` in a file of its own",
        )),
        [one] => Ok((imu_errors(&Section::new("[sensors.imu]"), one)?, [None; 2])),
        [one, two] => Ok((numbered(1, one)?, [Some(numbered(2, two)?), None])),
        [one, two, three] => Ok((numbered(1, one)?, [Some(numbered(2, two)?), Some(numbered(3, three)?)])),
        _ => Err(Section::new("`[[sensors.imu]]`").refuse("there can be three at most")),
    }
}

/// The errors of the IMU of a robot in rooms, if it has one.
pub(crate) fn only_imu_errors(configs: &[ImuConfig]) -> Result<Option<ImuErrors>, FlightError> {
    match configs {
        [] => Ok(None),
        [one] => imu_errors(&Section::new("[sensors.imu]"), one).map(Some),
        _ => Err(Section::new("[sensors]").refuse("imu: a robot in rooms can't use more than one yet")),
    }
}

fn imu_errors(section: &Section, config: &ImuConfig) -> Result<ImuErrors, FlightError> {
    let scale = section.more_than_zero("noise_scale", config.noise_scale)?;
    let stated = |key, number: Option<f64>| number.map(|number| section.zero_or_more(key, number)).transpose();
    let accel_noise = stated("accel_noise_m_s2_per_sqrt_hz", config.accel_noise_m_s2_per_sqrt_hz)?;
    let gyro_noise = stated("gyro_noise_rad_s_per_sqrt_hz", config.gyro_noise_rad_s_per_sqrt_hz)?;
    let accel_walk = section.zero_or_more("accel_bias_walk_m_s2_per_sqrt_s", config.accel_bias_walk())?;
    let gyro_walk = section.zero_or_more("gyro_bias_walk_rad_s_per_sqrt_s", config.gyro_bias_walk())?;
    let model = config.model.errors().with_vibration(scale);
    let sigmas = start_sigmas();
    Ok(ImuErrors {
        accel_noise: accel_noise.map_or(
            model.accel_noise,
            AccelNoise::per_root_hertz::<acceleration::meter_per_second_squared>,
        ),
        gyro_noise: gyro_noise.map_or(
            model.gyro_noise,
            GyroNoise::per_root_hertz::<angular_velocity::radian_per_second>,
        ),
        accel_turn_on: sigmas.accel_bias,
        gyro_turn_on: sigmas.gyro_bias,
        accel_bias_walk: AccelBiasWalk::per_root_second::<acceleration::meter_per_second_squared>(accel_walk),
        gyro_bias_walk: GyroBiasWalk::per_root_second::<angular_velocity::radian_per_second>(gyro_walk),
        ..model
    })
}

pub(crate) fn gnss_errors(config: &GnssConfig) -> Result<GnssErrors, FlightError> {
    let section = Section::new("[sensors.gnss]");
    if !(1..=MOST_RECEIVERS).contains(&config.receivers) {
        return Err(section.refuse(format!("receivers: it has to be from 1 to {MOST_RECEIVERS}")));
    }
    let model = match config.model {
        None => GnssErrors {
            position_ned: [1.5, 1.5, 3.0].map(meters),
            velocity_ned: [0.1, 0.1, 0.2].map(meters_per_second),
            interval: Micros(1_000_000),
            first_at: Micros(0),
            ..GnssErrors::zed_f9p_rtk()
        },
        Some(GnssModel::ZedF9pRtk) => GnssErrors::zed_f9p_rtk(),
        Some(GnssModel::Own(errors)) => errors,
    };
    let sigmas = |key, numbers: Option<[f64; 3]>| {
        numbers
            .map(|numbers| section.all_more_than_zero(key, numbers))
            .transpose()
    };
    let position = sigmas("position_ned_m", config.position_ned_m)?;
    let velocity = sigmas("velocity_ned_m_s", config.velocity_ned_m_s)?;
    let interval = interval(&section, config.interval_s, model.interval)?;
    let lasting = config.lasting.as_ref().map(|lasting| lasting_errors(lasting, &section));
    for component in config.lever_arm_m {
        section.finite("lever_arm_m", component)?;
    }
    let [forward, right, down] = config.lever_arm_m;
    Ok(GnssErrors {
        position_ned: position.map_or(model.position_ned, |sigmas| sigmas.map(meters)),
        velocity_ned: velocity.map_or(model.velocity_ned, |sigmas| sigmas.map(meters_per_second)),
        interval,
        // Between two samples of the IMU, as those of a real receiver are.
        first_at: Micros(interval.0.saturating_add(2_000)),
        lever_arm: Vec3::forward_right_down::<length::meter>(forward, right, down),
        lasting: lasting.transpose()?.or(model.lasting),
        ..model
    })
}

/// The errors of that receiver that last. Those of its velocity don't.
fn lasting_errors(config: &LastingErrorConfig, section: &Section) -> Result<GnssLastingErrors, FlightError> {
    let position = section.all_more_than_zero("lasting.position_ned_m", config.position_ned_m)?;
    let time_constant = section.within("lasting.time_constant_s", config.time_constant_s, &(0.001..=1e6))?;
    let time_constant = Time::new::<time::second>(time_constant);
    Ok(GnssLastingErrors {
        position_ned: position.map(meters),
        position_time_constant: time_constant,
        velocity_ned: [Velocity::default(); 3],
        velocity_time_constant: time_constant,
    })
}

/// How late the fixes of the receiver come.
pub(crate) fn gnss_delay(config: &GnssConfig) -> Result<Micros, FlightError> {
    delay(&Section::new("[sensors.gnss]"), config.delay_s)
}

fn baro_errors(config: &BaroConfig) -> Result<BaroErrors, FlightError> {
    let section = Section::new("[sensors.baro]");
    let standard = BaroErrors {
        noise: pascals(2.0),
        bias: pascals(500.0),
        bias_time_constant: Time::new::<time::hour>(24.0),
        limit: pascals(125_000.0),
        interval: Micros(40_000),
        first_at: Micros(1_000),
        delay: Micros(0),
    };
    let model = match config.model {
        None => standard,
        Some(BaroModel::Bmp388) => BaroErrors {
            noise: BaroErrors::bmp388().noise,
            interval: BaroErrors::bmp388().interval,
            ..standard
        },
        // A file that doesn't state the accuracy leaves the bias of a usual one.
        Some(BaroModel::Own(own)) => BaroErrors {
            noise: own.noise,
            interval: own.interval,
            limit: own.limit,
            bias: if own.bias > pascals(0.0) {
                own.bias
            } else {
                standard.bias
            },
            ..standard
        },
    };
    let stated = config.noise_pa.map(|noise| section.zero_or_more("noise_pa", noise));
    Ok(BaroErrors {
        noise: stated.transpose()?.map_or(model.noise, pascals),
        interval: interval(&section, config.interval_s, model.interval)?,
        ..model
    })
}

fn mag_errors(config: &MagConfig) -> Result<MagErrors, FlightError> {
    let section = Section::new("[sensors.mag]");
    let standard = MagErrors {
        noise: MagneticFluxDensity::new::<microtesla>(0.5),
        bias: start_sigmas().mag_bias,
        bias_time_constant: Time::new::<time::hour>(1_000.0),
        limit: MagneticFluxDensity::new::<microtesla>(4_900.0),
        interval: Micros(100_000),
        first_at: Micros(3_000),
        delay: Micros(0),
    };
    let of_the_part = |part: MagErrors| (part.noise, part.limit, part.interval);
    let (noise, limit, model_interval) = match config.model {
        None => of_the_part(standard),
        Some(MagModel::Rm3100) => of_the_part(MagErrors::rm3100()),
        Some(MagModel::Own(own)) => of_the_part(own),
    };
    let stated = config.noise_ut.map(|noise| section.zero_or_more("noise_ut", noise));
    Ok(MagErrors {
        noise: stated
            .transpose()?
            .map_or(noise, MagneticFluxDensity::new::<microtesla>),
        limit,
        interval: interval(&section, config.interval_s, model_interval)?,
        ..standard
    })
}

fn airspeed_errors(config: &AirspeedConfig) -> Result<AirspeedErrors, FlightError> {
    let section = Section::new("[sensors.airspeed]");
    Ok(AirspeedErrors {
        noise: pascals(section.zero_or_more("noise_pa", config.noise_pa)?),
        bias: pascals(5.0),
        bias_time_constant: Time::new::<time::second>(300.0),
        limit: pascals(4_000.0),
        interval: interval(&section, Some(config.interval_s), Micros(0))?,
        first_at: Micros(2_000),
        delay: Micros(0),
    })
}

fn range_errors(config: &RangeConfig) -> Result<RangeErrors, FlightError> {
    let section = Section::new("[sensors.range]");
    Ok(RangeErrors {
        noise: meters(section.zero_or_more("noise_m", config.noise_m)?),
        bias: meters(0.02),
        bias_time_constant: Time::new::<time::second>(60.0),
        limit: meters(section.more_than_zero("limit_m", config.limit_m)?),
        interval: interval(&section, Some(config.interval_s), Micros(0))?,
        first_at: Micros(3_000),
        delay: Micros(0),
    })
}

/// The errors of up to two odometry sensors. The samples of the first say that they are from source 1, and those of the
/// other from source 2.
pub(crate) fn both_odometry_errors(
    configs: &[OdometrySensorConfig],
) -> Result<[Option<OdometryErrors>; 2], FlightError> {
    match configs {
        [] => Ok([None, None]),
        [one] => Ok([Some(odometry_errors(one, 1)?), None]),
        [one, other] => Ok([Some(odometry_errors(one, 1)?), Some(odometry_errors(other, 2)?)]),
        _ => Err(Section::new("`[[sensors.odometry]]`").refuse("there can be two at most")),
    }
}

/// The errors of the odometry sensor with this `number`, counted from 1.
fn odometry_errors(config: &OdometrySensorConfig, number: u8) -> Result<OdometryErrors, FlightError> {
    let section = Section::new(&format!("`[[sensors.odometry]]` number {number}"));
    let kind = match config.kind {
        OdometryKind::Wheels => WHEELS,
        OdometryKind::Visual => VISUAL,
    };
    let sigma = |key, stated: Option<f64>, default| section.more_than_zero(key, stated.unwrap_or(default));
    let scale = |key, stated: Option<f64>, default| section.zero_or_more(key, stated.unwrap_or(default));
    let turn_rate = sigma("turn_rate_rad_s", config.turn_rate_rad_s, kind.turn_rate_rad_s)?;
    Ok(OdometryErrors {
        source: SourceId(number),
        forward: Some(meters_per_second(sigma(
            "forward_m_s",
            config.forward_m_s,
            kind.speed_m_s,
        )?)),
        right: Some(meters_per_second(sigma("right_m_s", config.right_m_s, kind.speed_m_s)?)),
        turn_rate: Some(AngularVelocity::new::<angular_velocity::radian_per_second>(turn_rate)),
        speed_scale: scale("speed_scale", config.speed_scale, 0.005)?,
        turn_scale: scale("turn_scale", config.turn_scale, 0.01)?,
        interval: interval(&section, config.interval_s, kind.interval)?,
        first_at: Micros(0),
        delay: delay(&section, config.delay_s.unwrap_or(kind.delay_s))?,
    })
}

/// The numbers in which one kind of odometry differs from another.
struct OdometryNumbers {
    speed_m_s: f64,
    turn_rate_rad_s: f64,
    interval: Micros,
    delay_s: f64,
}

/// Those of the robot in `brant drive`.
const WHEELS: OdometryNumbers = OdometryNumbers {
    speed_m_s: 0.01,
    turn_rate_rad_s: 0.05,
    interval: Micros(20_000),
    delay_s: 0.0,
};

const VISUAL: OdometryNumbers = OdometryNumbers {
    speed_m_s: 0.02,
    turn_rate_rad_s: 0.02,
    interval: Micros(50_000),
    delay_s: 0.04,
};

/// The `interval_s` that a sensor is stated to have, or else its `default`.
pub(super) fn interval(section: &Section, stated: Option<f64>, default: Micros) -> Result<Micros, FlightError> {
    let Some(seconds) = stated else {
        return Ok(default);
    };
    let seconds = section.within("interval_s", seconds, &(0.001..=1e6))?;
    Micros::from_seconds(seconds).ok_or_else(|| section.refuse("interval_s: it can't be counted in microseconds"))
}

fn delay(section: &Section, seconds: f64) -> Result<Micros, FlightError> {
    let seconds = section.within("delay_s", seconds, &(0.0..=1.0))?;
    Micros::from_seconds(seconds).ok_or_else(|| section.refuse("delay_s: it can't be counted in microseconds"))
}

fn meters(number: f64) -> Length {
    Length::new::<length::meter>(number)
}

fn meters_per_second(number: f64) -> Velocity {
    Velocity::new::<velocity::meter_per_second>(number)
}

fn pascals(number: f64) -> Pressure {
    Pressure::new::<pascal>(number)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A model fills in what its datasheet says, and a number that is stated wins over it.
    #[test]
    fn a_model_has_the_numbers_of_its_datasheet() {
        let gnss = GnssConfig {
            model: Some(GnssModel::ZedF9pRtk),
            ..GnssConfig::default()
        };
        let (errors, zed) = (gnss_errors(&gnss).unwrap(), GnssErrors::zed_f9p_rtk());
        assert_eq!(
            (errors.position_ned, errors.velocity_ned),
            (zed.position_ned, zed.velocity_ned)
        );
        assert_eq!(errors.interval, zed.interval);
        let slower = GnssConfig {
            interval_s: Some(0.2),
            ..gnss
        };
        let slower = gnss_errors(&slower).unwrap();
        assert_eq!(
            (slower.interval, slower.position_ned),
            (Micros(200_000), zed.position_ned)
        );

        let baro = BaroConfig {
            model: Some(BaroModel::Bmp388),
            ..BaroConfig::default()
        };
        let (errors, bmp388) = (baro_errors(&baro).unwrap(), BaroErrors::bmp388());
        assert_eq!((errors.noise, errors.interval), (bmp388.noise, bmp388.interval));
        let noisy = BaroConfig {
            noise_pa: Some(4.0),
            ..baro
        };
        let noisy = baro_errors(&noisy).unwrap();
        assert_eq!((noisy.noise, noisy.interval), (pascals(4.0), bmp388.interval));

        let mag = MagConfig {
            model: Some(MagModel::Rm3100),
            ..MagConfig::default()
        };
        let (errors, rm3100) = (mag_errors(&mag).unwrap(), MagErrors::rm3100());
        assert_eq!(
            (errors.noise, errors.limit, errors.interval),
            (rm3100.noise, rm3100.limit, rm3100.interval)
        );
    }

    #[test]
    fn each_key_of_odometry_arrives() {
        let config = OdometrySensorConfig {
            kind: OdometryKind::Wheels,
            forward_m_s: Some(0.1),
            right_m_s: Some(0.2),
            turn_rate_rad_s: Some(0.3),
            speed_scale: Some(0.4),
            turn_scale: Some(0.5),
            interval_s: Some(0.6),
            delay_s: Some(0.7),
        };
        let expected = OdometryErrors {
            source: SourceId(2),
            forward: Some(meters_per_second(0.1)),
            right: Some(meters_per_second(0.2)),
            turn_rate: Some(AngularVelocity::new::<angular_velocity::radian_per_second>(0.3)),
            speed_scale: 0.4,
            turn_scale: 0.5,
            interval: Micros(600_000),
            first_at: Micros(0),
            delay: Micros(700_000),
        };
        assert_eq!(odometry_errors(&config, 2).unwrap(), expected);
    }

    #[test]
    fn each_key_of_a_range_finder_arrives() {
        let config = RangeConfig {
            noise_m: 0.1,
            limit_m: 12.0,
            interval_s: 0.05,
        };
        let errors = range_errors(&config).unwrap();
        assert_eq!((errors.noise, errors.limit), (meters(0.1), meters(12.0)));
        assert_eq!(errors.interval, Micros(50_000));
    }
}
