//! Everything that the autopilot of a mission is told before it, as plain numbers in SI units.

use core::num::NonZeroU32;

use brant_flight::{AttitudeTuning, FixedWingResponse, Geofence, GeofenceError, MultirotorResponse, Place};
use serde::{Deserialize, Serialize};
use strapdown::nalgebra::Vector3;
use strapdown::uom::si::f64::{Acceleration, Angle, AngularVelocity, Length, MagneticFluxDensity, Time, Velocity};
use strapdown::uom::si::{acceleration, angle, angular_velocity, length, magnetic_flux_density, time, velocity};
use strapdown::{
    AccelBiasWalk, AccelNoise, BaroBiasWalk, BiasSigmas, BlockNoise, GateConfig, Geodetic, GyroBiasWalk, GyroNoise,
    HeadingOrigin, HealthLimits, InsConfig, InsNoise, LastingGnssError, LatitudeLongitude, MagBiasWalk, Micros,
    NavError, StatedHeading, Vec3, WindWalk,
};

use crate::laws::AnyCourseLaw;
use crate::navigator::{LateMeasurements, Sensors};

/// What the autopilot of a mission is told before it.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Settings {
    /// What flies.
    pub vehicle: VehicleSettings,
    /// The attitude controller.
    pub controller: ControllerSettings,
    /// The path law.
    pub guidance: GuidanceSettings,
    /// The navigation.
    pub estimator: EstimatorSettings,
    /// When the vehicle can be armed.
    pub arming: ArmingSettings,
    /// What the corners of the fences are measured from: the latitude and the longitude in radians, and the height above
    /// the ellipsoid in metres.
    pub origin: [f64; 3],
    /// How low and how high above the start it may fly, in metres.
    pub heights_m: [Option<f64>; 2],
}

/// What flies, and how quickly it gets to where it should be.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum VehicleSettings {
    /// The [x500](brant_flight::x500).
    Multirotor {
        /// The time for a position error, for an error of the velocity and for the wind, in seconds.
        times_s: [f64; 3],
        /// The speed at which it comes to a place at most, in m/s.
        approach_speed_m_s: f64,
    },
    /// The [Aerosonde](brant_flight::aerosonde).
    FixedWing {
        /// The time for the course, the height and the airspeed, and the one in which it learns, in seconds.
        times_s: [f64; 4],
        /// How much of an error of the height it answers at once.
        climb_gain: f64,
    },
}

impl VehicleSettings {
    /// Those of a multirotor.
    pub const fn of_multirotor(response: &MultirotorResponse) -> Self {
        Self::Multirotor {
            times_s: [
                response.position_time.value,
                response.velocity_time.value,
                response.wind_time.value,
            ],
            approach_speed_m_s: response.approach_speed.value,
        }
    }

    /// Those of a fixed-wing.
    pub const fn of_fixed_wing(response: &FixedWingResponse) -> Self {
        Self::FixedWing {
            times_s: [
                response.course_time.value,
                response.height_time.value,
                response.airspeed_time.value,
                response.learning_time.value,
            ],
            climb_gain: response.climb_gain,
        }
    }
}

pub(crate) fn multirotor_response(times_s: [f64; 3], approach_speed_m_s: f64) -> MultirotorResponse {
    let [position_time, velocity_time, wind_time] = times_s.map(Time::new::<time::second>);
    MultirotorResponse {
        position_time,
        velocity_time,
        wind_time,
        approach_speed: Velocity::new::<velocity::meter_per_second>(approach_speed_m_s),
    }
}

pub(crate) fn fixed_wing_response(times_s: [f64; 4], climb_gain: f64) -> FixedWingResponse {
    let [course_time, height_time, airspeed_time, learning_time] = times_s.map(Time::new::<time::second>);
    FixedWingResponse {
        course_time,
        height_time,
        airspeed_time,
        learning_time,
        climb_gain,
    }
}

/// An attitude controller with its gains.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum ControllerSettings {
    /// On the whole attitude at once.
    Geometric {
        /// In N m/rad.
        attitude: f64,
        /// In N m s/rad.
        rate: f64,
    },
    /// Three PIDs.
    Pid {
        /// In N m/rad.
        attitude: f64,
        /// In N m s/rad.
        rate: f64,
        /// In N m/rad.
        integral: f64,
    },
}

impl ControllerSettings {
    pub(crate) const fn tuning(&self) -> AttitudeTuning {
        match *self {
            Self::Geometric { attitude, rate } => AttitudeTuning {
                attitude,
                rate,
                integral: 0.0,
            },
            Self::Pid {
                attitude,
                rate,
                integral,
            } => AttitudeTuning {
                attitude,
                rate,
                integral,
            },
        }
    }
}

/// A path law with its settings.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum GuidanceSettings {
    /// A vector field around the path.
    VectorField {
        /// In radians.
        approach_angle: f64,
        /// In 1/m.
        gain: f64,
    },
    /// Aims at a point ahead on the path.
    LineOfSight {
        /// In metres.
        lookahead: f64,
    },
    /// The same with an integral.
    IntegralLineOfSight {
        /// In metres.
        lookahead: f64,
        /// In m/s.
        integral_gain: f64,
    },
    /// Aims at a point at a fixed distance from the vehicle.
    PurePursuit {
        /// In metres.
        lookahead: f64,
    },
}

impl GuidanceSettings {
    /// Those of `law`.
    pub const fn of(law: &AnyCourseLaw) -> Self {
        match law {
            AnyCourseLaw::VectorField(law) => Self::VectorField {
                approach_angle: law.approach_angle(),
                gain: law.gain(),
            },
            AnyCourseLaw::LineOfSight(law) => Self::LineOfSight {
                lookahead: law.lookahead(),
            },
            AnyCourseLaw::IntegralLineOfSight(law) => Self::IntegralLineOfSight {
                lookahead: law.lookahead(),
                integral_gain: law.integral_gain(),
            },
            AnyCourseLaw::PurePursuit(law) => Self::PurePursuit {
                lookahead: law.lookahead(),
            },
        }
    }
}

/// When the vehicle can be armed, and when it is lost.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct ArmingSettings {
    /// How uncertain it may be to take off.
    pub to_take_off: LimitSettings,
    /// How uncertain it may be to go on.
    pub to_go_on: LimitSettings,
    /// For how long it may be more uncertain than that, in microseconds.
    pub lasting_us: u64,
    /// How many times the stated noise its IMU may have.
    pub most_imu_noise: f64,
    /// Whether it waits for a barometer.
    pub needs_barometer: bool,
    /// Where it stands, if nothing shows it that.
    pub position: Option<ToldPosition>,
    /// Where its heading comes from.
    pub heading: HeadingSettings,
}

/// Limits of the uncertainty, as [`HealthLimits`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct LimitSettings {
    /// Of the position and the height in metres, the velocity in m/s, and the tilt and the heading in radians.
    sigmas: [f64; 5],
    /// For how long the position and the attitude are good without a measurement, in microseconds.
    silences_us: [u64; 2],
}

impl LimitSettings {
    /// The numbers of `limits`.
    pub const fn of(limits: &HealthLimits) -> Self {
        Self {
            sigmas: [
                limits.position.value,
                limits.height.value,
                limits.velocity.value,
                limits.tilt.value,
                limits.heading.value,
            ],
            silences_us: [limits.silence.0, limits.attitude_silence.0],
        }
    }

    pub(crate) fn limits(&self) -> HealthLimits {
        let [position, height, velocity, tilt, heading] = self.sigmas;
        let [silence, attitude_silence] = self.silences_us.map(Micros);
        HealthLimits {
            position: Length::new::<length::meter>(position),
            height: Length::new::<length::meter>(height),
            velocity: Velocity::new::<velocity::meter_per_second>(velocity),
            tilt: Angle::new::<angle::radian>(tilt),
            heading: Angle::new::<angle::radian>(heading),
            silence,
            attitude_silence,
        }
    }
}

/// A place that the vehicle is told.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct ToldPosition {
    /// The latitude and the longitude in radians, and the height above the ellipsoid in metres.
    pub place: [f64; 3],
    /// How far off that may be, in metres.
    pub sigma: f64,
}

/// Where the heading at the start comes from.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum HeadingSettings {
    /// The magnetometer.
    Magnetometer,
    /// The rotation of the Earth, by a good gyroscope.
    EarthRate,
    /// The vehicle is told.
    Told {
        /// The heading in radians.
        heading: f64,
        /// How far off that may be, in radians.
        sigma: f64,
    },
}

impl HeadingSettings {
    pub(crate) fn origin(self) -> HeadingOrigin {
        match self {
            Self::Magnetometer => HeadingOrigin::Magnetometer,
            Self::EarthRate => HeadingOrigin::EarthRate,
            Self::Told { heading, sigma } => HeadingOrigin::Stated(StatedHeading {
                heading: Angle::new::<angle::radian>(heading),
                sigma: Angle::new::<angle::radian>(sigma),
            }),
        }
    }
}

/// The latitude and the longitude in radians and the height in metres, as a place.
pub(crate) fn place([latitude, longitude, height]: [f64; 3]) -> Result<Geodetic, NavError> {
    let below = LatitudeLongitude {
        latitude: Angle::new::<angle::radian>(latitude),
        longitude: Angle::new::<angle::radian>(longitude),
    };
    Geodetic::new(below, Length::new::<length::meter>(height))
}

/// The navigation, which is an extended Kalman filter.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct EstimatorSettings {
    /// What it knows of the sensors.
    pub ins: InsSettings,
    /// The magnetic field of the Earth to the north, to the east and down, in tesla, with which the vehicle finds its
    /// heading before the flight.
    pub field_at_rest: [f64; 3],
    /// The same for the flight, if that uses the magnetometer. Both are looked up on the desktop.
    pub field_in_flight: Option<[f64; 3]>,
    /// How far off the sensors may be: the accelerometer in m/s², the gyroscope in rad/s, the barometer in metres and the
    /// magnetometer in tesla.
    pub bias_sigmas: [f64; 4],
    /// What the standard deviations of the GNSS receiver are multiplied with.
    pub gnss_scale: f64,
    /// Which sensors it uses beside the IMU and GNSS.
    pub sensors: Sensors,
    /// What it does with measurements that come late.
    pub late: LateMeasurements,
}

impl EstimatorSettings {
    pub(crate) fn bias_sigmas(&self) -> BiasSigmas {
        let [accel, gyro, baro, mag] = self.bias_sigmas;
        BiasSigmas {
            accel: Acceleration::new::<acceleration::meter_per_second_squared>(accel),
            gyro: AngularVelocity::new::<angular_velocity::radian_per_second>(gyro),
            baro: Length::new::<length::meter>(baro),
            mag: MagneticFluxDensity::new::<magnetic_flux_density::tesla>(mag),
        }
    }

    pub(crate) fn at_rest(&self) -> InsConfig {
        self.ins.config(Some(self.field_at_rest))
    }

    pub(crate) fn in_flight(&self) -> InsConfig {
        self.ins.config(self.field_in_flight)
    }
}

/// An [`InsConfig`] as plain numbers, without the magnetic field.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct InsSettings {
    /// The noise of the accelerometer and the gyroscope, and the walks of the accelerometer, the gyroscope, the barometer,
    /// the magnetometer and the wind.
    noise: [f64; 7],
    lever_arm: [f64; 3],
    filter_interval_us: u64,
    gate: Option<(f64, f64, Option<NonZeroU32>)>,
    unmodeled_field: f64,
    lasting_gnss_error: Option<[f64; 3]>,
    gnss_timing_error: f64,
    unmodeled_gnss_velocity: f64,
    unaided_acceleration: Option<f64>,
    moves_nose_first: bool,
    least_airspeed: f64,
    sideslip: Option<f64>,
}

impl InsSettings {
    /// The numbers of `config`. `None` if it has settings that these can't hold: states of blocks, limits for a
    /// standstill, or lasting errors of more GNSS receivers.
    pub fn of(config: &InsConfig) -> Option<Self> {
        let noise = &config.noise;
        let settings = Self {
            noise: [
                noise.accel.si(),
                noise.gyro.si(),
                noise.accel_bias.si(),
                noise.gyro_bias.si(),
                noise.baro_bias.si(),
                noise.mag_bias.si(),
                noise.wind.si(),
            ],
            lever_arm: (*config.gnss_lever_arm.si()).into(),
            filter_interval_us: config.filter_interval.0,
            gate: config
                .gate
                .map(|gate| (gate.probability, gate.inflation, gate.forced_after)),
            unmodeled_field: config.unmodeled_magnetic_field.value,
            lasting_gnss_error: match config.lasting_gnss_error {
                LastingGnssError::AsStated | LastingGnssError::AsStatedByMore(_) => None,
                LastingGnssError::NorthEastDown(axes) => Some(axes.map(|axis| axis.value)),
            },
            gnss_timing_error: config.gnss_timing_error.value,
            unmodeled_gnss_velocity: config.unmodeled_gnss_velocity.value,
            unaided_acceleration: config.unaided_acceleration.map(|most| most.value),
            moves_nose_first: config.moves_nose_first,
            least_airspeed: config.least_airspeed.value,
            sideslip: config.sideslip.map(|angle| angle.value),
        };
        let field = config.magnetic_field.map(|field| (*field.si()).into());
        (settings.config(field) == *config).then_some(settings)
    }

    fn config(&self, field: Option<[f64; 3]>) -> InsConfig {
        let [accel, gyro, accel_bias, gyro_bias, baro_bias, mag_bias, wind] = self.noise;
        let noise = InsNoise {
            accel: AccelNoise::from_si(accel),
            gyro: GyroNoise::from_si(gyro),
            accel_bias: AccelBiasWalk::from_si(accel_bias),
            gyro_bias: GyroBiasWalk::from_si(gyro_bias),
            baro_bias: BaroBiasWalk::from_si(baro_bias),
            mag_bias: MagBiasWalk::from_si(mag_bias),
            wind: WindWalk::from_si(wind),
            blocks: BlockNoise::DEFAULT,
        };
        InsConfig {
            gnss_lever_arm: Vec3::from_si(Vector3::from(self.lever_arm)),
            filter_interval: Micros(self.filter_interval_us),
            gate: self.gate.map(|(probability, inflation, forced_after)| GateConfig {
                probability,
                inflation,
                forced_after,
            }),
            magnetic_field: field.map(|field| Vec3::from_si(Vector3::from(field))),
            unmodeled_magnetic_field: MagneticFluxDensity::new::<magnetic_flux_density::tesla>(self.unmodeled_field),
            lasting_gnss_error: self.lasting_gnss_error.map_or(LastingGnssError::AsStated, |axes| {
                LastingGnssError::NorthEastDown(axes.map(Length::new::<length::meter>))
            }),
            gnss_timing_error: Time::new::<time::second>(self.gnss_timing_error),
            unmodeled_gnss_velocity: Velocity::new::<velocity::meter_per_second>(self.unmodeled_gnss_velocity),
            unaided_acceleration: self
                .unaided_acceleration
                .map(Acceleration::new::<acceleration::meter_per_second_squared>),
            moves_nose_first: self.moves_nose_first,
            least_airspeed: Velocity::new::<velocity::meter_per_second>(self.least_airspeed),
            sideslip: self.sideslip.map(Angle::new::<angle::radian>),
            standstill: None,
            ..InsConfig::new(noise)
        }
    }
}

/// How many corners one [`FenceSettings`] holds: as many as a [`Geofence`].
const CORNERS: usize = brant_flight::MOST_CORNERS;

/// A geofence as plain numbers, in metres.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct FenceSettings {
    corners: [Option<[f64; 2]>; CORNERS],
    is_keep_in: bool,
    bottom: Option<f64>,
    top: Option<f64>,
}

impl FenceSettings {
    /// The numbers of `fence`.
    pub fn of(fence: &Geofence) -> Self {
        let mut corners = [None; CORNERS];
        for (corner, place) in corners.iter_mut().zip(fence.places()) {
            *corner = Some([place.north.value, place.east.value]);
        }
        Self {
            corners,
            is_keep_in: fence.is_keep_in(),
            bottom: fence.bottom().map(|height| height.value),
            top: fence.top().map(|height| height.value),
        }
    }

    pub(crate) fn fence(&self) -> Result<Geofence, GeofenceError> {
        let metres = Length::new::<length::meter>;
        let mut places = [Place {
            north: metres(0.0),
            east: metres(0.0),
        }; CORNERS];
        let mut count = 0_usize;
        for (place, [north, east]) in places.iter_mut().zip(self.corners.iter().flatten()) {
            *place = Place {
                north: metres(*north),
                east: metres(*east),
            };
            count = count.saturating_add(1);
        }
        let places = places.get(..count).unwrap_or(&[]);
        if self.is_keep_in {
            Geofence::keep_in(places)
        } else {
            Geofence::keep_out_volume(places, self.bottom.map(metres), self.top.map(metres))
        }
    }
}
