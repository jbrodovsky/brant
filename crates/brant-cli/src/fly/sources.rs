//! What makes the estimator of a flight wrong, and flights in which only a part of that does.

use strapdown::uom::si::{acceleration, angular_velocity};
use strapdown::{AccelBiasWalk, AccelNoise, Covariance, FixVelocity, GyroBiasWalk, GyroNoise, SensorSample};
use strapdown_physics::{ImuErrors, SensorErrors};

/// Something that makes the estimator of a flight wrong.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ErrorSource {
    /// The bias of the accelerometer: the one at the start, and how it wanders.
    AccelBias,
    /// The noise of the accelerometer.
    AccelNoise,
    /// The bias of the gyroscope: the one at the start, and how it wanders.
    GyroBias,
    /// The noise of the gyroscope.
    GyroNoise,
    /// The errors of the GNSS fixes.
    Gnss,
    /// The noise and the bias of the barometer.
    Baro,
    /// The noise and the bias of the magnetometer.
    Mag,
    /// How far off the estimator starts in the air. A mission from the ground has no such error: there, the vehicle works
    /// its start out with its sensors.
    Start,
}

impl ErrorSource {
    /// Every one.
    pub const ALL: [Self; 8] = [
        Self::AccelBias,
        Self::AccelNoise,
        Self::GyroBias,
        Self::GyroNoise,
        Self::Gnss,
        Self::Baro,
        Self::Mag,
        Self::Start,
    ];

    /// What a table calls it.
    pub const fn name(self) -> &'static str {
        match self {
            Self::AccelBias => "accelerometer bias",
            Self::AccelNoise => "accelerometer noise",
            Self::GyroBias => "gyroscope bias",
            Self::GyroNoise => "gyroscope noise",
            Self::Gnss => "GNSS",
            Self::Baro => "barometer",
            Self::Mag => "magnetometer",
            Self::Start => "start in the air",
        }
    }
}

/// Which sources there are in a flight.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Sources {
    /// All of them, as in every ordinary flight.
    All,
    Only(ErrorSource),
    None,
}

/// What is left of the noise of a sensor in a flight without that source. A simulated sensor states the noise that it has, so
/// this has to be more than nothing: an estimator refuses a sample that is said to be exact. See [`Sources::restate`].
const NOISE_LEFT: f64 = 1e-3;

impl Sources {
    pub(crate) fn has(self, source: ErrorSource) -> bool {
        match self {
            Self::All => true,
            Self::Only(only) => only == source,
            Self::None => false,
        }
    }

    fn limit_imu(self, imu: &mut ImuErrors) {
        if !self.has(ErrorSource::AccelBias) {
            imu.accel_turn_on *= 0.0;
            imu.accel_bias_walk = AccelBiasWalk::per_root_second::<acceleration::meter_per_second_squared>(0.0);
        }
        if !self.has(ErrorSource::AccelNoise) {
            imu.accel_noise = AccelNoise::per_root_hertz::<acceleration::meter_per_second_squared>(0.0);
        }
        if !self.has(ErrorSource::GyroBias) {
            imu.gyro_turn_on *= 0.0;
            imu.gyro_bias_walk = GyroBiasWalk::per_root_second::<angular_velocity::radian_per_second>(0.0);
        }
        if !self.has(ErrorSource::GyroNoise) {
            imu.gyro_noise = GyroNoise::per_root_hertz::<angular_velocity::radian_per_second>(0.0);
        }
    }

    /// The `errors` that these sources leave. Those of the sensors that the estimator doesn't use stay. The samples then need
    /// [`restate`](Self::restate).
    pub(super) fn limit(self, mut errors: SensorErrors) -> SensorErrors {
        self.limit_imu(&mut errors.imu);
        for imu in errors.spare_imus.iter_mut().flatten() {
            self.limit_imu(imu);
        }
        if let Some(gnss) = errors.gnss.as_mut().filter(|_| !self.has(ErrorSource::Gnss)) {
            gnss.position_ned = gnss.position_ned.map(|sigma| sigma * NOISE_LEFT);
            gnss.velocity_ned = gnss.velocity_ned.map(|sigma| sigma * NOISE_LEFT);
        }
        if let Some(baro) = errors.baro.as_mut().filter(|_| !self.has(ErrorSource::Baro)) {
            baro.noise *= NOISE_LEFT;
            baro.bias *= 0.0;
        }
        if let Some(mag) = errors.mag.as_mut().filter(|_| !self.has(ErrorSource::Mag)) {
            mag.noise *= NOISE_LEFT;
            mag.bias *= 0.0;
        }
        errors
    }

    /// Makes `sample` state the noise that its sensor has with all sources. So the estimator weighs it as in any other flight,
    /// and only what it reads is different.
    pub(super) fn restate(self, sample: &mut SensorSample) {
        match sample {
            SensorSample::Gnss(fix) if !self.has(ErrorSource::Gnss) => {
                let factor = NOISE_LEFT.powi(-2);
                fix.position_covariance = Covariance::from_si(fix.position_covariance.si() * factor);
                match &mut fix.velocity {
                    FixVelocity::None => {}
                    FixVelocity::Ground { covariance, .. } => {
                        *covariance = Covariance::from_si(covariance.si() * factor);
                    }
                    FixVelocity::Full { covariance, .. } => {
                        *covariance = Covariance::from_si(covariance.si() * factor);
                    }
                }
            }
            SensorSample::Baro(baro) if !self.has(ErrorSource::Baro) => baro.sigma /= NOISE_LEFT,
            SensorSample::Mag(mag) if !self.has(ErrorSource::Mag) => mag.sigma /= NOISE_LEFT,
            _ => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use strapdown_physics::{ImuErrors, SensorErrors};

    use super::{ErrorSource, Sources};

    /// A budget would call the errors of a spare IMU those of something else.
    #[test]
    fn a_source_goes_from_every_imu() {
        let imu = ImuErrors::bmi088();
        let errors = SensorErrors {
            spare_imus: [Some(imu), None],
            ..SensorErrors::new(imu)
        };
        let noise = Sources::Only(ErrorSource::GyroNoise).limit(errors);
        assert_eq!(noise.imu.gyro_noise, imu.gyro_noise);
        assert_ne!(noise.imu.accel_noise, imu.accel_noise);
        assert_eq!(noise.spare_imus, [Some(noise.imu), None]);
        assert_eq!(Sources::All.limit(errors), errors);
    }
}
