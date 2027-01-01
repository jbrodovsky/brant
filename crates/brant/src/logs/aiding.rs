//! The sensors besides the IMU and GNSS that help a filter.

use strapdown::uom::si::f64::{MagneticFluxDensity, Pressure};
use strapdown::uom::si::{magnetic_flux_density, pressure};
use strapdown::{AirspeedSample, BaroSample, MagSample, Micros, SensorEvent, SensorSample, Vec3};

/// The density of the air at sea level in the standard atmosphere, in kg/m³. An indicated airspeed is worked out with it.
const SEA_LEVEL_DENSITY: f64 = 1.225;

// Logs don't say how good these sensors are. These standard deviations are the defaults of PX4's estimator.
/// Of a pressure in Pa: those of 3.5 m of height at sea level (`EKF2_BARO_NOISE`).
const PRESSURE_SIGMA: f64 = 42.0;
/// Of each component of a magnetic field in microteslas (`EKF2_MAG_NOISE`).
const FIELD_SIGMA: f64 = 5.0;
/// Of an indicated airspeed in m/s (`EKF2_EAS_NOISE`).
const AIRSPEED_SIGMA: f64 = 1.4;

/// What one of these sensors measured.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Reading {
    /// The pressure of the air in Pa.
    Pressure(f64),
    /// The magnetic field along the axes forward, right and down, in gauss.
    Field([f64; 3]),
    /// The indicated airspeed in m/s.
    Airspeed(f64),
}

/// A [`Reading`] and when it was.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct AidingSample {
    /// The time since the autopilot started, in microseconds.
    pub time_us: u64,
    pub reading: Reading,
}

impl AidingSample {
    /// This sample for a filter.
    pub(super) fn event(&self) -> SensorEvent {
        let time = Micros(self.time_us);
        SensorEvent {
            measured_at: time,
            available_at: time,
            sample: match self.reading {
                Reading::Pressure(pascals) => SensorSample::Baro(BaroSample {
                    pressure: Pressure::new::<pressure::pascal>(pascals),
                    sigma: Pressure::new::<pressure::pascal>(PRESSURE_SIGMA),
                }),
                Reading::Field([forward, right, down]) => SensorSample::Mag(MagSample {
                    field: Vec3::forward_right_down::<magnetic_flux_density::gauss>(forward, right, down),
                    sigma: MagneticFluxDensity::new::<magnetic_flux_density::microtesla>(FIELD_SIGMA),
                }),
                Reading::Airspeed(airspeed) => SensorSample::Airspeed(airspeed_sample(airspeed)),
            },
        }
    }
}

/// The dynamic pressure that an indicated `airspeed` in m/s stands for.
fn airspeed_sample(airspeed: f64) -> AirspeedSample {
    // At a low airspeed, a wrong one changes the pressure less than by its slope there.
    let slope = SEA_LEVEL_DENSITY * airspeed.max(AIRSPEED_SIGMA);
    AirspeedSample {
        dynamic_pressure: Pressure::new::<pressure::pascal>(0.5 * SEA_LEVEL_DENSITY * airspeed * airspeed),
        sigma: Pressure::new::<pressure::pascal>(slope * AIRSPEED_SIGMA),
    }
}
