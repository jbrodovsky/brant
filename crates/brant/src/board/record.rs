//! What a vehicle was given in a mission, as bytes: its settings, then for each step what the sensors measured, and what came
//! over the line from the computer beside it.

use serde::{Deserialize, Serialize};
use strapdown::nalgebra::{Matrix2, Matrix3, Vector3};
use strapdown::uom::si::f64::{Length, MagneticFluxDensity, Pressure, Velocity};
use strapdown::uom::si::{length, magnetic_flux_density, pressure, velocity};
use strapdown::{
    AirspeedSample, BaroSample, Covariance, FixVelocity, GnssFix, ImuIncrement, MagSample, Micros, RangeSample,
    SensorEvent, SensorSample, Vec3,
};

use crate::board::settings::{FenceSettings, Settings};

/// How many bytes from the line one [`Item::Line`] holds.
pub const MOST_BYTES: usize = 32;
/// No item takes more bytes than this, its length included.
pub const LONGEST_ITEM: usize = 1024;
/// What an item begins with: how many bytes follow.
pub(crate) const LENGTH_BYTES: usize = 2;

/// One thing in the record of a mission, in their order.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[non_exhaustive]
pub enum Item {
    /// What the autopilot is told before the mission. It comes first, and once.
    Settings(Settings),
    /// A fence, before the first step.
    Fence(FenceSettings),
    /// What a sensor measured, for the next step.
    Event(Measured),
    /// The autopilot takes a step at this time, in microseconds.
    Step(u64),
    /// Bytes that came over the line after the last step: how many, and these.
    Line(u8, [u8; MOST_BYTES]),
}

impl Item {
    /// Each part of `bytes` that came over the line.
    pub fn lines(bytes: &[u8]) -> impl Iterator<Item = Self> {
        bytes.chunks(MOST_BYTES).map(|chunk| {
            let mut padded = [0; MOST_BYTES];
            for (to, from) in padded.iter_mut().zip(chunk) {
                *to = *from;
            }
            Self::Line(u8::try_from(chunk.len()).unwrap_or(u8::MAX), padded)
        })
    }
}

/// Writes `item` into `buffer` with its length in front, and returns these bytes.
///
/// # Errors
///
/// Returns an error if the `buffer` is too small. One of [`LONGEST_ITEM`] bytes never is.
pub fn write_item<'a>(item: &Item, buffer: &'a mut [u8; LONGEST_ITEM]) -> Result<&'a [u8], postcard::Error> {
    const TOO_LONG: postcard::Error = postcard::Error::SerializeBufferFull;
    let (front, rest) = buffer.split_at_mut(LENGTH_BYTES);
    let length = postcard::to_slice(item, rest)?.len();
    front.copy_from_slice(&u16::try_from(length).map_err(|_| TOO_LONG)?.to_le_bytes());
    buffer.get(..length.saturating_add(LENGTH_BYTES)).ok_or(TOO_LONG)
}

/// A measurement that the program for the microcontroller doesn't know.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Unsupported;

/// What a sensor measured, as plain numbers in SI units.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Measured {
    measured_at: u64,
    available_at: u64,
    sample: Sample,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
enum Sample {
    Imu {
        angle: [f64; 3],
        velocity: [f64; 3],
        interval: u64,
    },
    Gap(u64),
    Gnss {
        position: [f64; 3],
        covariance: [[f64; 3]; 3],
        has_height: bool,
        velocity: FixedVelocity,
    },
    Baro(f64, f64),
    Mag([f64; 3], f64),
    Airspeed(f64, f64),
    Range(f64, f64),
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
enum FixedVelocity {
    None,
    Ground {
        north_east: [f64; 2],
        covariance: [[f64; 2]; 2],
    },
    Full {
        velocity: [f64; 3],
        covariance: [[f64; 3]; 3],
    },
}

impl TryFrom<&SensorEvent> for Measured {
    type Error = Unsupported;

    fn try_from(event: &SensorEvent) -> Result<Self, Unsupported> {
        let sample = match &event.sample {
            SensorSample::Imu(imu) => Sample::Imu {
                angle: (*imu.angle.si()).into(),
                velocity: (*imu.velocity.si()).into(),
                interval: imu.interval.0,
            },
            SensorSample::ImuGap { until } => Sample::Gap(until.0),
            SensorSample::Gnss(fix) => Sample::Gnss {
                position: (*fix.position.si()).into(),
                covariance: (*fix.position_covariance.si()).into(),
                has_height: fix.has_height,
                velocity: FixedVelocity::of(&fix.velocity),
            },
            SensorSample::Baro(baro) => Sample::Baro(baro.pressure.value, baro.sigma.value),
            SensorSample::Mag(mag) => Sample::Mag((*mag.field.si()).into(), mag.sigma.value),
            SensorSample::Airspeed(air) => Sample::Airspeed(air.dynamic_pressure.value, air.sigma.value),
            SensorSample::Range(range) => Sample::Range(range.distance.value, range.sigma.value),
            _ => return Err(Unsupported),
        };
        Ok(Self {
            measured_at: event.measured_at.0,
            available_at: event.available_at.0,
            sample,
        })
    }
}

impl FixedVelocity {
    fn of(velocity: &FixVelocity) -> Self {
        match velocity {
            FixVelocity::None => Self::None,
            FixVelocity::Ground {
                north,
                east,
                covariance,
            } => Self::Ground {
                north_east: [north.value, east.value],
                covariance: (*covariance.si()).into(),
            },
            FixVelocity::Full { velocity, covariance } => Self::Full {
                velocity: (*velocity.si()).into(),
                covariance: (*covariance.si()).into(),
            },
        }
    }
}

impl From<FixedVelocity> for FixVelocity {
    fn from(velocity: FixedVelocity) -> Self {
        match velocity {
            FixedVelocity::None => Self::None,
            FixedVelocity::Ground {
                north_east: [north, east],
                covariance,
            } => Self::Ground {
                north: Velocity::new::<velocity::meter_per_second>(north),
                east: Velocity::new::<velocity::meter_per_second>(east),
                covariance: Covariance::from_si(Matrix2::from(covariance)),
            },
            FixedVelocity::Full { velocity, covariance } => Self::Full {
                velocity: Vec3::from_si(Vector3::from(velocity)),
                covariance: Covariance::from_si(Matrix3::from(covariance)),
            },
        }
    }
}

impl From<Measured> for SensorEvent {
    fn from(measured: Measured) -> Self {
        let pascals = Pressure::new::<pressure::pascal>;
        let sample = match measured.sample {
            Sample::Imu {
                angle,
                velocity,
                interval,
            } => SensorSample::Imu(ImuIncrement {
                angle: Vec3::from_si(Vector3::from(angle)),
                velocity: Vec3::from_si(Vector3::from(velocity)),
                interval: Micros(interval),
            }),
            Sample::Gap(until) => SensorSample::ImuGap { until: Micros(until) },
            Sample::Gnss {
                position,
                covariance,
                has_height,
                velocity,
            } => SensorSample::Gnss(GnssFix {
                position: Vec3::from_si(Vector3::from(position)),
                position_covariance: Covariance::from_si(Matrix3::from(covariance)),
                has_height,
                velocity: velocity.into(),
            }),
            Sample::Baro(pressure, sigma) => SensorSample::Baro(BaroSample {
                pressure: pascals(pressure),
                sigma: pascals(sigma),
            }),
            Sample::Mag(field, sigma) => SensorSample::Mag(MagSample {
                field: Vec3::from_si(Vector3::from(field)),
                sigma: MagneticFluxDensity::new::<magnetic_flux_density::tesla>(sigma),
            }),
            Sample::Airspeed(dynamic_pressure, sigma) => SensorSample::Airspeed(AirspeedSample {
                dynamic_pressure: pascals(dynamic_pressure),
                sigma: pascals(sigma),
            }),
            Sample::Range(distance, sigma) => SensorSample::Range(RangeSample {
                distance: Length::new::<length::meter>(distance),
                sigma: Length::new::<length::meter>(sigma),
            }),
        };
        Self {
            measured_at: Micros(measured.measured_at),
            available_at: Micros(measured.available_at),
            sample,
        }
    }
}
