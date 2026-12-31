//! What a flight was like, whoever flew it. Both autopilots are judged by this alone.

use std::fmt;

use strapdown::nalgebra::Vector3;
use strapdown::uom::si::f64::Length;
use strapdown::uom::si::{length, velocity};
use strapdown::{Ecef, Geodetic, LinearVelocity, Micros, NavError, Position, TangentPlane, Vec3};
use strapdown_physics::BodyState;

/// The vehicle flies as soon as it is this far above the ground, in metres.
const LIFT_OFF: f64 = 0.3;

/// An autopilot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Contender {
    /// Brant, as `brant fly` flies it.
    Brant,
    /// PX4, as a program of its own.
    Px4,
}

impl fmt::Display for Contender {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Brant => "Brant",
            Self::Px4 => "PX4",
        })
    }
}

/// Measures places from the true start of a flight.
#[derive(Clone, Copy, Debug)]
pub struct Frame {
    plane: TangentPlane,
    height: Length,
}

impl Frame {
    /// The one that begins at `start`, on the ground.
    pub fn new(start: Geodetic) -> Self {
        Self {
            plane: TangentPlane::new(start),
            height: start.height(),
        }
    }

    /// How far north, east and up from the start `position` is, in metres. Up is along the ellipsoid's height, so level
    /// flight stays at one number.
    ///
    /// # Errors
    ///
    /// Returns a [`NavError`] if `position` has no height.
    pub fn place(&self, position: &Vec3<Ecef, Position>) -> Result<Vector3<f64>, NavError> {
        let place = self.plane.to_local(position).get::<length::meter>();
        let height = Geodetic::from_ecef(position)?.height() - self.height;
        Ok(Vector3::new(place.x, place.y, height.get::<length::meter>()))
    }

    /// The place so far north, east and up from the start.
    ///
    /// # Errors
    ///
    /// Returns a [`NavError`] if there is no such place.
    pub fn geodetic(&self, place: &Vector3<f64>) -> Result<Geodetic, NavError> {
        let on_the_plane = self.plane.to_ecef(&Vec3::from_si(Vector3::new(place.x, place.y, 0.0)));
        let below = Geodetic::from_ecef(&on_the_plane)?;
        let below = strapdown::LatitudeLongitude {
            latitude: below.latitude(),
            longitude: below.longitude(),
        };
        Geodetic::new(below, self.height + Length::new::<length::meter>(place.z))
    }

    /// The difference between two positions to the north, to the east and down, in metres.
    pub fn difference(&self, of: &Vec3<Ecef, Position>, from: &Vec3<Ecef, Position>) -> Vector3<f64> {
        (self.plane.axes().inverse() * (*of - *from)).get::<length::meter>()
    }

    /// A velocity to the north, to the east and down, in m/s.
    pub fn velocity(&self, velocity: &Vec3<Ecef, LinearVelocity>) -> Vector3<f64> {
        (self.plane.axes().inverse() * *velocity).get::<velocity::meter_per_second>()
    }

    /// The angle in radians from straight up to the up axis of the body.
    pub fn tilt(&self, state: &BodyState) -> f64 {
        let attitude = self.plane.axes().inverse() * state.attitude;
        (attitude.raw() * Vector3::z()).z.clamp(-1.0, 1.0).acos()
    }

    /// What `state` is as a [`TruePoint`].
    ///
    /// # Errors
    ///
    /// The same as [`place`](Self::place).
    pub fn true_point(&self, time: Micros, state: &BodyState) -> Result<TruePoint, NavError> {
        Ok(TruePoint {
            time,
            place: self.place(&state.position)?,
            velocity: self.velocity(&state.velocity),
        })
    }
}

/// Where the vehicle truly was at one time.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TruePoint {
    /// The time in the simulation.
    pub time: Micros,
    /// How far north, east and up from the start, in metres.
    pub place: Vector3<f64>,
    /// How fast it moved to the north, to the east and down, in m/s.
    pub velocity: Vector3<f64>,
}

impl TruePoint {
    /// Whether the vehicle is off the ground.
    pub fn has_lifted_off(&self) -> bool {
        self.place.z > LIFT_OFF
    }
}

/// How far an autopilot's own estimate was from the truth at one time, and how far it said that it might be. Everything
/// is to the north, to the east and down.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EstimateError {
    /// The time in the simulation.
    pub time: Micros,
    /// The error of the position, in metres.
    pub position: Vector3<f64>,
    /// The standard deviation that the autopilot stated for it.
    pub position_deviation: Vector3<f64>,
    /// The error of the velocity, in m/s.
    pub velocity: Vector3<f64>,
    /// The standard deviation that the autopilot stated for it.
    pub velocity_deviation: Vector3<f64>,
}

/// The first contact with the ground after the flight.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Contact {
    /// When it was.
    pub time: Micros,
    /// How fast the vehicle came down, in m/s.
    pub sink_rate: f64,
}

/// A flight from the ground to the ground, or as far as it came.
#[derive(Clone, Debug, PartialEq)]
pub struct Flight {
    /// Who flew.
    pub contender: Contender,
    /// The seed of the wind and of the sensor errors.
    pub seed: u64,
    /// The way that it truly took, in the order of time.
    pub truth: Vec<TruePoint>,
    /// What the autopilot believed, in the order of time.
    pub estimates: Vec<EstimateError>,
    /// How it came down.
    pub contact: Option<Contact>,
    /// What went wrong, in words: a crash, a failsafe, or an end before the landing.
    pub problems: Vec<String>,
    /// What the autopilot warned of, although it may have flown on as if nothing were wrong.
    pub warnings: Vec<String>,
}

#[cfg(test)]
mod tests {
    use strapdown::nalgebra::UnitQuaternion;
    use strapdown::uom::si::angle::degree;
    use strapdown::uom::si::f64::Angle;
    use strapdown::{LatitudeLongitude, Rot};

    use super::*;

    #[test]
    fn a_tilt_is_the_same_for_every_heading() {
        let below = LatitudeLongitude {
            latitude: Angle::new::<degree>(47.0),
            longitude: Angle::new::<degree>(8.0),
        };
        let start = Geodetic::new(below, Length::new::<length::meter>(400.0)).unwrap();
        let frame = Frame::new(start);
        for (roll, pitch, heading, tilt) in [
            (0.0, 0.0, 1.0, 0.0),
            (0.5, 0.0, 2.0, 0.5),
            (0.0, -1.4, -3.0, 1.4),
            (3.0, 0.0, 0.3, 3.0),
        ] {
            let attitude = Rot::from_raw(UnitQuaternion::from_euler_angles(roll, pitch, heading));
            let state = BodyState {
                position: start.to_ecef(),
                velocity: Vec3::zeros(),
                attitude: frame.plane.axes() * attitude,
                rate: Vec3::zeros(),
            };
            assert!((frame.tilt(&state) - tilt).abs() < 1e-6, "{}", frame.tilt(&state));
        }
    }
}
