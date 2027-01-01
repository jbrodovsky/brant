//! Tags of known places.

use strapdown::nalgebra::{Matrix3, Rotation3, UnitQuaternion, Vector3};
use strapdown::uom::si::angle::radian;
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length::meter;
use strapdown::{Ltp, Position, Vec3};

use crate::tags::TagError;
use crate::tags::pose::Square;

/// A tag that hangs somewhere, and doesn't move.
#[derive(Clone, Copy, Debug)]
pub struct Tag {
    number: u16,
    pub(crate) square: Square,
}

impl Tag {
    /// An upright tag on a wall. The wall faces `faces`, from north towards east: a tag that you see when you look north faces
    /// south.
    ///
    /// `size` is the length of one edge of its black border, and `middle` its place: north, east and down.
    ///
    /// # Errors
    ///
    /// Returns [`TagError::Setting`] if the size isn't more than zero, or if a number isn't finite.
    pub fn on_wall(number: u16, size: Length, middle: Vec3<Ltp, Position>, faces: Angle) -> Result<Self, TagError> {
        let (sin, cos) = faces.get::<radian>().sin_cos();
        Self::new(number, size, middle, Vector3::z(), Vector3::new(-cos, -sin, 0.0))
    }

    /// A tag that lies on the floor. Its upper edge points to `top`, from north towards east.
    ///
    /// # Errors
    ///
    /// Returns the same as [`on_wall`](Self::on_wall).
    pub fn on_floor(number: u16, size: Length, middle: Vec3<Ltp, Position>, top: Angle) -> Result<Self, TagError> {
        let (sin, cos) = top.get::<radian>().sin_cos();
        Self::new(number, size, middle, Vector3::new(-cos, -sin, 0.0), Vector3::z())
    }

    /// A tag under the ceiling. Its upper edge points to `top`, from north towards east.
    ///
    /// # Errors
    ///
    /// Returns the same as [`on_wall`](Self::on_wall).
    pub fn on_ceiling(number: u16, size: Length, middle: Vec3<Ltp, Position>, top: Angle) -> Result<Self, TagError> {
        let (sin, cos) = top.get::<radian>().sin_cos();
        Self::new(number, size, middle, Vector3::new(-cos, -sin, 0.0), -Vector3::z())
    }

    /// The number that its pattern stands for.
    pub const fn number(&self) -> u16 {
        self.number
    }

    /// `down` points to its lower edge, and `into` from the viewer through the tag.
    fn new(
        number: u16,
        size: Length,
        middle: Vec3<Ltp, Position>,
        down: Vector3<f64>,
        into: Vector3<f64>,
    ) -> Result<Self, TagError> {
        let axes = Matrix3::from_columns(&[down.cross(&into), down, into]);
        let size = size.get::<meter>();
        let middle = middle.get::<meter>();
        let is_finite = size.is_finite() && middle.iter().chain(axes.iter()).all(|number| number.is_finite());
        if !is_finite || size <= 0.0 {
            return Err(TagError::Setting("a tag needs a place and a size of more than zero"));
        }
        let turn = UnitQuaternion::from_rotation_matrix(&Rotation3::from_matrix_unchecked(axes));
        Ok(Self {
            number,
            square: Square { middle, turn, size },
        })
    }
}
