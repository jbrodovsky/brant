//! Areas that a vehicle has to stay inside of, or outside of.
//!
//! A [`Geofence`] is a polygon, seen from above. It reaches from the ground to the sky, unless it is a
//! [volume](Geofence::keep_out_volume), which a vehicle may fly over or under. It says whether a place is allowed, and how far a
//! straight leg stays from its border. A route is planned with the same two answers that are checked in flight.

use core::fmt;

use strapdown::nalgebra::Vector2;
use strapdown::uom::si::f64::Length;
use strapdown::uom::si::length;

use crate::{MOST_FENCES, PathPoint};

/// How many corners a [`Geofence`] can have.
pub const MOST_CORNERS: usize = 16;

/// A place seen from above.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Place {
    /// How far north it is on the tangent plane, as in a [`PathPoint`].
    pub north: Length,
    /// How far east it is on the tangent plane.
    pub east: Length,
}

impl Place {
    /// North and east, in metres.
    fn meters(&self) -> Vector2<f64> {
        Vector2::new(self.north.get::<length::meter>(), self.east.get::<length::meter>())
    }

    fn is_finite(&self) -> bool {
        self.north.is_finite() && self.east.is_finite()
    }
}

impl From<PathPoint> for Place {
    /// The place below or above the point.
    fn from(point: PathPoint) -> Self {
        let PathPoint { north, east, .. } = point;
        Self { north, east }
    }
}

/// A polygon that a vehicle has to stay inside of, or outside of.
///
/// **The border itself is forbidden**, for both kinds.
///
/// **It has no margin.** A vehicle is outside of it only once its navigation says that it has crossed the border, and a
/// mission is refused only if a line crosses it. So draw the border as far inside of the real one as the vehicle may be
/// off its line, plus what it needs to turn back.
///
/// # Examples
///
/// A square of 100 m that nobody may fly over:
///
/// ```
/// use brant_flight::strapdown::uom::si::f64::Length;
/// use brant_flight::strapdown::uom::si::length;
/// use brant_flight::{Geofence, Place};
///
/// let meters = Length::new::<length::meter>;
/// let place = |north, east| Place { north: meters(north), east: meters(east) };
/// let corners = [place(0.0, 0.0), place(100.0, 0.0), place(100.0, 100.0), place(0.0, 100.0)];
/// let fence = Geofence::keep_out(&corners)?;
///
/// assert!(!fence.allows(place(50.0, 50.0)));
/// assert!(fence.allows(place(-30.0, 50.0)));
/// // A leg past its southern side, 30 m away from it.
/// assert_eq!(fence.distance_from_border(place(-30.0, -500.0), place(-30.0, 500.0)), meters(30.0));
/// # Ok::<(), brant_flight::GeofenceError>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Geofence {
    /// In metres. Those after the last corner mean nothing.
    corners: [Vector2<f64>; MOST_CORNERS],
    count: usize,
    /// Whether the vehicle has to stay inside.
    is_keep_in: bool,
    /// The heights that it forbids, in metres: from the ground to the sky, but for a volume.
    bottom: f64,
    top: f64,
}

impl Geofence {
    /// A fence round the area with these `corners`, which the vehicle must not leave.
    ///
    /// Each corner is joined to the next one, and the last to the first. They can go either way round.
    ///
    /// # Errors
    ///
    /// Returns a [`GeofenceError`] with the first thing that is wrong:
    ///
    /// - there are fewer than three corners, or more than [`MOST_CORNERS`];
    /// - a corner isn't at a finite place;
    /// - two corners are the same place;
    /// - two sides cross, or touch anywhere but at the corner that they share.
    pub fn keep_in(corners: &[Place]) -> Result<Self, GeofenceError> {
        Self::new(corners, true)
    }

    /// A fence round the area with these `corners`, which the vehicle must not enter.
    ///
    /// # Errors
    ///
    /// Those of [`keep_in`](Self::keep_in).
    pub fn keep_out(corners: &[Place]) -> Result<Self, GeofenceError> {
        Self::new(corners, false)
    }

    /// The volume over the area with these `corners` from the height `bottom` to the height `top`, which the vehicle must not enter:
    /// a building, a crane, or the air near an airport. Without a `bottom` it begins on the ground, and without a `top` it reaches
    /// to the sky.
    ///
    /// The heights are from the same zero as the corners, as [`Fences`](crate::Fences) say. The bottom and the top are
    /// forbidden, as the border is.
    ///
    /// A vehicle that stays on the ground is at the height of its start for this, so it can pass below a volume.
    ///
    /// # Errors
    ///
    /// Those of [`keep_in`](Self::keep_in), and a [`GeofenceError::NoHeight`] if the bottom isn't below the top, or if one of them
    /// isn't finite.
    pub fn keep_out_volume(
        corners: &[Place],
        bottom: Option<Length>,
        top: Option<Length>,
    ) -> Result<Self, GeofenceError> {
        let are_finite = [bottom, top].iter().flatten().all(|height| height.is_finite());
        let fence = Self::keep_out(corners)?;
        let [bottom, top] = [bottom, top].map(|height| height.map(|height| height.get::<length::meter>()));
        let (bottom, top) = (bottom.unwrap_or(fence.bottom), top.unwrap_or(fence.top));
        if !(are_finite && bottom < top) {
            return Err(GeofenceError::NoHeight);
        }
        Ok(Self { bottom, top, ..fence })
    }

    fn new(corners: &[Place], is_keep_in: bool) -> Result<Self, GeofenceError> {
        if corners.len() < 3 {
            return Err(GeofenceError::TooFewCorners);
        }
        if corners.len() > MOST_CORNERS {
            return Err(GeofenceError::TooManyCorners);
        }
        if let Some((corner, _)) = (1..).zip(corners).find(|(_, corner)| !corner.is_finite()) {
            return Err(GeofenceError::NotFinite { corner });
        }
        let mut kept = [Vector2::zeros(); MOST_CORNERS];
        kept.iter_mut()
            .zip(corners)
            .for_each(|(kept, corner)| *kept = corner.meters());
        let fence = Self {
            corners: kept,
            count: corners.len(),
            is_keep_in,
            bottom: f64::NEG_INFINITY,
            top: f64::INFINITY,
        };
        fence.check_corners()?;
        fence.check_sides()?;
        Ok(fence)
    }

    /// The same fence with each corner where `moved` puts it. That has to keep its shape.
    pub(crate) fn with_corners(mut self, moved: impl Fn(Place) -> Place) -> Self {
        for corner in self.corners.iter_mut().take(self.count) {
            let place = Place {
                north: Length::new::<length::meter>(corner.x),
                east: Length::new::<length::meter>(corner.y),
            };
            *corner = moved(place).meters();
        }
        self
    }

    /// The same with its heights measured from a zero that is lower by `shift`. If that isn't a number, it forbids every height.
    pub(crate) fn raised_by(self, shift: Length) -> Self {
        let shift = shift.get::<length::meter>();
        Self {
            bottom: self.bottom + shift,
            top: self.top + shift,
            ..self
        }
    }

    /// Whether the vehicle has to stay inside. Otherwise, it has to stay outside.
    pub const fn is_keep_in(&self) -> bool {
        self.is_keep_in
    }

    /// Its corners, in the order in which they were given.
    pub fn places(&self) -> impl Iterator<Item = Place> + Clone {
        self.corners().map(|corner| Place {
            north: Length::new::<length::meter>(corner.x),
            east: Length::new::<length::meter>(corner.y),
        })
    }

    /// Where it begins, or `None` if that is the ground.
    pub fn bottom(&self) -> Option<Length> {
        Some(Length::new::<length::meter>(self.bottom)).filter(|height| height.is_finite())
    }

    /// Where it ends, or `None` if that is the sky.
    pub fn top(&self) -> Option<Length> {
        Some(Length::new::<length::meter>(self.top)).filter(|height| height.is_finite())
    }

    /// Whether a vehicle may be at `place` in every height. It may not be at one that isn't finite.
    pub fn allows(&self, place: Place) -> bool {
        let is_on_the_border = self.distance_from_border(place, place) <= Length::default();
        !is_on_the_border && self.surrounds(&place.meters()) == self.is_keep_in
    }

    /// Whether a vehicle may be at `point`, whose height has the same zero as the fence.
    pub fn allows_at(&self, point: &PathPoint) -> bool {
        let height = point.height.get::<length::meter>();
        // A height that isn't a number is in no volume, and forbidden.
        let is_beside = height < self.bottom || height > self.top;
        is_beside || self.allows(Place::from(*point))
    }

    /// Whether a vehicle that flies straight from one point to another gets to where it may not be. A line that touches the fence does.
    pub fn is_crossed_by(&self, from: &PathPoint, to: &PathPoint) -> bool {
        self.is_crossed_from(self.bottom, from, to)
    }

    /// Whether it would get there if it could also climb anywhere on the line, up to `ceiling` or to the higher end of the line: that
    /// is how high it returns, and how high it climbs after a descent.
    pub(crate) fn is_crossed_in_climbs(&self, from: &PathPoint, to: &PathPoint, ceiling: Length) -> bool {
        let stays_below = [from.height, to.height, ceiling]
            .iter()
            .all(|height| height.get::<length::meter>() < self.bottom);
        // Otherwise every place below the volume is as bad as one in it.
        !stays_below && self.is_crossed_from(f64::NEG_INFINITY, from, to)
    }

    fn is_crossed_from(&self, bottom: f64, from: &PathPoint, to: &PathPoint) -> bool {
        let heights = [from, to].map(|point| point.height.get::<length::meter>());
        let Some([begin, end]) = part_between(heights, [bottom, self.top]) else {
            return false;
        };
        let [first, last] = [from, to].map(|point| Place::from(*point).meters());
        let [from, to] = [begin, end].map(|part| {
            let place = first + (last - first) * part;
            Place {
                north: Length::new::<length::meter>(place.x),
                east: Length::new::<length::meter>(place.y),
            }
        });
        self.distance_from_border(from, to) <= Length::default() || !self.allows(from)
    }

    /// How far a vehicle that flies straight from one place to another stays from the border. For a vehicle that stays
    /// where it is, give the same place twice.
    ///
    /// This is zero if the leg crosses the border or touches it, and also if a place isn't finite. So if it is more than
    /// zero and the fence [allows](Self::allows) one end of the leg, it allows all of it.
    pub fn distance_from_border(&self, from: Place, to: Place) -> Length {
        if !(from.is_finite() && to.is_finite()) {
            return Length::default();
        }
        let leg = [from.meters(), to.meters()];
        let distances = self.sides().map(|side| distance_between(&leg, &side));
        Length::new::<length::meter>(distances.fold(f64::INFINITY, f64::min))
    }

    /// Whether `place` is inside the polygon. The way from it straight to the east then crosses an odd number of sides.
    fn surrounds(&self, place: &Vector2<f64>) -> bool {
        let is_crossed = |[begin, end]: &[Vector2<f64>; 2]| {
            // A side that ends just as far north as the place counts as if that end were further south. So of two sides
            // that share a corner, the way crosses both, one or none, as it would a little further north.
            let is_beside = (begin.x > place.x) != (end.x > place.x);
            let part = (place.x - begin.x) / (end.x - begin.x);
            is_beside && begin.y + part * (end.y - begin.y) > place.y
        };
        self.sides().filter(is_crossed).count() % 2 == 1
    }

    fn corners(&self) -> impl Iterator<Item = Vector2<f64>> + Clone {
        self.corners.into_iter().take(self.count)
    }

    /// Each side from its corner to the next one. The last side goes back to the first corner.
    fn sides(&self) -> impl Iterator<Item = [Vector2<f64>; 2]> + Clone {
        let next_corners = self.corners().cycle().skip(1);
        self.corners().zip(next_corners).map(<[_; 2]>::from)
    }

    fn check_corners(&self) -> Result<(), GeofenceError> {
        for (first, corner) in (1..).zip(self.corners()) {
            let mut later = (1..).zip(self.corners()).skip(first);
            if let Some((second, _)) = later.find(|(_, other)| *other == corner) {
                return Err(GeofenceError::SameCorner { first, second });
            }
        }
        Ok(())
    }

    /// Checks that no two sides have more in common than the corner that they share.
    fn check_sides(&self) -> Result<(), GeofenceError> {
        for (first, side) in (1..).zip(self.sides()) {
            for (second, other) in (1..).zip(self.sides()).skip(first) {
                let distance = if side[1] == other[0] {
                    // The side after this one. It touches if it goes back over it, or this one over that.
                    distance_from(&other[1], &side).min(distance_from(&side[0], &other))
                } else if side[0] == other[1] {
                    distance_from(&other[0], &side).min(distance_from(&side[1], &other))
                } else {
                    distance_between(&side, &other)
                };
                // With corners that are too far apart to compute with, this is not a number.
                let are_apart = distance > 0.0;
                if !are_apart {
                    return Err(GeofenceError::SidesMeet { first, second });
                }
            }
        }
        Ok(())
    }
}

/// Which part of a line whose ends are in these heights is between two others: where it begins and ends, from 0 to 1. `None` if no
/// part is. All of it if that can't be computed.
fn part_between([from, to]: [f64; 2], [bottom, top]: [f64; 2]) -> Option<[f64; 2]> {
    let climb = to - from;
    let is_known = climb.is_finite() && !bottom.is_nan() && !top.is_nan();
    if !is_known {
        return Some([0.0, 1.0]);
    }
    if from.max(to) < bottom || from.min(to) > top {
        return None;
    }
    if climb == 0.0 {
        return Some([0.0, 1.0]);
    }
    let [one, other] = [bottom, top].map(|height| (height - from) / climb);
    Some([one.min(other).max(0.0), one.max(other).min(1.0)])
}

/// How close two straight lines come to each other, each given by its ends. Zero if they cross or touch.
fn distance_between(one: &[Vector2<f64>; 2], other: &[Vector2<f64>; 2]) -> f64 {
    if separates(one, other) && separates(other, one) {
        return 0.0;
    }
    // Unless they cross, they are closest at an end of one of them.
    let from_other = one.iter().map(|end| distance_from(end, other));
    let from_one = other.iter().map(|end| distance_from(end, one));
    from_other.chain(from_one).fold(f64::INFINITY, f64::min)
}

/// Whether the ends of the `other` line are on different sides of this one, however far it would have to go on.
fn separates([begin, end]: &[Vector2<f64>; 2], other: &[Vector2<f64>; 2]) -> bool {
    // More than zero to the right of the line, seen from above and looking along it.
    let [first, second] = other.map(|place| (end - begin).perp(&(place - begin)));
    (first > 0.0 && second < 0.0) || (first < 0.0 && second > 0.0)
}

/// How far `place` is from the closest point of a straight line, given by its ends.
fn distance_from(place: &Vector2<f64>, [begin, end]: &[Vector2<f64>; 2]) -> f64 {
    let way = end - begin;
    let part = if way == Vector2::zeros() {
        0.0
    } else {
        ((place - begin).dot(&way) / way.norm_squared()).clamp(0.0, 1.0)
    };
    (begin + way * part - place).norm()
}

/// Why a polygon can't be a [`Geofence`]. Corners are counted from 1.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GeofenceError {
    /// Fewer than three corners surround nothing.
    TooFewCorners,
    /// There are more than [`MOST_CORNERS`].
    TooManyCorners,
    /// There are more fences than [`MOST_FENCES`].
    TooManyFences,
    /// A corner has a NaN or an infinity.
    NotFinite {
        /// Which one.
        corner: usize,
    },
    /// The bottom of a volume isn't below its top, or one of them is a NaN or an infinity.
    NoHeight,
    /// Two corners are the same place.
    SameCorner {
        /// One of them.
        first: usize,
        /// The other one.
        second: usize,
    },
    /// Two sides cross, or touch anywhere but at the corner that they share.
    SidesMeet {
        /// The corner at which one of them begins.
        first: usize,
        /// The corner at which the other one begins.
        second: usize,
    },
}

impl fmt::Display for GeofenceError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::TooFewCorners => write!(f, "it has fewer than 3 corners"),
            Self::TooManyCorners => write!(f, "it has more than {MOST_CORNERS} corners"),
            Self::TooManyFences => write!(f, "there are more than {MOST_FENCES} fences"),
            Self::NotFinite { corner } => write!(f, "corner {corner} isn't at a finite place"),
            Self::NoHeight => write!(f, "its bottom and its top aren't finite heights with room between them"),
            Self::SameCorner { first, second } => write!(f, "corners {first} and {second} are the same place"),
            Self::SidesMeet { first, second } => {
                write!(f, "the sides after corners {first} and {second} cross or touch")
            }
        }
    }
}

impl core::error::Error for GeofenceError {}

#[cfg(test)]
mod tests {
    use super::part_between;

    #[test]
    fn the_part_of_a_line_between_two_heights() {
        assert_eq!(part_between([0.0, 10.0], [2.0, 4.0]), Some([0.2, 0.4]));
        assert_eq!(part_between([10.0, 0.0], [f64::NEG_INFINITY, 4.0]), Some([0.6, 1.0]));
        assert_eq!(part_between([5.0, 5.0], [2.0, 6.0]), Some([0.0, 1.0]));
        assert_eq!(part_between([0.0, 1.0], [2.0, 6.0]), None);
    }

    #[test]
    fn heights_that_nobody_can_compute_with_count_as_all_of_the_line() {
        let (none, most) = (f64::NAN, f64::MAX);
        for (heights, limits) in [
            ([none, 1.0], [2.0, 6.0]),
            ([1.0, none], [2.0, 6.0]),
            ([1.0, 1.5], [none, 6.0]),
            ([1.0, 1.5], [2.0, none]),
            ([5.0, f64::INFINITY], [20.0, f64::INFINITY]),
            ([f64::NEG_INFINITY, 5.0], [6.0, 7.0]),
            ([-most, most], [0.0, 1.0]),
        ] {
            assert_eq!(
                part_between(heights, limits),
                Some([0.0, 1.0]),
                "{heights:?} {limits:?}"
            );
        }
    }
}
