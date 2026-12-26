//! A path as plain data, which the laws of `orientate` follow.

use std::f64::consts::{PI, TAU};

use orientate::GuidanceError;
use orientate::vehicle::path::{Path, PathPoint};
use strapdown::PlanarPose;
use strapdown::nalgebra::{Vector2, try_convert};
use strapdown::uom::si::angle::radian;
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length::meter;

/// A straight line or a part of a circle.
///
/// It is a [`Path`] for the laws of `orientate`, such as its `LineOfSight`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Curve {
    /// Where it starts, north and east in metres.
    pub start: Vector2<f64>,
    /// The way the car moves at the start, clockwise from north in radians. If it reverses, it points the other way.
    pub course: f64,
    /// One over the radius in metres, positive to the right. Zero for a line.
    pub curvature: f64,
    /// In metres. A curve whose length is negative or no number has only its start.
    pub length: f64,
}

impl Curve {
    /// Where the car is after so many metres, and which way it moves there. It never leaves the curve.
    pub fn at(&self, along: f64) -> (Vector2<f64>, f64) {
        let along = along.clamp(0.0, self.whole_length());
        let half = self.curvature * along / 2.0;
        let part = if half.abs() < 1e-9 { 1.0 } else { libm::sin(half) / half };
        let there = direction(self.course + half) * (along * part);
        (self.start + there, self.course + 2.0 * half)
    }

    /// Its length, or zero if that makes no sense.
    const fn whole_length(&self) -> f64 {
        self.length.max(0.0)
    }

    /// How many metres after the start the curve is nearest to a place. At its end, that is its length.
    pub fn along(&self, place: Vector2<f64>) -> f64 {
        let off = place - self.start;
        let length = self.whole_length();
        if self.curvature == 0.0 {
            return off.dot(&direction(self.course)).clamp(0.0, length);
        }
        let side = self.curvature.signum();
        // From the middle of the circle.
        let to_start = -self.to_middle();
        let to_place = off + to_start;
        let turned = side * libm::atan2(to_start.perp(&to_place), to_start.dot(&to_place));
        let turned = if turned < 0.0 { turned + TAU } else { turned };
        let whole = length * self.curvature.abs();
        if turned <= whole {
            turned / self.curvature.abs()
        } else if turned - whole < TAU - turned {
            length
        } else {
            0.0
        }
    }

    /// Whether a car at this place is at the end of the curve or beyond, so that it should follow the next one.
    pub fn is_done_at(&self, place: Vector2<f64>) -> bool {
        self.along(place) >= self.whole_length()
    }

    /// The same curve from its end to its start.
    pub(super) fn turned_around(self) -> Self {
        let (start, course) = self.at(self.length);
        Self {
            start,
            course: opposite(course),
            curvature: 0.0 - self.curvature,
            ..self
        }
    }

    /// From the start to the middle of the circle.
    fn to_middle(self) -> Vector2<f64> {
        let ahead = direction(self.course);
        Vector2::new(-ahead.y, ahead.x) / self.curvature
    }

    /// The same way in parts of at most this length.
    pub(super) fn parts(self, longest: f64) -> impl Iterator<Item = Self> {
        let count: u32 = try_convert(libm::ceil(self.length / longest).clamp(1.0, 1e6)).unwrap_or(1);
        let length = self.length / f64::from(count);
        (0..count).map(move |part| {
            let (start, course) = self.at(length * f64::from(part));
            Self {
                start,
                course,
                length,
                ..self
            }
        })
    }
}

fn direction(course: f64) -> Vector2<f64> {
    Vector2::new(libm::cos(course), libm::sin(course))
}

impl Path for Curve {
    type Scalar = f64;

    fn project(&self, position: &Vector2<f64>) -> Result<PathPoint<f64>, GuidanceError> {
        if !self.length.is_finite() {
            return Err(GuidanceError::NonFinite);
        }
        if self.length < 0.0 {
            return Err(GuidanceError::InvalidParameter);
        }
        let (point, course) = self.at(self.along(*position));
        PathPoint::new(point, direction(course), self.curvature)
    }
}

/// A part of a path that the car drives without changing between forward and reverse.
#[derive(Clone, Debug, PartialEq)]
pub struct Leg {
    /// Whether the car reverses.
    pub is_reverse: bool,
    /// One after the other. Each starts where the last one ends, and points the same way there.
    pub curves: Vec<Curve>,
}

impl Leg {
    /// The same leg from its end to its start, with the car pointing the same way.
    pub(super) fn turned_around(&self) -> Self {
        Self {
            is_reverse: !self.is_reverse,
            curves: self.curves.iter().rev().map(|curve| curve.turned_around()).collect(),
        }
    }

    /// How far the car drives.
    pub fn length(&self) -> Length {
        Length::new::<meter>(self.curves.iter().fold(0.0, |sum, curve| sum + curve.length))
    }
}

/// A path that a car can drive: some legs, forward and in reverse by turns. The car stands still between them.
#[derive(Clone, Debug, PartialEq)]
pub struct CarPath {
    /// One after the other.
    pub legs: Vec<Leg>,
}

impl CarPath {
    /// How far the car drives in all.
    pub fn length(&self) -> Length {
        self.legs.iter().fold(Length::default(), |sum, leg| sum + leg.length())
    }

    /// Where the car is all along the path, at most `spacing` apart, with the middle of its rear axle as its place.
    pub fn poses(&self, spacing: Length) -> impl Iterator<Item = PlanarPose> + '_ {
        // A spacing that is no use gives the ends of the curves.
        let spacing = Some(spacing.get::<meter>())
            .filter(|spacing| *spacing > 0.0)
            .unwrap_or(f64::INFINITY);
        self.legs.iter().flat_map(move |leg| {
            let last = leg.curves.last().map(|curve| curve.at(curve.length));
            let parts = leg.curves.iter().flat_map(move |curve| curve.parts(spacing));
            let places = parts.map(|part| (part.start, part.course)).chain(last);
            places.map(|(place, course)| pose(place, course, leg.is_reverse))
        })
    }
}

/// The other way, at most half a turn from north.
pub(super) fn opposite(course: f64) -> f64 {
    libm::remainder(course + PI, TAU)
}

/// Where a car is that moves this way.
pub(super) fn pose(place: Vector2<f64>, course: f64, is_reverse: bool) -> PlanarPose {
    let heading = if is_reverse { opposite(course) } else { course };
    PlanarPose {
        north: Length::new::<meter>(place.x),
        east: Length::new::<meter>(place.y),
        heading: Angle::new::<radian>(libm::remainder(heading, TAU)),
    }
}

#[cfg(test)]
mod tests {
    use super::Curve;
    use orientate::vehicle::path::Path;
    use strapdown::nalgebra::Vector2;

    #[test]
    fn the_nearest_place_is_found_by_looking_at_many() {
        for (curvature, length) in [(0.0, 3.0), (0.5, 3.0), (-0.5, 3.0), (1.0, 5.5), (-1.0, 5.5)] {
            let curve = Curve {
                start: Vector2::new(1.0, -2.0),
                course: 2.5,
                curvature,
                length,
            };
            for place in [[0.0, 0.0], [1.0, -2.0], [3.0, -1.0], [-2.0, -4.0], [1.2, -1.1]].map(Vector2::from) {
                let off = |along: f64| (curve.at(along).0 - place).norm();
                let best = (0..=5000)
                    .map(|step| off(length * f64::from(step) / 5000.0))
                    .fold(f64::INFINITY, f64::min);
                let found = off(curve.along(place));
                // Beyond an end of more than half a circle, the nearer end by angle is taken.
                let is_at_end = [0.0, length].iter().any(|end| (found - off(*end)).abs() < 1e-12);
                assert!(found < best + 1e-3 || is_at_end, "{curve:?} {place}: {found} {best}");
                let point = curve.project(&place).unwrap();
                assert!((point.point() - place).norm() - found < 1e-12);
            }
        }
    }

    #[test]
    fn a_curve_with_a_length_that_makes_no_sense_is_refused() {
        let place = Vector2::new(3.0, 1.0);
        for length in [-1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            for curvature in [0.0, 0.5] {
                let curve = Curve {
                    start: Vector2::zeros(),
                    course: 0.0,
                    curvature,
                    length,
                };
                assert!(curve.project(&place).is_err(), "{curve:?}");
                if length != f64::INFINITY {
                    assert_eq!(curve.along(place), 0.0);
                    assert_eq!(curve.at(1.0).0, curve.start);
                    assert!(curve.is_done_at(place));
                }
            }
        }
    }

    #[test]
    fn parts_make_the_same_curve() {
        let curve = Curve {
            start: Vector2::new(1.0, -2.0),
            course: 2.5,
            curvature: 0.7,
            length: 3.0,
        };
        let parts: Vec<_> = curve.parts(0.4).collect();
        assert_eq!(parts.len(), 8);
        for (part, next) in parts.iter().zip(parts.iter().skip(1)) {
            let (place, course) = part.at(part.length);
            assert!((place - next.start).norm() < 1e-12 && (course - next.course).abs() < 1e-12);
        }
        let last = parts.last().unwrap();
        assert!((last.at(9.0).0 - curve.at(9.0).0).norm() < 1e-12);
    }
}
