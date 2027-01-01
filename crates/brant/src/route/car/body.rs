//! Whether a car fits, and what a way costs it.

use std::f64::consts::SQRT_2;

use strapdown::nalgebra::{Rotation2, Vector2, try_convert};

use super::path::Curve;
use crate::route::ground::Ground;
use crate::route::shape::Outline;
use crate::route::ways::Ways;

/// A circle at a place, forward and to the right of the rear axle in metres.
#[derive(Clone, Copy, Debug)]
struct Circle {
    middle: Vector2<f64>,
    radius: f64,
}

/// Circles that cover the car.
#[derive(Clone, Debug)]
pub(super) struct Body {
    /// A few that reach over its ends. If they have plenty of room, so has the car.
    rough: Vec<Circle>,
    /// Many small ones along its edge, and larger ones inside of it.
    fine: Vec<Circle>,
}

impl Body {
    /// The small circles reach less than `over` metres over the edge.
    pub(super) fn new(outline: &Outline, over: f64) -> Self {
        let (front, rear, side) = match outline {
            Outline::Round(radius) => {
                let circle = Circle {
                    middle: Vector2::zeros(),
                    radius: *radius,
                };
                return Self {
                    rough: vec![circle],
                    fine: vec![circle],
                };
            }
            Outline::Box { front, rear, side } => (*front, *rear, *side),
        };
        let (long, wide) = ((-rear, front), (-side, side));
        // A circle around a square reaches over its sides by this part of half a side.
        let half = (over / (SQRT_2 - 1.0)).min(side);
        let edges = [
            covered(long, (-side, 2.0 * half - side), half),
            covered(long, (side - 2.0 * half, side), half),
            covered((-rear, 2.0 * half - rear), wide, half),
            covered((front - 2.0 * half, front), wide, half),
        ];
        let inside = middles((side - rear, front - side), side / 2.0).map(|(along, _)| Circle {
            middle: Vector2::new(along, 0.0),
            radius: side,
        });
        let is_long = front + rear > 2.0 * side;
        Self {
            rough: covered(long, wide, side).collect(),
            fine: edges.into_iter().flatten().chain(inside.filter(|_| is_long)).collect(),
        }
    }
}

/// The middles of parts between two ends that are at most twice `half` long, and half their length.
fn middles((low, high): (f64, f64), half: f64) -> impl Iterator<Item = (f64, f64)> + Clone {
    let count: u32 = try_convert(libm::ceil((high - low) / (2.0 * half) - 1e-9).clamp(1.0, 1e4)).unwrap_or(1);
    let half = (high - low) / (2.0 * f64::from(count));
    (0..count).map(move |part| (2.0_f64.mul_add(f64::from(part), 1.0).mul_add(half, low), half))
}

/// Circles that cover a box, each around a rectangle in it with sides of at most twice `half`.
fn covered(long: (f64, f64), wide: (f64, f64), half: f64) -> impl Iterator<Item = Circle> {
    let across = middles(wide, half);
    middles(long, half).flat_map(move |(ahead, length)| {
        across.clone().map(move |(aside, width)| Circle {
            middle: Vector2::new(ahead, aside),
            radius: libm::hypot(length, width),
        })
    })
}

/// Where the car can drive to one goal.
#[derive(Debug)]
pub(super) struct Field {
    /// How far each cell is from the next thing in the way.
    clearance: Vec<f64>,
    ways: Ways,
    body: Body,
    /// Nothing gets closer to the car than this, in metres, but where it starts.
    room: f64,
    /// More room than this makes no difference.
    plenty: f64,
    /// Where it starts, how close things are there, and how far from there that is allowed.
    start: Option<(Vector2<f64>, f64, f64)>,
}

/// What it takes to drive a curve.
#[derive(Clone, Copy, Debug)]
pub(super) struct Cost {
    /// Little room counts as more time.
    pub(super) seconds: f64,
    /// The least room, in metres.
    pub(super) room: f64,
}

impl Field {
    pub(super) fn new(ground: &Ground, ways: Ways, body: Body, room: f64, plenty: f64) -> Self {
        Self {
            clearance: ground.clearance(),
            ways,
            body,
            room,
            plenty,
            start: None,
        }
    }

    /// Shows the way to another place from now on.
    pub(super) fn lead_to(&mut self, ways: Ways) {
        self.ways = ways;
    }

    /// Lets the car get as close to things as it is at the start, until it is `reach` away.
    pub(super) const fn start_from(&mut self, place: Vector2<f64>, room: f64, reach: f64) {
        self.start = Some((place, room, reach));
    }

    /// How much room is around the car, in metres: never more than there is, by up to a cell less, and at most `plenty`.
    pub(super) fn room_at(&self, place: Vector2<f64>, heading: f64) -> f64 {
        let turned = Rotation2::new(heading);
        let least = |circles: &[Circle]| {
            let room = circles
                .iter()
                .map(|circle| self.free_around(place + turned * circle.middle) - circle.radius);
            room.fold(self.plenty, f64::min)
        };
        let rough = least(&self.body.rough);
        if rough < self.plenty {
            least(&self.body.fine)
        } else {
            rough
        }
    }

    /// How far it is at least from a place to the next thing in the way.
    fn free_around(&self, place: Vector2<f64>) -> f64 {
        let frame = self.ways.frame();
        frame.index(place).map_or(f64::NEG_INFINITY, |index| {
            let off = (place - frame.middle(index)).norm();
            self.clearance.get(index).copied().unwrap_or(f64::NEG_INFINITY) - off
        })
    }

    /// Whether so much room is enough at a place.
    fn is_enough(&self, room: f64, place: Vector2<f64>) -> bool {
        room >= self.room || self.is_near_start(place).is_some_and(|least| room >= least)
    }

    fn is_near_start(&self, place: Vector2<f64>) -> Option<f64> {
        let (start, room, reach) = self.start?;
        ((place - start).norm() < reach).then_some(room)
    }

    /// What it costs to drive a curve, or `None` if the car doesn't fit. `turned` is from the way it moves to its heading.
    pub(super) fn cost(&self, curve: &Curve, turned: f64) -> Option<Cost> {
        let mut cost = Cost {
            seconds: 0.0,
            room: f64::INFINITY,
        };
        for part in curve.parts(self.ways.frame().cell) {
            let (place, course) = part.at(part.length);
            let room = self.room_at(place, course + turned);
            if !self.is_enough(room, place) {
                return None;
            }
            cost.room = cost.room.min(room);
            cost.seconds += part.length * self.slowness_at(place)?;
        }
        Some(cost)
    }

    fn slowness_at(&self, place: Vector2<f64>) -> Option<f64> {
        let slowest = || self.is_near_start(place).map(|_| self.ways.slowest());
        self.ways.slowness_from(place).or_else(slowest)
    }

    /// How long it takes at least from a place to the goal, or `None` if no way leads there.
    pub(super) fn seconds_from(&self, place: Vector2<f64>) -> Option<f64> {
        let nothing = || (!self.ways.fits_at(place) && self.is_near_start(place).is_some()).then_some(0.0);
        self.ways.seconds_from(place).or_else(nothing)
    }
}
