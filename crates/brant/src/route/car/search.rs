//! Looks for the fastest path of a car.

use std::cmp::Reverse;
use std::collections::{BinaryHeap, HashMap, HashSet};
use std::f64::consts::{PI, SQRT_2, TAU};

use orientate::vehicle::Turn;
use orientate::vehicle::dubins::{DubinsPath, DubinsSegment, Pose2};
use strapdown::nalgebra::{Vector2, try_convert};

use super::body::Field;
use super::path::{Curve, Leg, opposite};
use crate::route::RouteError;

/// By how much the car turns in one step at first, in radians.
const TURN: f64 = TAU / 32.0;
/// How often the search starts again with half the step if it finds nothing. It takes small steps to get out of a tight place.
const HALVINGS: u32 = 2;
/// How many times longer a metre in reverse counts.
const REVERSE: f64 = 1.5;

/// A car with nothing around it: how tight it turns, and how long it takes to change between forward and reverse, in metres and
/// seconds.
#[derive(Clone, Copy, Debug)]
pub(super) struct Steering {
    pub(super) radius: f64,
    pub(super) change: f64,
}

/// Where the car is, and which way it moves.
#[derive(Clone, Copy, Debug)]
pub(super) struct Motion {
    pub(super) place: Vector2<f64>,
    pub(super) course: f64,
    pub(super) is_reverse: bool,
}

impl Motion {
    pub(super) const fn forward(place: Vector2<f64>, heading: f64) -> Self {
        Self {
            place,
            course: heading,
            is_reverse: false,
        }
    }

    fn turned_around(self) -> Self {
        Self {
            course: opposite(self.course),
            is_reverse: !self.is_reverse,
            ..self
        }
    }

    /// From the way it moves to its heading.
    const fn to_heading(self) -> f64 {
        if self.is_reverse { PI } else { 0.0 }
    }

    /// The same pose, moving that way.
    fn moving(self, is_reverse: bool) -> Self {
        if self.is_reverse == is_reverse {
            self
        } else {
            self.turned_around()
        }
    }

    fn after(self, curve: &Curve) -> Self {
        let (place, course) = curve.at(curve.length);
        Self { place, course, ..self }
    }
}

/// The car was here, and came by these curves from another node.
#[derive(Clone, Debug)]
struct Node {
    motion: Motion,
    seconds: f64,
    from: Option<usize>,
    curves: Vec<Curve>,
    is_goal: bool,
}

/// Places so near to each other that only the fastest way to one of them counts.
type Key = (i64, i64, i64, bool);

/// The shortest curves from one motion to another, without looking at what is in the way.
pub(super) fn shortest(from: &Motion, to: &Motion, radius: f64) -> Option<Vec<Curve>> {
    let [from, to] = [from, to].map(|motion| Pose2::new(motion.place, motion.course));
    let path = DubinsPath::shortest(from, to, radius).ok()?;
    let mut start = (from.position, from.course);
    let curves = path.segments().iter().map(|segment| {
        let curvature = match segment {
            DubinsSegment::Arc {
                turn: Turn::Positive, ..
            } => 1.0 / radius,
            DubinsSegment::Arc { .. } => -1.0 / radius,
            DubinsSegment::Straight { .. } => 0.0,
        };
        let curve = Curve {
            start: start.0,
            course: start.1,
            curvature,
            length: segment.length(),
        };
        start = curve.at(curve.length);
        curve
    });
    Some(curves.filter(|curve| curve.length > 1e-9).collect())
}

/// What to look for.
#[derive(Clone, Copy, Debug)]
pub(super) struct Trip {
    pub(super) start: Motion,
    pub(super) goal: Motion,
    /// Whether the car will drive the legs that are found from their end to their start.
    pub(super) is_backwards: bool,
}

/// Looks for the legs from the start to the goal, with smaller and smaller steps.
///
/// # Errors
///
/// Returns [`RouteError::NoWay`] if there are none, and [`RouteError::TooHard`] if it has found none after so many tries.
pub(super) fn find(field: &Field, steering: Steering, trip: Trip, most_tries: u32) -> Result<Vec<Leg>, RouteError> {
    let mut left = most_tries;
    let mut turn = TURN;
    for _ in 0..=HALVINGS {
        let mut search = Search::new(field, steering, trip, turn);
        let found = search.run(left);
        if !matches!(found, Err(RouteError::NoWay)) {
            return found;
        }
        left = left.saturating_sub(search.tries);
        turn /= 2.0;
    }
    Err(RouteError::NoWay)
}

/// Hybrid A* (Dolgov, Thrun, Montemerlo and Diebel, 2010): it tries short curves from place to place, those first that look the
/// fastest, and from each place also the shortest curves to the goal.
struct Search<'a> {
    field: &'a Field,
    steering: Steering,
    trip: Trip,
    /// By how much the car turns in one step, in radians.
    turn: f64,
    tries: u32,
    nodes: Vec<Node>,
    open: BinaryHeap<Reverse<(u64, usize)>>,
    fastest: HashMap<Key, f64>,
    /// How long the fastest path to the goal takes, of those that were found.
    best: f64,
}

impl<'a> Search<'a> {
    fn new(field: &'a Field, steering: Steering, trip: Trip, turn: f64) -> Self {
        Self {
            field,
            steering,
            trip,
            turn,
            tries: 0,
            nodes: Vec::new(),
            open: BinaryHeap::new(),
            fastest: HashMap::new(),
            best: f64::INFINITY,
        }
    }

    fn run(&mut self, most_tries: u32) -> Result<Vec<Leg>, RouteError> {
        let start = self.trip.start;
        if self.field.seconds_from(start.place).is_none() {
            return Err(RouteError::NoWay);
        }
        for motion in [start, start.turned_around()] {
            self.add(Node {
                motion,
                seconds: 0.0,
                from: None,
                curves: Vec::new(),
                is_goal: false,
            });
        }
        let mut done = HashSet::new();
        while let Some(Reverse((_, index))) = self.open.pop() {
            let Some(node) = self.nodes.get(index) else { continue };
            if node.is_goal {
                return Ok(self.legs_to(index));
            }
            let (motion, seconds) = (node.motion, node.seconds);
            if !done.insert(self.key(&motion)) {
                continue;
            }
            if self.tries >= most_tries {
                return self.best_so_far().ok_or(RouteError::TooHard);
            }
            self.tries = self.tries.saturating_add(1);
            self.go_on(index, motion, seconds);
        }
        Err(RouteError::NoWay)
    }

    /// Tries all ways to go on from a node.
    fn go_on(&mut self, from: usize, motion: Motion, seconds: f64) {
        let length = self.turn * self.steering.radius;
        let around = motion.turned_around();
        for (motion, seconds) in [(motion, seconds), (around, seconds + self.steering.change)] {
            if let Some(curves) = shortest(&motion, &self.trip.goal.moving(motion.is_reverse), self.steering.radius) {
                self.try_curves(from, motion, seconds, curves, true);
            }
            for side in [-1.0, 0.0, 1.0] {
                let curve = Curve {
                    start: motion.place,
                    course: motion.course,
                    curvature: side / self.steering.radius,
                    length,
                };
                self.try_curves(from, motion, seconds, vec![curve], false);
            }
        }
    }

    /// Adds the node at the end of the curves if the car can drive them, and no faster way there is known.
    fn try_curves(&mut self, from: usize, motion: Motion, mut seconds: f64, curves: Vec<Curve>, is_goal: bool) {
        let will_reverse = motion.is_reverse != self.trip.is_backwards;
        let factor = if will_reverse { REVERSE } else { 1.0 };
        let end = curves.last().map_or(motion, |curve| motion.after(curve));
        for curve in &curves {
            let Some(cost) = self.field.cost(curve, motion.to_heading()) else {
                return;
            };
            seconds += factor * cost.seconds;
            if seconds >= self.best {
                return;
            }
        }
        if is_goal {
            self.best = seconds;
        }
        self.add(Node {
            motion: end,
            seconds,
            from: Some(from),
            curves,
            is_goal,
        });
    }

    fn add(&mut self, node: Node) {
        let left = if node.is_goal {
            0.0
        } else {
            let key = self.key(&node.motion);
            let known = self.fastest.entry(key).or_insert(f64::INFINITY);
            if node.seconds >= *known {
                return;
            }
            *known = node.seconds;
            let Some(left) = self.field.seconds_from(node.motion.place) else {
                return;
            };
            left
        };
        // The bits of positive numbers have the order of the numbers.
        let order = (node.seconds + left.max(0.0)).to_bits();
        self.open.push(Reverse((order, self.nodes.len())));
        self.nodes.push(node);
    }

    fn key(&self, motion: &Motion) -> Key {
        // A straight step always leads to another place.
        let side = self.turn * self.steering.radius / SQRT_2;
        let number = |along: f64| try_convert(libm::floor(along)).unwrap_or(i64::MAX);
        // Two for each step.
        let directions = libm::round(2.0 * TAU / self.turn);
        let direction = libm::round(motion.course.rem_euclid(TAU) / TAU * directions).rem_euclid(directions);
        (
            number(motion.place.x / side),
            number(motion.place.y / side),
            number(direction),
            motion.is_reverse,
        )
    }

    fn best_so_far(&self) -> Option<Vec<Leg>> {
        // Each path to the goal is faster than those before it.
        let index = self.nodes.iter().rposition(|node| node.is_goal)?;
        Some(self.legs_to(index))
    }

    fn legs_to(&self, goal: usize) -> Vec<Leg> {
        let mut nodes = Vec::new();
        let mut next = Some(goal);
        while let Some(node) = next.and_then(|index| self.nodes.get(index)) {
            nodes.push(node);
            next = node.from;
        }
        let mut legs: Vec<Leg> = Vec::new();
        for node in nodes.into_iter().rev().filter(|node| !node.curves.is_empty()) {
            let is_reverse = node.motion.is_reverse;
            match legs.last_mut().filter(|leg| leg.is_reverse == is_reverse) {
                Some(leg) => leg.curves.extend_from_slice(&node.curves),
                None => legs.push(Leg {
                    is_reverse,
                    curves: node.curves.clone(),
                }),
            }
        }
        legs
    }
}

/// Makes a leg faster where that is possible without coming closer to anything than it did, or than the margin.
pub(super) fn smooth(leg: &Leg, field: &Field, radius: f64) -> Leg {
    /// How often it goes over the leg.
    const TIMES: u32 = 3;
    /// So many parts are replaced at once at most, so that the time for a leg only grows with its length.
    const MOST: usize = 100;
    let turned = if leg.is_reverse { PI } else { 0.0 };
    let motion = |(place, course)| Motion {
        place,
        course,
        is_reverse: leg.is_reverse,
    };
    let mut curves = leg.curves.clone();
    for _ in 0..TIMES {
        let longest = TURN * radius;
        let parts: Vec<_> = curves.iter().flat_map(|curve| curve.parts(longest)).collect();
        curves.clear();
        let mut rest = parts.as_slice();
        while let Some((first, others)) = rest.split_first() {
            let shorter = (3..=rest.len().min(MOST)).rev().find_map(|count| {
                let (old, rest) = rest.split_at_checked(count)?;
                let end = old.last()?;
                let new = shortest(
                    &motion((first.start, first.course)),
                    &motion(end.at(end.length)),
                    radius,
                )?;
                is_better(&new, old, field, turned).then_some((new, rest))
            });
            if let Some((new, after)) = shorter {
                curves.extend(new);
                rest = after;
            } else {
                curves.push(*first);
                rest = others;
            }
        }
        curves = joined(&curves);
    }
    Leg { curves, ..leg.clone() }
}

/// Whether the new curves take less time than the old ones, and don't come closer to anything.
fn is_better(new: &[Curve], old: &[Curve], field: &Field, turned: f64) -> bool {
    let total = |curves: &[Curve]| {
        curves.iter().try_fold((0.0, f64::INFINITY), |(seconds, room), curve| {
            let cost = field.cost(curve, turned)?;
            Some((seconds + cost.seconds, cost.room.min(room)))
        })
    };
    let length = |curves: &[Curve]| curves.iter().map(|curve| curve.length).sum::<f64>();
    // This is quick to see, and nearly always so.
    if length(new) > 1.5 * length(old) {
        return false;
    }
    let (Some(new), Some(old)) = (total(new), total(old)) else {
        return false;
    };
    new.0 < old.0 - 1e-3 && new.1 >= old.1 - 1e-9
}

/// The same curves, with one in place of two that go on in the same way.
fn joined(curves: &[Curve]) -> Vec<Curve> {
    let mut joined: Vec<Curve> = Vec::new();
    for curve in curves {
        match joined
            .last_mut()
            .filter(|last| (last.curvature - curve.curvature).abs() < 1e-12)
        {
            Some(last) => last.length += curve.length,
            None => joined.push(*curve),
        }
    }
    joined
}
