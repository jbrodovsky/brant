//! The points of a 2D lidar, and the turns that they make.

use core::f64::consts::{PI, TAU};
use core::mem;

use num_traits::ToPrimitive;
use strapdown::Micros;
use strapdown::uom::si::angle::radian;
use strapdown::uom::si::f64::{Angle, Length};

/// One turn has no more points than this. Those of a denser one are left out from there on.
pub const MOST_POINTS: usize = 1_024;

/// How much of what a new point says about the pace of the lidar is believed.
const TRUST: f64 = 0.05;

/// One point that a lidar measured.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LidarPoint {
    /// When it was measured.
    pub measured_at: Micros,
    /// Where it is, from the forward axis of the lidar towards the right: from zero to a whole turn.
    pub angle: Angle,
    /// How far it is, or `None` if nothing came back.
    pub range: Option<Length>,
    /// How strong the light was that came back. Each lidar has its own scale.
    pub intensity: u8,
}

/// One turn of a lidar, from the forward axis over the right.
///
/// It has the fields of a `LaserScan` of `brant::map`, apart from the limits of the lidar's range. The beams are the same time and
/// the same angle apart. That is so for a lidar that turns steadily.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Turn<'a> {
    /// When the first beam was measured.
    pub started_at: Micros,
    /// The time from the first beam of this turn to the first of the next, or to where the points were left out.
    pub duration: Micros,
    /// Where the first beam points, from the forward axis of the sensor towards the right.
    pub first_angle: Angle,
    /// The angle from one beam to the next.
    pub angle_step: Angle,
    /// How far each beam went, or `None` if nothing came back or its message was lost.
    pub ranges: &'a [Option<Length>],
}

/// Puts the points of a lidar together to whole turns.
///
/// A turn ends when the lidar points ahead again. The part of a turn before the first such moment is left out. If points are
/// missing, because a message was broken, the turn has a hole there. If more than half a turn is missing, that turn is left out.
///
/// The lidar has to turn to the right, and at least 8 points have to be in a turn.
#[derive(Clone, Debug)]
pub struct Turns {
    last: Option<Slot>,
    /// The usual step from one point to the next.
    pace: Option<Pace>,
    /// The first slot of the present turn, or `None` before the first whole turn.
    first: Option<Slot>,
    /// The last slot that has a place in `ranges`.
    kept: Option<Slot>,
    count: usize,
    ranges: [Option<Length>; MOST_POINTS],
    /// Those of the turn that was handed over last.
    finished: [Option<Length>; MOST_POINTS],
}

/// Where the lidar pointed, in radians, and when, in microseconds.
#[derive(Clone, Copy, Debug)]
struct Slot {
    time: f64,
    angle: f64,
}

/// From one point to the next.
#[derive(Clone, Copy, Debug)]
struct Pace {
    time: f64,
    angle: f64,
}

/// A turn that is over, without its ranges.
#[derive(Clone, Copy, Debug)]
struct Finished {
    first: Slot,
    pace: Pace,
    count: usize,
}

impl Default for Turns {
    fn default() -> Self {
        Self::new()
    }
}

/// An angle from zero to a whole turn.
fn wrapped(angle: f64) -> f64 {
    let angle = libm::fmod(angle, TAU);
    if angle < 0.0 { angle + TAU } else { angle }
}

fn micros(time: f64) -> Micros {
    Micros(libm::round(time).to_u64().unwrap_or(0))
}

impl Turns {
    /// No points so far.
    pub const fn new() -> Self {
        Self {
            last: None,
            pace: None,
            first: None,
            kept: None,
            count: 0,
            ranges: [None; MOST_POINTS],
            finished: [None; MOST_POINTS],
        }
    }

    /// Takes the next point, and gives the turn that ended before it, if one did.
    pub fn add(&mut self, point: &LidarPoint) -> Option<Turn<'_>> {
        let slot = Slot {
            time: point.measured_at.0 as f64,
            angle: wrapped(point.angle.get::<radian>()),
        };
        let finished = self.fill_up_to(&slot);
        let finished = self.put(slot, point.range).or(finished);
        finished.and_then(|finished| self.hand_over(&finished))
    }

    /// Leaves holes for the points that are missing before `slot`.
    fn fill_up_to(&mut self, slot: &Slot) -> Option<Finished> {
        let last = self.last?;
        let step = Pace {
            // Less than zero if the clock of the device was just set right.
            time: (slot.time - last.time).max(0.0),
            angle: wrapped(slot.angle - last.angle),
        };
        let pace = *self.pace.get_or_insert(step);
        let steps = libm::round(step.angle / pace.angle);
        let half_a_turn = PI / pace.angle;
        // Also if one of them isn't a number.
        let is_usable = steps <= half_a_turn && step.time <= half_a_turn * pace.time.max(1.0) && half_a_turn >= 4.0;
        if !is_usable {
            // Also without the last point, or the next one could seem to have come round.
            *self = Self::new();
            return None;
        }
        if steps <= 1.0 {
            self.pace = Some(Pace {
                time: pace.time + TRUST * (step.time - pace.time),
                angle: pace.angle + TRUST * (step.angle - pace.angle),
            });
            return None;
        }
        let mut finished = None;
        for missing in 1..steps.to_u32().unwrap_or(0) {
            let part = f64::from(missing) / steps;
            let between = Slot {
                time: last.time + part * step.time,
                angle: wrapped(last.angle + part * step.angle),
            };
            finished = self.put(between, None).or(finished);
        }
        finished
    }

    /// Adds a beam. If the lidar has come round before it, that ends the turn.
    fn put(&mut self, slot: Slot, range: Option<Length>) -> Option<Finished> {
        let last = self.last.replace(slot);
        let has_come_round = last.is_some_and(|last| slot.angle < last.angle);
        let mut finished = None;
        if has_come_round {
            finished = self.end();
            self.first = Some(slot);
            self.count = 0;
        }
        if self.first.is_some()
            && let Some(place) = self.ranges.get_mut(self.count)
        {
            *place = range;
            self.kept = Some(slot);
            self.count = self.count.saturating_add(1);
        }
        finished
    }

    /// Ends the present turn.
    fn end(&mut self) -> Option<Finished> {
        let (first, last) = (self.first?, self.kept?);
        let steps = self.count.checked_sub(1).filter(|steps| *steps > 0)? as f64;
        mem::swap(&mut self.ranges, &mut self.finished);
        Some(Finished {
            first,
            pace: Pace {
                time: (last.time - first.time).max(0.0) / steps,
                angle: (last.angle - first.angle) / steps,
            },
            count: self.count,
        })
    }

    fn hand_over(&self, turn: &Finished) -> Option<Turn<'_>> {
        Some(Turn {
            started_at: micros(turn.first.time),
            duration: micros(turn.pace.time * turn.count as f64),
            first_angle: Angle::new::<radian>(turn.first.angle),
            angle_step: Angle::new::<radian>(turn.pace.angle),
            ranges: self.finished.get(..turn.count)?,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::{LidarPoint, MOST_POINTS, Turns};
    use std::vec::Vec;
    use strapdown::Micros;
    use strapdown::uom::si::angle::degree;
    use strapdown::uom::si::f64::{Angle, Length};
    use strapdown::uom::si::length::meter;

    /// The points of a lidar with 100 points a turn, 1 ms apart, that starts at 90 degrees. The range is the number of the point.
    fn point(number: u32) -> LidarPoint {
        LidarPoint {
            measured_at: Micros(u64::from(number) * 1_000),
            angle: Angle::new::<degree>((f64::from(number) + 25.0) % 100.0 * 3.6),
            range: Some(Length::new::<meter>(f64::from(number))),
            intensity: 0,
        }
    }

    /// When each turn started, how long it took and its ranges.
    fn turns(points: impl Iterator<Item = u32>) -> Vec<(u64, u64, Vec<Option<f64>>)> {
        let mut turns = Turns::new();
        let mut found = Vec::new();
        for number in points {
            if let Some(turn) = turns.add(&point(number)) {
                let step = turn.angle_step.get::<degree>();
                assert!((step - 3.6).abs() < 1e-9 && turn.first_angle.get::<degree>().abs() < 1e-9);
                let ranges = turn.ranges.iter().map(|range| range.map(|range| range.get::<meter>()));
                found.push((turn.started_at.0, turn.duration.0, ranges.collect()));
            }
        }
        found
    }

    #[test]
    fn a_turn_begins_ahead() {
        let turns = turns(0..300);
        assert_eq!(turns.len(), 2);
        let (started_at, duration, ranges) = &turns[1];
        assert_eq!((*started_at, *duration, ranges.len()), (175_000, 100_000, 100));
        assert!(
            (175..)
                .zip(ranges)
                .all(|(number, range)| *range == Some(f64::from(number)))
        );
    }

    #[test]
    fn missing_points_leave_a_hole() {
        // Over the end of a turn.
        let turns = turns((0..300).filter(|number| !(165..185).contains(number)));
        assert_eq!(turns.len(), 2);
        let holes = |turn: usize| turns[turn].2.iter().filter(|range| range.is_none()).count();
        assert_eq!((holes(0), holes(1)), (10, 10));
        assert_eq!(turns[1].0, 175_000);
        assert_eq!(turns[1].2[10], Some(185.0));
    }

    #[test]
    fn a_long_gap_ends_nothing() {
        // Exactly one turn is missing, which the angles don't show.
        let turns = turns((0..500).filter(|number| !(200..300).contains(number)));
        let starts: Vec<_> = turns.iter().map(|turn| turn.0).collect();
        assert_eq!(starts, [75_000, 375_000]);
    }

    #[test]
    fn a_turn_that_begins_after_a_gap_is_left_out() {
        // From 270 degrees to 180 degrees, one turn later.
        let turns = turns((0..500).filter(|number| !(150..225).contains(number)));
        let starts: Vec<_> = turns.iter().map(|turn| turn.0).collect();
        assert_eq!(starts, [275_000, 375_000]);
    }

    #[test]
    fn the_beams_of_a_turn_with_too_many_points_stay_in_place() {
        let mut turns = Turns::new();
        let mut found = 0;
        for number in 0_u32..5_000 {
            let point = LidarPoint {
                measured_at: Micros(u64::from(number) * 100),
                angle: Angle::new::<degree>(f64::from(number % 2_000) * 0.18),
                ..point(number)
            };
            let Some(turn) = turns.add(&point) else {
                continue;
            };
            found += 1;
            assert_eq!(turn.ranges.len(), MOST_POINTS);
            assert!((turn.angle_step.get::<degree>() - 0.18).abs() < 1e-9);
            assert_eq!(turn.duration, Micros(102_400));
        }
        assert_eq!(found, 1);
    }

    #[test]
    fn nonsense_does_no_harm() {
        let mut turns = Turns::new();
        for number in 0_u32..20_000 {
            let angle = match number % 7 {
                0 => f64::NAN,
                1 => f64::INFINITY,
                _ => f64::from(number.wrapping_mul(2_654_435_761)) * 1e-7,
            };
            let point = LidarPoint {
                measured_at: Micros(u64::from(number.wrapping_mul(40_503))),
                angle: Angle::new::<degree>(angle),
                ..point(number)
            };
            if let Some(turn) = turns.add(&point) {
                assert!(turn.ranges.len() <= MOST_POINTS);
            }
        }
    }
}
