//! Where a robot was a moment ago.

use std::collections::VecDeque;

use strapdown::{Micros, NavError, PlanarPose};

use crate::map::place::{Place, wrapped};

/// The latest poses of a robot, to ask where it was while a lidar turned.
///
/// # Examples
///
/// ```
/// use brant::map::PoseHistory;
/// use strapdown::uom::si::f64::Length;
/// use strapdown::uom::si::length::meter;
/// use strapdown::{Micros, PlanarPose};
///
/// let at = |metres| PlanarPose { north: Length::new::<meter>(metres), ..PlanarPose::default() };
/// let mut history = PoseHistory::new(Micros(1_000_000));
/// history.push(Micros(100), at(1.0))?;
/// history.push(Micros(200), at(2.0))?;
/// let north = |time| history.at(Micros(time)).map(|pose| pose.north.get::<meter>());
/// assert!((north(150).unwrap() - 1.5).abs() < 1e-9);
/// // It goes on as it moved last.
/// assert!((north(250).unwrap() - 2.5).abs() < 1e-9);
/// # Ok::<(), strapdown::NavError>(())
/// ```
#[derive(Clone, Debug, PartialEq)]
pub struct PoseHistory {
    kept_for: Micros,
    poses: VecDeque<(Micros, Place)>,
}

impl PoseHistory {
    /// Without any pose yet. Poses are forgotten once they are older than `kept_for`, seen from the latest. Half a second
    /// is plenty for a lidar that turns ten times a second.
    pub const fn new(kept_for: Micros) -> Self {
        Self {
            kept_for,
            poses: VecDeque::new(),
        }
    }

    /// Adds where the robot is now. Two poses at the same time count as one, and the later one replaces the first.
    ///
    /// # Errors
    ///
    /// Returns [`NavError::TimeMismatch`] if `time` is before that of the last pose, and [`NavError::NonFinite`] if the pose
    /// isn't finite. Nothing has changed then.
    pub fn push(&mut self, time: Micros, pose: PlanarPose) -> Result<(), NavError> {
        let mut place = Place::new(&pose);
        if !place.is_finite() {
            return Err(NavError::NonFinite { what: "robot pose" });
        }
        if let Some((last, before)) = self.poses.back().copied() {
            place.heading = before.heading + wrapped(place.heading - before.heading);
            if time < last {
                return Err(NavError::TimeMismatch {
                    expected: last,
                    found: time,
                });
            }
            if time == last {
                self.poses.pop_back();
            }
        }
        self.poses.push_back((time, place));
        let is_old = |time: Micros, now: Micros| now.since(time).is_some_and(|age| age > self.kept_for);
        // The one before the oldest that is asked for is still needed.
        while self.poses.get(1).is_some_and(|(second, _)| is_old(*second, time)) {
            self.poses.pop_front();
        }
        Ok(())
    }

    /// Where the robot was, on a straight line between two poses. Before the first pose and after the last, it is taken to have
    /// moved as it did next to it. The heading goes on counting after a whole turn. Returns `None` if there is no pose at all.
    pub fn at(&self, time: Micros) -> Option<PlanarPose> {
        self.place_at(time).map(|place| place.pose())
    }

    pub(super) fn place_at(&self, time: Micros) -> Option<Place> {
        let after = self.poses.partition_point(|(at, _)| *at < time);
        let after = after.clamp(1, self.poses.len().saturating_sub(1).max(1));
        let (from_time, from) = self.poses.get(after.saturating_sub(1))?;
        let Some((to_time, to)) = self.poses.get(after) else {
            return Some(*from);
        };
        let seconds = |time: Micros| time.as_seconds() - from_time.as_seconds();
        Some(from.towards(to, seconds(time) / seconds(*to_time)))
    }
}

#[cfg(test)]
mod tests {
    use super::PoseHistory;
    use crate::map::place::Place;
    use strapdown::nalgebra::Vector2;
    use strapdown::{Micros, PlanarPose};

    fn pointing(heading: f64) -> PlanarPose {
        Place {
            position: Vector2::zeros(),
            heading,
        }
        .pose()
    }

    #[test]
    fn a_robot_that_turns_past_south_goes_the_short_way() {
        let mut history = PoseHistory::new(Micros(1000));
        history.push(Micros(0), pointing(3.1)).unwrap();
        history.push(Micros(100), pointing(-3.1)).unwrap();
        let halfway = history.place_at(Micros(50)).unwrap().heading;
        assert!((halfway - std::f64::consts::PI).abs() < 1e-9, "{halfway}");
    }

    #[test]
    fn old_poses_are_forgotten_and_the_past_is_refused() {
        let mut history = PoseHistory::new(Micros(100));
        assert_eq!(history.at(Micros(0)), None);
        for time in (0..1000).step_by(10) {
            history.push(Micros(time), pointing(0.0)).unwrap();
        }
        assert!(history.poses.len() <= 12, "{}", history.poses.len());
        let before = history.clone();
        assert!(history.push(Micros(5), pointing(0.0)).is_err());
        assert!(history.push(Micros(2000), pointing(f64::NAN)).is_err());
        assert_eq!(history, before);
    }
}
