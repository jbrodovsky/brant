//! Remembers how high the vehicle was and how it was tilted, for readings of the range finder that come late.

use strapdown::Micros;
use strapdown::nalgebra::Vector3;
use strapdown::uom::si::f64::Length;

use crate::FlightState;
use crate::ground_watch::OLDEST;

/// The time from one remembered moment to the next.
const INTERVAL: Micros = Micros(20_000);
/// One more than [`OLDEST`] needs, and one for the moment before that.
const LENGTH: usize = 17;

/// What the reading of a range finder depends on, at one moment.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Pose {
    time: Micros,
    /// As in [`FlightState::height`](crate::FlightState::height).
    pub(crate) height: Length,
    /// How far the body's down axis points down: 1 if the vehicle is level, and below zero if it is upside down.
    cosine_of_tilt: f64,
}

impl Pose {
    fn of(state: &FlightState) -> Self {
        let down_axis = state.attitude.raw() * Vector3::z();
        Self {
            time: state.time,
            height: state.height,
            cosine_of_tilt: down_axis.z,
        }
    }

    /// How high the vehicle is above flat ground if its range finder, which looks along the body's down axis, sees that at
    /// this `distance`. `None` if it doesn't look down.
    pub(crate) fn height_of_range(&self, distance: Length) -> Option<Length> {
        (self.cosine_of_tilt > 0.0).then(|| distance * self.cosine_of_tilt)
    }

    /// What was between this moment and a later one.
    fn between(&self, later: &Self, time: Micros) -> Option<Self> {
        let whole = later.time.since(self.time)?;
        let part = time.since(self.time)?;
        if whole == Micros(0) {
            return Some(*self);
        }
        let share = part.as_seconds() / whole.as_seconds();
        Some(Self {
            time,
            height: self.height + (later.height - self.height) * share,
            cosine_of_tilt: self.cosine_of_tilt + (later.cosine_of_tilt - self.cosine_of_tilt) * share,
        })
    }
}

/// The poses of the vehicle in the last 0.3 s, which is how old a reading of the range finder may be.
#[derive(Debug, Clone, Default)]
pub(crate) struct PoseMemory {
    poses: [Option<Pose>; LENGTH],
    /// Where the next pose goes, in the place of the oldest.
    next: usize,
    /// When the last pose was kept.
    kept_at: Option<Micros>,
    newest: Option<Pose>,
}

impl PoseMemory {
    /// Goes on to the time of `state`.
    pub(crate) fn follow(&mut self, state: &FlightState) {
        let pose = Pose::of(state);
        self.newest = Some(pose);
        let age = self.kept_at.and_then(|kept_at| pose.time.since(kept_at));
        if age.is_some_and(|age| age < INTERVAL) {
            return;
        }
        if let Some(place) = self.poses.get_mut(self.next) {
            *place = Some(pose);
        }
        self.next = self.next.saturating_add(1) % LENGTH;
        self.kept_at = Some(pose.time);
    }

    /// The pose at `time`, or nothing if that is longer than [`OLDEST`] before the newest one, or before the first. For a
    /// time after the newest one, it is that one.
    pub(crate) fn at(&self, time: Micros) -> Option<Pose> {
        let newest = self.newest.as_ref()?;
        let Some(age) = newest.time.since(time) else {
            return Some(*newest);
        };
        if age > OLDEST {
            return None;
        }
        let kept = || self.poses.iter().flatten();
        let before = kept().filter(|pose| pose.time <= time).max_by_key(|pose| pose.time)?;
        let after = kept().filter(|pose| pose.time > time).min_by_key(|pose| pose.time);
        before.between(after.unwrap_or(newest), time)
    }
}

#[cfg(test)]
mod tests {
    use strapdown::uom::si::angle;
    use strapdown::uom::si::f64::Angle;
    use strapdown::{RollPitchHeading, Rot, Vec3};

    use super::*;
    use crate::testing::meters;

    fn state(time: Micros, height: f64, [roll, pitch]: [f64; 2]) -> FlightState {
        let attitude = RollPitchHeading {
            roll: Angle::new::<angle::degree>(roll),
            pitch: Angle::new::<angle::degree>(pitch),
            heading: Angle::new::<angle::degree>(70.0),
        };
        FlightState {
            time,
            position: Vec3::zeros(),
            velocity: Vec3::zeros(),
            attitude: Rot::from_roll_pitch_heading(attitude),
            rate: Vec3::zeros(),
            height: meters(height),
            dynamic_pressure: None,
        }
    }

    fn assert_near(length: Length, expected: f64, tolerance: f64) {
        assert!(
            (length - meters(expected)).abs() < meters(tolerance),
            "{length:?}, not {expected}"
        );
    }

    #[test]
    fn a_tilted_range_finder_looks_farther_than_the_vehicle_is_high() {
        let height = |tilt| Pose::of(&state(Micros(0), 0.0, tilt)).height_of_range(meters(10.0));
        assert_near(height([0.0, 0.0]).unwrap(), 10.0, 1e-9);
        assert_near(height([60.0, 0.0]).unwrap(), 5.0, 1e-9);
        assert_near(height([0.0, -60.0]).unwrap(), 5.0, 1e-9);
        assert_eq!(height([120.0, 0.0]), None);
    }

    /// The vehicle sinks at 5 m/s and rolls at 60 degrees a second, from 1 s to 2 s. It says so every 4 ms.
    #[test]
    fn it_knows_the_height_and_the_tilt_of_the_last_moments() {
        let height = |time: Micros| 100.0 - 5.0 * time.as_seconds();
        let roll = |time: Micros| 60.0 * (time.as_seconds() - 1.0);
        let mut memory = PoseMemory::default();
        assert_eq!(memory.at(Micros(1_000_000)), None);
        for time in (1_000_000..=2_000_000).step_by(4_000).map(Micros) {
            memory.follow(&state(time, height(time), [roll(time), 0.0]));
        }
        for time in [2_000_000, 1_999_000, 1_987_000, 1_850_000, 1_700_000].map(Micros) {
            let pose = memory.at(time).unwrap();
            assert_near(pose.height, height(time), 1e-9);
            let above = pose.height_of_range(meters(10.0)).unwrap();
            assert_near(above, 10.0 * roll(time).to_radians().cos(), 1e-3);
        }
        assert_eq!(memory.at(Micros(1_699_999)), None);
        assert_eq!(memory.at(Micros(2_001_000)), memory.at(Micros(2_000_000)));
    }

    #[test]
    fn it_does_not_know_what_was_before_the_first_moment() {
        let mut memory = PoseMemory::default();
        memory.follow(&state(Micros(1_000_000), 100.0, [0.0, 0.0]));
        assert_eq!(memory.at(Micros(999_999)), None);
        assert_near(memory.at(Micros(1_000_000)).unwrap().height, 100.0, 1e-9);
    }
}
