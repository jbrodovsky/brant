//! Where a robot on wheels has just been, by what its wheels say.

use strapdown::Micros;
use strapdown::nalgebra::{Rotation2, Vector2};
use strapdown::uom::si::angular_velocity::radian_per_second;
use strapdown::uom::si::velocity::meter_per_second;

use crate::SpeedTurn;

/// The time from one remembered place to the next, at least.
const INTERVAL: Micros = Micros(10_000);
/// How many places are remembered.
const LENGTH: usize = 64;
/// The trail is known for at least this long.
#[cfg(test)]
const LONGEST: Micros = Micros(600_000);

/// A speed ahead in m/s and a turn rate to the right in rad/s.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub(super) struct Rolling {
    pub(super) speed: f64,
    pub(super) turn: f64,
}

impl Rolling {
    pub(super) const fn is_finite(&self) -> bool {
        self.speed.is_finite() && self.turn.is_finite()
    }

    /// A part of it, on the same arc.
    pub(super) const fn times(&self, part: f64) -> Self {
        Self {
            speed: self.speed * part,
            turn: self.turn * part,
        }
    }

    /// The motion on the way from this one to another, of which `part` is over.
    pub(super) const fn towards(&self, other: &Self, part: f64) -> Self {
        Self {
            speed: self.speed + (other.speed - self.speed) * part,
            turn: self.turn + (other.turn - self.turn) * part,
        }
    }
}

impl From<&SpeedTurn> for Rolling {
    fn from(speeds: &SpeedTurn) -> Self {
        Self {
            speed: speeds.speed.get::<meter_per_second>(),
            turn: speeds.turn_rate.get::<radian_per_second>(),
        }
    }
}

/// A position in metres and a heading in radians, from where the trail began.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub(super) struct Place {
    position: Vector2<f64>,
    heading: f64,
}

impl Place {
    /// Where the robot is after rolling on for some seconds: on an arc.
    pub(super) fn after(&self, rolling: &Rolling, seconds: f64) -> Self {
        let half = rolling.turn * seconds / 2.0;
        // The straight line to the end of the arc points halfway, and is a little shorter than the arc.
        let shorter = if half.abs() < 1e-9 { 1.0 } else { libm::sin(half) / half };
        let direction = self.heading + half;
        let line = Vector2::new(libm::cos(direction), libm::sin(direction));
        Self {
            position: self.position + line * (rolling.speed * seconds * shorter),
            heading: self.heading + 2.0 * half,
        }
    }

    /// Where on the trail something is that is seen from here, forward and to the right.
    pub(super) fn out_of(&self, seen: Vector2<f64>) -> Vector2<f64> {
        self.position + Rotation2::new(self.heading) * seen
    }

    /// How something on the trail looks from here, forward and to the right.
    pub(super) fn look_at(&self, point: Vector2<f64>) -> Vector2<f64> {
        Rotation2::new(-self.heading) * (point - self.position)
    }

    fn between(&self, later: &Self, part: f64) -> Self {
        Self {
            position: self.position + (later.position - self.position) * part,
            heading: self.heading + (later.heading - self.heading) * part,
        }
    }
}

/// The last moments of a robot on wheels.
#[derive(Debug, Clone, PartialEq)]
pub(super) struct Trail {
    places: [Option<(Micros, Place)>; LENGTH],
    /// Where the next place goes, instead of the oldest.
    next: usize,
    /// When the last place was kept.
    kept_at: Micros,
    /// The newest place, and how the robot rolled there.
    newest: (Micros, Place),
    rolling: Rolling,
}

impl Trail {
    /// A trail that begins here and now.
    pub(super) fn new(time: Micros, rolling: Rolling) -> Self {
        let mut trail = Self {
            places: [None; LENGTH],
            next: 0,
            kept_at: time,
            newest: (time, Place::default()),
            rolling,
        };
        trail.keep();
        trail
    }

    /// Goes on to `time`. The robot has rolled like this since the last time.
    pub(super) fn go_on(&mut self, time: Micros, rolling: Rolling) {
        let (before, place) = self.newest;
        let Some(passed) = time.since(before) else { return };
        self.newest = (time, place.after(&rolling, passed.as_seconds()));
        self.rolling = rolling;
        if time.since(self.kept_at).is_some_and(|age| age >= INTERVAL) {
            self.keep();
        }
    }

    fn keep(&mut self) {
        if let Some(place) = self.places.get_mut(self.next) {
            *place = Some(self.newest);
        }
        self.next = self.next.saturating_add(1) % LENGTH;
        self.kept_at = self.newest.0;
    }

    /// When the wheels last said something, and what.
    pub(super) const fn newest(&self) -> (Micros, Rolling) {
        (self.newest.0, self.rolling)
    }

    /// Where the robot was at `time`, or nothing if that is too long ago. After the newest place, it is taken to have rolled on.
    pub(super) fn at(&self, time: Micros) -> Option<Place> {
        let (newest_at, newest) = self.newest;
        if let Some(later) = time.since(newest_at) {
            return Some(newest.after(&self.rolling, later.as_seconds()));
        }
        let kept = || self.places.iter().flatten().chain(core::iter::once(&self.newest));
        let (from, before) = kept().filter(|(at, _)| *at <= time).max_by_key(|(at, _)| *at)?;
        let (to, after) = kept().filter(|(at, _)| *at > time).min_by_key(|(at, _)| *at)?;
        let part = time.since(*from)?.as_seconds() / to.since(*from)?.as_seconds();
        Some(before.between(after, part))
    }
}

#[cfg(test)]
mod tests {
    use super::{LONGEST, Rolling, Trail};
    use strapdown::Micros;
    use strapdown::nalgebra::Vector2;

    const CIRCLE: Rolling = Rolling { speed: 0.5, turn: 1.0 };

    /// A robot that has driven on a circle to the right for two seconds, and says so every 4 ms.
    fn trail() -> Trail {
        let mut trail = Trail::new(Micros(0), CIRCLE);
        for time in (4_000..=2_000_000).step_by(4_000) {
            trail.go_on(Micros(time), CIRCLE);
        }
        trail
    }

    #[test]
    fn it_knows_where_the_robot_was() {
        let trail = trail();
        for time in [2_050_000, 2_000_000, 1_999_000, 1_983_000, 2_000_000 - LONGEST.0] {
            let place = trail.at(Micros(time)).unwrap();
            let angle = Micros(time).as_seconds();
            assert!((place.heading - angle).abs() < 1e-9);
            let expected = Vector2::new(0.5 * angle.sin(), 0.5 * (1.0 - angle.cos()));
            assert!((place.position - expected).norm() < 1e-4, "{time}: {place:?}");
        }
        assert_eq!(trail.at(Micros(1_000_000)), None);
        assert_eq!(Trail::new(Micros(5), CIRCLE).at(Micros(4)), None);
    }

    #[test]
    fn what_is_seen_from_a_place_stays_where_it_is() {
        let place = trail().at(Micros(1_900_000)).unwrap();
        let seen = Vector2::new(0.7, -0.3);
        assert!((place.look_at(place.out_of(seen)) - seen).norm() < 1e-12);
    }

    #[test]
    fn time_does_not_go_back() {
        let mut trail = trail();
        let before = trail.clone();
        trail.go_on(Micros(1_000_000), Rolling::default());
        assert_eq!(trail, before);
    }
}
