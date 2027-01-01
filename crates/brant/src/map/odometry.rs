//! How a robot moves, from one lidar scan to the next.

use std::collections::VecDeque;
use std::num::NonZeroUsize;

use strapdown::nalgebra::{Matrix3, Vector3};
use strapdown::uom::si::f64::Length;
use strapdown::uom::si::length::{centimeter, meter};
use strapdown::{Micros, NavError, PlanarPose};

use crate::map::error::check_positive;
use crate::map::matching::{Match, WallsFrom, covariance_of, match_points};
use crate::map::place::{Place, Uncertain};
use crate::map::surfaces::{Surface, Surfaces, surfaces_of};
use crate::map::{LaserScan, ScanPoints};

/// The settings of a [`ScanOdometry`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ScanOdometryConfig {
    /// Where the lidar is on the robot.
    pub mounting: PlanarPose,
    /// After this way, a scan is compared with a newer one.
    pub key_distance: Length,
    /// The same if less than this part of a scan's points is on the walls of the older one.
    pub smallest_overlap: f64,
    /// Each scan is compared with so many of these older ones together. With only one, a person who walks along with the
    /// robot drags it: in one scan they look like a wall, but in the ones before they stood somewhere else.
    pub compared_with: NonZeroUsize,
}

impl Default for ScanOdometryConfig {
    /// For a lidar in the middle of a small robot, with a new scan to compare with every 50 cm, and the last ten of these.
    fn default() -> Self {
        Self {
            mounting: PlanarPose::default(),
            key_distance: Length::new::<centimeter>(50.0),
            smallest_overlap: 0.7,
            compared_with: NonZeroUsize::MIN.saturating_add(9),
        }
    }
}

/// How the robot moved from the end of one scan to the end of the next.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ScanMotion {
    /// The end of the scan before.
    pub from: Micros,
    /// The end of this scan.
    pub to: Micros,
    /// Where the robot is now, as seen from where it was: `north` is forward, and `east` is to the right.
    pub moved: PlanarPose,
    /// How uncertain that is: the covariance of forward, right and heading, in metres and radians. It is very large in a
    /// direction of which the walls say nothing, in which `moved` is only what was expected.
    pub covariance: Matrix3<f64>,
}

/// The deviation in a direction of which nothing is known, in metres and radians. It is as far as a robot may move between two
/// scans. More would do harm: what is known of the other directions is never quite apart from it.
const UNKNOWN: f64 = 0.5;

/// What a scan adds to the covariance of a pose because it is never quite straight: nobody knows exactly how the robot moved
/// during it. This is for 2 cm/s and a little more than 1 degree/s, over half a turn of the lidar.
fn bent() -> Matrix3<f64> {
    Matrix3::from_diagonal(&Vector3::new(1e-6, 1e-6, 1e-6))
}

/// What the next scans are compared with.
#[derive(Clone, Debug, PartialEq)]
struct Key {
    /// The walls of the newest key scan and the ones before, as seen from the place of the newest.
    walls: Surfaces,
    /// Where the robot was at the newest one, in the axes of the first scan.
    place: Place,
}

/// A key scan.
#[derive(Clone, Debug, PartialEq)]
struct KeyScan {
    walls: Vec<Surface>,
    /// Where the robot was, in the axes of the first scan.
    place: Place,
}

/// The scan before.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Last {
    time: Micros,
    /// Where the other source of motion had the robot.
    told: Place,
    /// Where the robot was, seen from the key.
    seen: Uncertain,
}

/// Measures how a robot moves by laying each lidar scan on earlier ones. It needs a rough source of motion beside
/// it, such as wheels, and drifts much less than that.
///
/// It needs walls. In a long corridor without doors, it knows how the robot turns and moves across it, and says that it doesn't
/// know how far it went. There it goes by the other source of motion.
///
/// Scans aren't compared with the last one but with a few key scans, the newest of which stays the same for as long as the robot is
/// near it. So a robot that stands still doesn't drift, and who walks along with it doesn't drag it.
#[derive(Clone, Debug, PartialEq)]
pub struct ScanOdometry {
    config: ScanOdometryConfig,
    key: Option<Key>,
    /// The key scans, the oldest first.
    key_scans: VecDeque<KeyScan>,
    last: Option<Last>,
}

impl ScanOdometry {
    /// Without any scan yet.
    ///
    /// # Errors
    ///
    /// Returns [`NavError::NonFinite`] or [`NavError::Invalid`] if a number of `config` can't be used.
    pub fn new(config: ScanOdometryConfig) -> Result<Self, NavError> {
        if !Place::new(&config.mounting).is_finite() {
            return Err(NavError::NonFinite { what: "lidar mounting" });
        }
        check_positive(config.key_distance.get::<meter>(), "key distance")?;
        check_positive(config.smallest_overlap, "smallest overlap")?;
        Ok(Self {
            config,
            key: None,
            key_scans: VecDeque::new(),
            last: None,
        })
    }

    /// Takes the next scan, and says how the robot moved since the one before. The first scan gives `None`, and so does one
    /// that doesn't fit, after which it begins anew.
    ///
    /// `pose_at` says where another source of motion has the robot at a time, such as a [`PoseHistory`](crate::map::PoseHistory)
    /// of an estimator. It straightens the scan, and is where the search begins. Only the motion between two scans matters, so it
    /// may have drifted.
    ///
    /// # Errors
    ///
    /// Returns [`NavError::TimeMismatch`] if the scan isn't after the one before, and [`NavError::NonFinite`] if a number of it
    /// or a pose isn't finite. Nothing has changed then.
    pub fn step(
        &mut self,
        scan: &LaserScan<'_>,
        pose_at: impl Fn(Micros) -> PlanarPose,
    ) -> Result<Option<ScanMotion>, NavError> {
        let points = ScanPoints::straighten(scan, &self.config.mounting, &pose_at)?;
        let told = Place::new(&pose_at(points.taken_at()));
        self.follow(&points, told)
    }

    /// Takes the next scan if it is straight already. `told` is where the other source of motion had the robot at its end.
    pub(super) fn follow(&mut self, points: &ScanPoints, told: Place) -> Result<Option<ScanMotion>, NavError> {
        if !told.is_finite() {
            return Err(NavError::NonFinite { what: "robot pose" });
        }
        let now = points.taken_at();
        let Some((last, key)) = self.last.zip(self.key.as_ref()) else {
            self.begin(points, told);
            return Ok(None);
        };
        if now <= last.time {
            return Err(NavError::TimeMismatch {
                expected: last.time,
                found: now,
            });
        }
        let expected = last.seen.place.then(&last.told.to(&told));
        let found = match_points(points.points(), &key.walls, WallsFrom::Scans, expected);
        Ok(self.take(points, told, found))
    }

    /// Goes on from this scan.
    fn take(&mut self, points: &ScanPoints, told: Place, found: Option<Match>) -> Option<ScanMotion> {
        let Some((last, found)) = self.last.zip(found) else {
            self.begin(points, told);
            return None;
        };
        let seen = Uncertain {
            place: found.place,
            covariance: covariance_of(&found.information, UNKNOWN) + bent(),
        };
        // Both places are off, each for itself.
        let moved = last.seen.back().then(&seen);
        let motion = ScanMotion {
            from: last.time,
            to: points.taken_at(),
            moved: last.seen.place.to(&found.place).pose(),
            covariance: moved.covariance,
        };
        self.last = Some(Last {
            time: motion.to,
            told,
            seen,
        });
        self.renew_key(points, told, &found);
        Some(motion)
    }

    /// Where the robot is, as seen from where it was at the end of the first scan. It drifts. After a scan that didn't fit, it
    /// goes on from the last one that did.
    pub fn pose(&self) -> PlanarPose {
        self.place().pose()
    }

    fn place(&self) -> Place {
        let place = self
            .key
            .as_ref()
            .zip(self.last)
            .map(|(key, last)| key.place.then(&last.seen.place));
        place.unwrap_or(Place::HERE)
    }

    /// Makes this scan the first one. Where the robot was before isn't known well enough to use what it saw there.
    fn begin(&mut self, points: &ScanPoints, told: Place) {
        self.key_scans.clear();
        self.add_key(points, told);
    }

    /// Compares the next scans with this one, too.
    fn add_key(&mut self, points: &ScanPoints, told: Place) {
        let place = self.place();
        while self.key_scans.len() >= self.config.compared_with.get() {
            self.key_scans.pop_front();
        }
        self.key_scans.push_back(KeyScan {
            walls: surfaces_of(points),
            place,
        });
        let walls_from_here = |scan: &KeyScan| {
            let seen = place.to(&scan.place);
            let walls = scan.walls.iter().map(|wall| wall.seen_from(&seen));
            walls.collect::<Vec<_>>()
        };
        let walls: Vec<_> = self.key_scans.iter().flat_map(walls_from_here).collect();
        self.key = Some(Key {
            walls: Surfaces::new(&walls),
            place,
        });
        self.last = Some(Last {
            time: points.taken_at(),
            told,
            // The newest key scan is this very one.
            seen: Uncertain::HERE,
        });
    }

    /// Compares the next scans with this one, if the robot is far from the old one or sees other walls.
    fn renew_key(&mut self, points: &ScanPoints, told: Place, found: &Match) {
        let is_far = found.place.position.norm() > self.config.key_distance.get::<meter>();
        if is_far || found.overlap < self.config.smallest_overlap {
            self.add_key(points, told);
        }
    }
}
