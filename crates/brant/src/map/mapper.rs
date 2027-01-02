//! Makes a map and finds the robot on it at the same time.

use strapdown::nalgebra::{Matrix3, Rotation2};
use strapdown::uom::si::angle::{degree, radian};
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length::{centimeter, meter};
use strapdown::{Micros, NavError, PlanarPose};

use crate::map::drift::Drift;
use crate::map::error::check_positive;
use crate::map::graph::Graph;
use crate::map::loops::{LoopSearch, UNKNOWN};
use crate::map::matching::covariance_of;
use crate::map::place::{Place, Uncertain};
use crate::map::record::{Kept, View};
use crate::map::{
    GridConfig, LaserScan, Located, MapError, MapRecord, OccupancyGrid, ScanMotion, ScanOdometry, ScanOdometryConfig,
    ScanPoints,
};

/// The settings of a [`Mapper`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MapperConfig {
    /// How the motion from scan to scan is measured, and where the lidar is on the robot.
    pub odometry: ScanOdometryConfig,
    /// The cells of the map.
    pub grid: GridConfig,
    /// How far the other source of motion is off after a metre, as a standard deviation. After four metres it is twice that. It
    /// counts where the walls don't show how the robot moves.
    pub drift: Length,
    /// How far its heading is off after a metre or a turn of one radian.
    pub heading_drift: Angle,
    /// The robot looks for places where it was before, but not for those that it left less than this way ago.
    pub smallest_loop: Length,
}

impl Default for MapperConfig {
    /// For cells of 5 cm, and for wheels that slip a little.
    fn default() -> Self {
        Self {
            odometry: ScanOdometryConfig::default(),
            grid: GridConfig::default(),
            drift: Length::new::<centimeter>(5.0),
            heading_drift: Angle::new::<degree>(1.5),
            smallest_loop: Length::new::<meter>(10.0),
        }
    }
}

impl MapperConfig {
    /// Whether a map can be made with these settings.
    ///
    /// # Errors
    ///
    /// Returns a [`NavError`] that names the setting that is wrong.
    pub fn check(&self) -> Result<(), NavError> {
        self.grid.check()?;
        check_positive(self.drift.get::<meter>(), "drift")?;
        check_positive(self.heading_drift.get::<radian>(), "heading drift")?;
        check_positive(self.smallest_loop.get::<meter>(), "smallest loop")
    }

    /// The covariance of the other source of motion after this motion.
    pub(super) fn drifted(&self, moved: &Place) -> Matrix3<f64> {
        self.drift().covariance(moved)
    }

    fn drift(&self) -> Drift {
        Drift {
            position: self.drift.get::<meter>(),
            heading: self.heading_drift.get::<radian>(),
        }
    }
}

/// After this way in metres, or this turn in radians, the way of the robot gets a new place.
const NEXT_PLACE: (f64, f64) = (0.5, 0.5);
/// After this way or turn, a scan is kept for the map.
const NEXT_SCAN: (f64, f64) = (0.1, 0.1);
/// A wall this far away, in metres, moves by half a cell with the smallest turn that counts as a correction.
const FAR: f64 = 5.0;
/// The walls hold the robot if a scan shows its motion to these deviations in every direction, in metres and radians. In a building, that is 3 to
/// 5 mm. Between a few boxes in a yard it is 6 to 20 mm, and there the map slips by decimetres.
const HELD: (f64, f64) = (0.006, 0.1);

/// A place that was recognized so many places ago still counts as recognized now.
const JUST_NOW: usize = 3;

/// Makes a map of a building while the robot drives through it for the first time, and finds the robot on that map.
///
/// This is SLAM. From scan to scan it goes on with a [`ScanOdometry`], which drifts slowly. When the robot comes back to where
/// it was before, it recognizes the walls, and spreads the error that has built up over the whole way. So the map changes then.
///
/// A place that only looks like an earlier one must not bend the map. So a match counts only if it is clearly the best one, if
/// the robot can have got there, if several in a row agree, and if nowhere else fits as well. If later ones contradict it, it is taken back.
///
/// # The autopilot sees no jump
///
/// Give the autopilot the other source of motion, and never the pose on the map. It then has axes of its own that drift slowly but
/// never jump. [`from_map`](Self::from_map) says where a place on the map is in those axes.
#[derive(Clone, Debug)]
pub struct Mapper {
    config: MapperConfig,
    odometry: ScanOdometry,
    record: MapRecord,
    /// The number of this drive.
    drive: u32,
    /// Where the robot is as seen from the last place of the graph.
    since: Uncertain,
    /// Where it is as seen from the last scan that was kept.
    since_scan: Place,
    /// Where the other source of motion had it at the last scan.
    there: Place,
    loops: LoopSearch,
    corrections: u32,
    /// Where the places were after the last correction. They are on the map there.
    told: Vec<Place>,
    map: OccupancyGrid,
    /// How many views are on the map already.
    mapped: usize,
    /// Where the robot is, and how far it may have drifted where no walls held it.
    adrift: Uncertain,
    /// The same at each place, without where that was.
    adrift_at: Vec<Matrix3<f64>>,
    /// What the last scan didn't show. `None` if it showed nothing.
    unseen: Option<Matrix3<f64>>,
}

impl Mapper {
    /// `start` is where the robot is on the map to come at its first scan. Without a reason for another, take
    /// `PlanarPose::default()`.
    ///
    /// # Errors
    ///
    /// Returns [`NavError::NonFinite`] or [`NavError::Invalid`] if a number can't be used.
    pub fn new(start: &PlanarPose, config: MapperConfig) -> Result<Self, NavError> {
        let start = Place::new(start);
        if !start.is_finite() {
            return Err(NavError::NonFinite { what: "robot pose" });
        }
        let record = MapRecord {
            graph: Graph::new(start),
            views: Vec::new(),
        };
        Self::on(record, 0, config)
    }

    /// Goes on with a map of an earlier drive. `start` is where the robot is on that map at its first scan, and how sure that is.
    ///
    /// A [`Localizer`](crate::map::Localizer) on the [map of the record](MapRecord::map) finds that out. Once it says where the robot is, give
    /// the scan that it has just had to the new mapper too, as its first one.
    ///
    /// From its first half metre on, the robot recognizes the places of the earlier drives. What it sees now counts more than what
    /// it saw then.
    ///
    /// # Errors
    ///
    /// Returns [`NavError::NonFinite`] or [`NavError::Invalid`] if a number can't be used, such as a covariance of zero.
    pub fn go_on(mut record: MapRecord, start: &Located, config: MapperConfig) -> Result<Self, NavError> {
        let drive = record.last_drive().saturating_add(1);
        record.begin_at(&Uncertain::new(start)?, record.places())?;
        Self::on(record, drive, config)
    }

    /// `record` has the place where the robot starts already, but nothing that it saw there.
    fn on(record: MapRecord, drive: u32, config: MapperConfig) -> Result<Self, NavError> {
        config.check()?;
        Ok(Self {
            config,
            odometry: ScanOdometry::new(config.odometry)?,
            told: record.graph.places().to_vec(),
            adrift: Uncertain {
                place: record.graph.place(record.graph.last()),
                ..Uncertain::HERE
            },
            adrift_at: vec![Matrix3::zeros(); record.graph.places().len()],
            record,
            drive,
            since: Uncertain::HERE,
            since_scan: Place::HERE,
            there: Place::HERE,
            loops: LoopSearch::new(config),
            corrections: 0,
            map: OccupancyGrid::new(config.grid)?,
            mapped: 0,
            // Its first scan is where the map begins.
            unseen: Some(Matrix3::zeros()),
        })
    }

    /// Everything that the map is made of, to save it and [go on](Self::go_on) with it later.
    ///
    /// `None` before the first scan of a new map. After [`go_on`](Self::go_on), it is the earlier record until the first scan comes,
    /// so `Some` doesn't mean that this drive has mapped anything.
    pub fn record(&self) -> Option<MapRecord> {
        let mut record = self.record.clone();
        if self.is_new() {
            record.graph.remove(record.graph.last());
        }
        (!record.views.is_empty()).then_some(record)
    }

    /// Whether it hasn't had a scan yet.
    fn is_new(&self) -> bool {
        self.record.views.len() < self.record.graph.places().len()
    }

    /// Takes the next scan. `pose_at` says where another source of motion has the robot at a time, as for
    /// [`ScanOdometry::step`].
    ///
    /// On an ordinary computer, a scan takes 2 ms on average, and up to 0.1 s where the robot may be back at an earlier place, or 0.25 s
    /// where that may be one of many.
    ///
    /// # Errors
    ///
    /// As for [`ScanOdometry::step`]. Nothing has changed then.
    pub fn step(&mut self, scan: &LaserScan<'_>, pose_at: impl Fn(Micros) -> PlanarPose) -> Result<(), NavError> {
        let points = ScanPoints::straighten(scan, &self.config.odometry.mounting, &pose_at)?;
        let there = Place::new(&pose_at(points.taken_at()));
        let motion = self.odometry.follow(&points, there)?;
        if self.is_new() {
            self.there = there;
            self.see(points);
            return Ok(());
        }
        let moved = self.config.drift().moved(motion.as_ref(), &self.there.to(&there));
        self.drift(motion.as_ref(), &moved);
        self.there = there;
        self.since = self.since.then(&moved);
        self.since_scan = self.since_scan.then(&moved.place);
        if is_beyond(&self.since.place, NEXT_PLACE) {
            self.record.graph.push(&self.since);
            self.since = Uncertain::HERE;
            self.told.push(self.place());
            self.adrift_at.push(self.adrift.covariance);
            self.see(points);
            let newest = self.record.graph.last();
            let end = self.loops.left_before(&self.record, newest);
            if self.loops.look(&mut self.record, newest, end) {
                self.notice_correction();
                self.notice_return();
            }
        } else if is_beyond(&self.since_scan, NEXT_SCAN) {
            self.keep(points);
        }
        Ok(())
    }

    /// Goes on with how far the robot may have drifted. That grows only where the walls don't hold it.
    fn drift(&mut self, motion: Option<&ScanMotion>, moved: &Uncertain) {
        let covariance = if motion.is_some_and(is_held) {
            Matrix3::zeros()
        } else {
            moved.covariance
        };
        self.adrift = self.adrift.then(&Uncertain {
            place: moved.place,
            covariance,
        });
        self.unseen = motion.map(|motion| self.unseen_by(motion));
    }

    /// What the walls don't show of this motion, in the axes of the map. Zero if they hold the robot.
    fn unseen_by(&self, motion: &ScanMotion) -> Matrix3<f64> {
        if is_held(motion) {
            return Matrix3::zeros();
        }
        // `adrift` has just gone to where the robot is now.
        let axes = Rotation2::new(self.adrift.place.heading - motion.moved.heading.get::<radian>()).to_homogeneous();
        axes * motion.covariance * axes.transpose()
    }

    /// Where the robot has recognized an earlier place, it is as sure of where it is as it was there, but for what the walls don't
    /// show: along a single wall, it may still be anywhere.
    fn notice_return(&mut self) {
        let newest = self.record.graph.last();
        let oldest = newest.saturating_sub(JUST_NOW);
        let graph = &self.record.graph;
        let known = graph.believed_loops().filter(|link| link.to >= oldest);
        let known = known.filter_map(|link| {
            let earlier = Uncertain {
                place: graph.place(link.from),
                covariance: *self.adrift_at.get(link.from)?,
            };
            let seen = Uncertain {
                place: link.moved,
                covariance: covariance_of(&link.information, UNKNOWN),
            };
            Some(earlier.then(&seen).covariance)
        });
        let surest = known.fold(self.adrift.covariance, |surest, other| {
            if other.trace() < surest.trace() { other } else { surest }
        });
        self.adrift = Uncertain {
            place: self.place(),
            covariance: surest,
        };
        if let Some(newest) = self.adrift_at.last_mut() {
            *newest = surest;
        }
    }

    /// Takes a scan as the view from the last place of the graph.
    fn see(&mut self, points: ScanPoints) {
        let graph = &self.record.graph;
        let last = graph.last();
        let step = graph.place(last.saturating_sub(1)).to(&graph.place(last));
        let way = self.record.views.last().map_or(0.0, |view| view.way) + step.position.norm();
        self.since_scan = Place::HERE;
        self.record.views.push(View::new(self.drive, way, points));
    }

    fn keep(&mut self, points: ScanPoints) {
        self.since_scan = Place::HERE;
        let seen = self.since.place;
        if let Some(view) = self.record.views.last_mut() {
            view.scans.push(Kept { points, seen });
        }
    }

    /// Counts a correction if a place has moved so far that the map shows it.
    fn notice_correction(&mut self) {
        let largest = self.config.grid.cell.get::<meter>() / 2.0;
        let mut pairs = self.told.iter().zip(self.record.graph.places());
        let has_moved = |(told, now): (&Place, &Place)| {
            let moved = told.to(now);
            moved.position.norm() > largest || moved.heading.abs() > largest / FAR
        };
        if pairs.any(has_moved) {
            self.corrections = self.corrections.saturating_add(1);
            self.told = self.record.graph.places().to_vec();
            self.mapped = 0;
        }
    }

    /// How far the robot may have drifted where no walls held it, such as on open ground: the covariance of north, east and heading, in
    /// metres and radians.
    ///
    /// Zero in a building, where only the small errors of the map are left. The robot goes by the other source of motion alone where
    /// its lidar sees nothing, and by that along a wall which has no end. This stays when it sees walls again, because nobody
    /// knows by how much those are in the wrong place on the map, until the robot recognizes a place where it was before.
    pub const fn adrift(&self) -> Matrix3<f64> {
        self.adrift.covariance
    }

    /// What the last scan didn't show of where the robot is beside the walls around it: a covariance of north, east and heading, in metres
    /// and radians. `None` if it showed nothing at all.
    ///
    /// Zero between walls that hold the robot. Along a corridor, it is large in that direction, and on open ground there is none. What a
    /// scan doesn't show, [`pose`](Self::pose) has from the other source of motion. An estimator that has that source already must not take it
    /// for something new, or it becomes far too sure of itself.
    pub const fn unseen(&self) -> Option<Matrix3<f64>> {
        self.unseen
    }

    /// Where the robot is on the map, at the end of the last scan.
    pub fn pose(&self) -> PlanarPose {
        self.place().pose()
    }

    fn place(&self) -> Place {
        self.record
            .graph
            .place(self.record.graph.last())
            .then(&self.since.place)
    }

    /// Where something is on the map that is at `pose` in the axes of the other source of motion.
    pub fn on_map(&self, pose: &PlanarPose) -> PlanarPose {
        self.place().then(&self.there.to(&Place::new(pose))).pose()
    }

    /// Where something that is at `pose` on the map is in the axes of the other source of motion. An autopilot that steers by those
    /// gets its goals this way. Ask again after each scan, as the answer drifts, and jumps when the map is corrected.
    pub fn from_map(&self, pose: &PlanarPose) -> PlanarPose {
        self.there.then(&self.place().to(&Place::new(pose))).pose()
    }

    /// How often the map was corrected because the robot was back where it had been before. When this changes, everything that was
    /// planned on the map is out of date.
    pub const fn corrections(&self) -> u32 {
        self.corrections
    }

    /// How many times a robot recognized a place, not counting what was taken back. After [`go_on`](Self::go_on), those of the
    /// earlier drives count, too.
    pub fn loops(&self) -> usize {
        self.record.graph.believed()
    }

    /// The way of the robot on the map, with a place about every 50 cm.
    pub fn way(&self) -> impl Iterator<Item = PlanarPose> + '_ {
        self.record.graph.places().iter().map(Place::pose)
    }

    /// The map as it is now. The last half metre is still missing.
    ///
    /// It only adds what is new, except after a correction, when it makes the whole map again.
    ///
    /// # Errors
    ///
    /// Returns [`MapError::TooLarge`] if the map would be larger than [`GridConfig`] allows.
    pub fn map(&mut self) -> Result<&OccupancyGrid, MapError> {
        if self.mapped == 0 {
            self.map = OccupancyGrid::new(self.config.grid)?;
        }
        // The last view still gets new scans.
        let done = self.record.views.len().saturating_sub(1);
        // If a scan doesn't fit on it, the next call makes the whole map again, so that no scan counts twice.
        let mapped = std::mem::replace(&mut self.mapped, 0);
        let new = self.record.views.iter().zip(&self.told).take(done).skip(mapped);
        for (view, place) in new {
            for scan in &view.scans {
                self.map.add(&scan.points, &place.then(&scan.seen).pose())?;
            }
        }
        self.mapped = done;
        Ok(&self.map)
    }
}

/// Whether the walls show in every direction how the robot moved.
fn is_held(motion: &ScanMotion) -> bool {
    let (position, heading) = HELD;
    let covariance = &motion.covariance;
    // The larger of the two is never more than their sum.
    covariance.m11 + covariance.m22 < position * position && covariance.m33 < heading * heading
}

fn is_beyond(moved: &Place, (way, turn): (f64, f64)) -> bool {
    moved.position.norm() > way || moved.heading.abs() > turn
}

#[cfg(test)]
mod tests {
    use super::{Mapper, MapperConfig};
    use crate::map::graph::Link;
    use crate::map::loops::walls_around;
    use crate::map::matching::{WallsFrom, match_points};
    use crate::map::place::{Place, Uncertain};
    use crate::map::points::ScanPoints;
    use crate::map::surfaces::{Surfaces, surfaces_of};
    use crate::map::{GridConfig, LaserScan, MapError};
    use strapdown::nalgebra::{Matrix3, Vector2, Vector3};
    use strapdown::uom::si::angle::degree;
    use strapdown::uom::si::f64::{Angle, Length};
    use strapdown::uom::si::length::meter;
    use strapdown::{Micros, PlanarPose};

    /// A mapper that has gone north through a square room of 40 m, with a scan every 80 cm.
    fn gone(count: u32, config: MapperConfig) -> Mapper {
        let mut mapper = Mapper::new(&PlanarPose::default(), config).unwrap();
        for step in 0..count {
            let north = 0.8 * f64::from(step);
            let ranges: Vec<_> = (0..360_u32)
                .map(|beam| {
                    let (east_part, north_part) = f64::from(beam).to_radians().sin_cos();
                    let ahead = (20.0_f64.copysign(north_part) - north) / north_part;
                    Some(Length::new::<meter>(ahead.min(20.0 / east_part.abs())))
                })
                .collect();
            let time = Micros(u64::from(step) * 1_000_000);
            let scan = LaserScan {
                started_at: time,
                duration: Micros(100_000),
                first_angle: Angle::new::<degree>(0.0),
                angle_step: Angle::new::<degree>(1.0),
                smallest_range: Length::new::<meter>(0.1),
                largest_range: Length::new::<meter>(50.0),
                ranges: &ranges,
            };
            let place = Place {
                position: Vector2::new(north, 0.0),
                heading: 0.0,
            };
            mapper.step(&scan, |_| place.pose()).unwrap();
        }
        mapper
    }

    /// If it could, it would find itself exactly where it believes to be, and never see that it drifts.
    #[test]
    fn a_place_is_not_compared_with_itself() {
        let config = MapperConfig {
            smallest_loop: Length::new::<meter>(1.0),
            ..MapperConfig::default()
        };
        let mapper = gone(6, config);
        let newest = mapper.record.graph.last();
        assert_eq!((newest, mapper.loops.left_before(&mapper.record, newest)), (5, 4));
        let walls = |places: std::ops::Range<usize>| -> usize {
            mapper.record.views[places].iter().map(|view| view.walls.len()).sum()
        };
        assert_eq!(walls_around(&mapper.record, 3, 4).len(), walls(0..4));
        assert_eq!(walls_around(&mapper.record, 3, 6).len(), walls(0..6));
    }

    /// The variances of north and east that a robot has after it drifted by 20 m, and then recognized an earlier place by these `points`.
    fn left_after_return(points: &[Vector2<f64>]) -> (f64, f64) {
        let lidar = Vector2::zeros();
        let scan = ScanPoints::from_parts(Micros(0), lidar, points.to_vec());
        let walls = Surfaces::new(&surfaces_of(&scan));
        let found = match_points(points, &walls, WallsFrom::Earlier { lidar }, Place::HERE).unwrap();
        let mut mapper = Mapper::new(&PlanarPose::default(), MapperConfig::default()).unwrap();
        mapper.adrift.covariance = Matrix3::from_diagonal(&Vector3::new(400.0, 400.0, 0.01));
        mapper.record.graph.push(&mapper.adrift);
        mapper.adrift_at.push(mapper.adrift.covariance);
        mapper.record.graph.close(Link {
            from: 0,
            to: 1,
            moved: found.place,
            information: found.information,
        });
        mapper.notice_return();
        let Uncertain { covariance, .. } = mapper.adrift;
        (covariance.m11, covariance.m22)
    }

    #[test]
    fn a_single_wall_does_not_say_how_far_along_it_the_robot_is() {
        let steps = || (-40..40).map(|step| f64::from(step) * 0.05);
        let mut points: Vec<_> = steps().map(|north| Vector2::new(north, 2.0)).collect();
        let (along, across) = left_after_return(&points);
        assert!(along > 50.0 && across < 0.01, "{along} and {across} m²");
        points.extend(steps().map(|east| Vector2::new(2.0, east)));
        let (north, east) = left_after_return(&points);
        assert!(north < 0.01 && east < 0.01, "{north} and {east} m²");
    }

    #[test]
    fn a_map_that_grows_too_large_counts_no_scan_twice() {
        let config = MapperConfig {
            grid: GridConfig {
                most_cells: 100,
                ..GridConfig::default()
            },
            ..MapperConfig::default()
        };
        let mut mapper = gone(4, config);
        mapper.mapped = 1;
        assert!(matches!(mapper.map(), Err(MapError::TooLarge { .. })));
        assert_eq!(mapper.mapped, 0);
    }
}
