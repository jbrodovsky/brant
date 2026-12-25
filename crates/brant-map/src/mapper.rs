//! Makes a map and finds the robot on it at the same time.

use strapdown::nalgebra::{Matrix3, Vector2, Vector3};
use strapdown::uom::si::angle::{degree, radian};
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length::{centimeter, meter};
use strapdown::{Micros, NavError, PlanarPose};

use crate::error::check_positive;
use crate::graph::{Graph, Link};
use crate::matching::{FEWEST, covariance_of, match_points};
use crate::place::{Place, Uncertain, wrapped};
use crate::search::{Field, Region};
use crate::surfaces::{Surface, Surfaces, surfaces_of};
use crate::{GridConfig, LaserScan, MapError, OccupancyGrid, ScanMotion, ScanOdometry, ScanOdometryConfig, ScanPoints};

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
    fn check(&self) -> Result<(), NavError> {
        self.grid.check()?;
        check_positive(self.drift.get::<meter>(), "drift")?;
        check_positive(self.heading_drift.get::<radian>(), "heading drift")?;
        check_positive(self.smallest_loop.get::<meter>(), "smallest loop")
    }

    /// The covariance of the other source of motion after this motion.
    fn drifted(&self, moved: &Place) -> Matrix3<f64> {
        // Even a robot that stands still may tremble by a tenth of a millimetre.
        let way = moved.position.norm() + 1e-6;
        let position = self.drift.get::<meter>();
        let heading = self.heading_drift.get::<radian>();
        Matrix3::from_diagonal(&Vector3::new(
            position * position * way,
            position * position * way,
            heading * heading * (way + moved.heading.abs()),
        ))
    }
}

/// After this way in metres, or this turn in radians, the way of the robot gets a new place.
const NEXT_PLACE: (f64, f64) = (0.5, 0.5);
/// After this way or turn, a scan is kept for the map.
const NEXT_SCAN: (f64, f64) = (0.1, 0.1);
/// A place where the robot was before is looked for within this many metres, and farther if the robot isn't sure where it is.
const NEAR: f64 = 2.0;
/// How many places before and after that one its walls are taken from.
const AROUND: usize = 4;
/// At most so many places are tried for each new one.
const MOST_TRIED: usize = 2;
/// A scan has to fit this well to those walls, and a second place where it fits has to be this much worse.
const LEAST_SCORE: f64 = 0.55;
const CLEARLY: f64 = 0.85;
/// This part of its points has to be on them.
const LEAST_OVERLAP: f64 = 0.65;
/// Nothing that is farther from a place than this counts there, in metres. So the field in which it is looked for stays small.
const FARTHEST: f64 = 40.0;
/// And however unsure the robot is, it isn't looked for farther away than this.
const MOST_REACH: f64 = 10.0;
/// The side of the cells in which it is looked for, in metres.
const CELL: f64 = 0.05;
/// How far off a found place may be, as the square of standard deviations. One in a thousand is off by more.
const TOO_FAR: f64 = 16.3;
/// So many places in a row have to agree that the robot was there before.
const AGREED: usize = 3;
/// Only the last so many places count for that.
const IN_A_ROW: usize = 8;
/// A wall this far away, in metres, moves by half a cell with the smallest turn that counts as a correction.
const FAR: f64 = 5.0;
/// The deviations of a found place that no scan shows: 1 cm, and a quarter of a degree.
const HIDDEN: (f64, f64) = (0.01, 0.005);
/// The deviation in a direction of which the walls say nothing, in metres and radians.
const UNKNOWN: f64 = 10.0;

/// A scan, and where the robot was as seen from the place that it belongs to.
#[derive(Clone, Debug, PartialEq)]
struct Kept {
    points: ScanPoints,
    seen: Place,
}

/// What the robot saw at one place of its way.
#[derive(Clone, Debug, PartialEq)]
struct View {
    /// How far the robot had gone, in metres.
    way: f64,
    walls: Vec<Surface>,
    /// The points of the first scan, from the place itself.
    points: Vec<Vector2<f64>>,
    scans: Vec<Kept>,
}

/// Makes a map of a building while the robot drives through it for the first time, and finds the robot on that map.
///
/// This is SLAM. From scan to scan it goes on with a [`ScanOdometry`], which drifts slowly. When the robot comes back to where
/// it was before, it recognizes the walls, and spreads the error that has built up over the whole way. So the map changes then.
///
/// A place that only looks like an earlier one must not bend the map. So a match counts only if it is clearly the best one, if
/// the robot can have got there, and if several in a row agree. If later ones contradict it, it is taken back.
///
/// # The autopilot sees no jump
///
/// Give the autopilot the other source of motion, and never the pose on the map. It then has axes of its own that drift slowly but
/// never jump. [`from_map`](Self::from_map) says where a place on the map is in those axes.
#[derive(Clone, Debug)]
pub struct Mapper {
    config: MapperConfig,
    odometry: ScanOdometry,
    graph: Graph,
    views: Vec<View>,
    /// Where the robot is as seen from the last place of the graph.
    since: Uncertain,
    /// Where it is as seen from the last scan that was kept.
    since_scan: Place,
    /// Where the other source of motion had it at the last scan.
    there: Place,
    /// Places that look like earlier ones, until enough agree.
    candidates: Vec<Link>,
    corrections: u32,
    /// Where the places were after the last correction. They are on the map there.
    told: Vec<Place>,
    map: OccupancyGrid,
    /// How many views are on the map already.
    mapped: usize,
}

impl Mapper {
    /// `start` is where the robot is on the map to come at its first scan. Without a reason for another, take
    /// `PlanarPose::default()`.
    ///
    /// # Errors
    ///
    /// Returns [`NavError::NonFinite`] or [`NavError::Invalid`] if a number can't be used.
    pub fn new(start: &PlanarPose, config: MapperConfig) -> Result<Self, NavError> {
        config.check()?;
        let start = Place::new(start);
        if !start.is_finite() {
            return Err(NavError::NonFinite { what: "robot pose" });
        }
        Ok(Self {
            config,
            odometry: ScanOdometry::new(config.odometry)?,
            graph: Graph::new(start),
            views: Vec::new(),
            since: Uncertain::HERE,
            since_scan: Place::HERE,
            there: Place::HERE,
            candidates: Vec::new(),
            corrections: 0,
            told: vec![start],
            map: OccupancyGrid::new(config.grid)?,
            mapped: 0,
        })
    }

    /// Takes the next scan. `pose_at` says where another source of motion has the robot at a time, as for
    /// [`ScanOdometry::step`].
    ///
    /// On an ordinary computer, a scan takes 2 ms on average, and up to 0.1 s where the robot may be back at an earlier place.
    ///
    /// # Errors
    ///
    /// As for [`ScanOdometry::step`]. Nothing has changed then.
    pub fn step(&mut self, scan: &LaserScan<'_>, pose_at: impl Fn(Micros) -> PlanarPose) -> Result<(), NavError> {
        let points = ScanPoints::straighten(scan, &self.config.odometry.mounting, &pose_at)?;
        let there = Place::new(&pose_at(points.taken_at()));
        let motion = self.odometry.follow(&points, there)?;
        if self.views.is_empty() {
            self.there = there;
            self.see(points);
            return Ok(());
        }
        let moved = self.moved(motion.as_ref(), &self.there.to(&there));
        self.there = there;
        self.since = self.since.then(&moved);
        self.since_scan = self.since_scan.then(&moved.place);
        if is_beyond(&self.since.place, NEXT_PLACE) {
            self.graph.push(&self.since);
            self.since = Uncertain::HERE;
            self.told.push(self.place());
            self.see(points);
            self.look_for_loops();
        } else if is_beyond(&self.since_scan, NEXT_SCAN) {
            self.keep(points);
        }
        Ok(())
    }

    /// How the robot moved, by the scans and by the other source.
    fn moved(&self, motion: Option<&ScanMotion>, told: &Place) -> Uncertain {
        let drifted = self.config.drifted(told);
        let Some(motion) = motion else {
            return Uncertain {
                place: *told,
                covariance: drifted,
            };
        };
        // The scans were laid on the walls from where the other source had the robot, and stayed there in a direction of which
        // the walls say nothing.
        let sum = (motion.covariance + drifted).try_inverse().unwrap_or_default();
        let covariance = motion.covariance * sum * drifted;
        Uncertain {
            place: Place::new(&motion.moved),
            covariance: (covariance + covariance.transpose()) / 2.0,
        }
    }

    /// Takes a scan as the view from the last place of the graph.
    fn see(&mut self, points: ScanPoints) {
        let last = self.graph.last();
        let step = self.graph.place(last.saturating_sub(1)).to(&self.graph.place(last));
        self.views.push(View {
            way: self.views.last().map_or(0.0, |view| view.way) + step.position.norm(),
            walls: surfaces_of(points.points()),
            points: points.points().to_vec(),
            scans: Vec::new(),
        });
        self.keep(points);
    }

    fn keep(&mut self, points: ScanPoints) {
        self.since_scan = Place::HERE;
        let seen = self.since.place;
        if let Some(view) = self.views.last_mut() {
            view.scans.push(Kept { points, seen });
        }
    }

    /// Compares the newest place with earlier ones that may be near.
    fn look_for_loops(&mut self) {
        let newest = self.graph.last();
        for (at, seen) in self.near(newest) {
            self.candidates.extend(self.compare(at, newest, &seen));
        }
        let oldest = newest.saturating_sub(IN_A_ROW);
        self.candidates.retain(|candidate| candidate.to >= oldest);
        self.close_loops();
    }

    /// The earlier places that the robot may be near, the nearest first, each with how the newest lies as seen from it.
    fn near(&self, newest: usize) -> Vec<(usize, Uncertain)> {
        let Some(now) = self.views.get(newest) else {
            return Vec::new();
        };
        if now.points.len() < FEWEST {
            return Vec::new();
        }
        let count = self.left_before(newest);
        if count == 0 {
            return Vec::new();
        }
        let mut near: Vec<_> = self
            .graph
            .seen_from(newest)
            .into_iter()
            .take(count)
            .enumerate()
            .filter_map(|(at, seen)| Some((at, seen?)))
            .filter(|(_, seen)| seen.place.position.norm() < NEAR + 2.0 * deviation(seen))
            .collect();
        near.sort_by(|(_, one), (_, other)| one.place.position.norm().total_cmp(&other.place.position.norm()));
        let mut tried: Vec<(usize, Uncertain)> = Vec::new();
        for (at, seen) in near {
            if tried.len() < MOST_TRIED && tried.iter().all(|(other, _)| at.abs_diff(*other) > AROUND) {
                tried.push((at, seen.back()));
            }
        }
        tried
    }

    /// How many places the robot had left long enough ago when it came to this one that they count as earlier ones.
    fn left_before(&self, newest: usize) -> usize {
        let smallest_loop = self.config.smallest_loop.get::<meter>();
        let now = self.views.get(newest).map_or(0.0, |view| view.way);
        let earlier = self.views.iter().take_while(|view| now - view.way > smallest_loop);
        earlier.count()
    }

    /// Looks for the newest place near an earlier one.
    fn compare(&self, at: usize, newest: usize, seen: &Uncertain) -> Option<Link> {
        let is_near = |point: &Vector2<f64>| point.norm() < FARTHEST;
        let mut points = self.views.get(newest)?.points.clone();
        points.retain(is_near);
        let mut walls = self.walls_around(at, self.left_before(newest));
        walls.retain(|wall| is_near(&wall.point));
        let ends: Vec<_> = walls.iter().map(|wall| wall.point).collect();
        let reach = (3.0 * deviation(seen) + 0.2).min(MOST_REACH);
        let region = Region {
            middle: seen.place,
            reach: Vector2::repeat(reach),
            turn: (3.0 * libm::sqrt(seen.covariance.m33) + 0.05).min(std::f64::consts::PI),
        };
        let fits = Field::new(&ends, CELL)?.search(&points, &region, LEAST_SCORE, CLEARLY, 2);
        // If there are two, nobody knows which one it is.
        let [fit] = fits.as_slice() else { return None };
        let found = match_points(&points, &Surfaces::new(&walls), fit.place)?;
        let (position, heading) = HIDDEN;
        let hidden = Vector3::new(position * position, position * position, heading * heading);
        let link = Link {
            from: at,
            to: newest,
            moved: found.place,
            information: less_sure(&found.information, &Matrix3::from_diagonal(&hidden)),
        };
        (found.overlap >= LEAST_OVERLAP && is_possible(&link, seen)).then_some(link)
    }

    /// The walls that were seen around an earlier place, as seen from there. Only the places before `end` count. With a later
    /// one, the robot would recognize the walls that it has just seen, where it believes them to be.
    fn walls_around(&self, at: usize, end: usize) -> Vec<Surface> {
        let here = self.graph.place(at);
        let first = at.saturating_sub(AROUND);
        let after = at.saturating_add(AROUND).saturating_add(1).min(end);
        let views = self.views.iter().zip(self.graph.places());
        views
            .take(after)
            .skip(first)
            .flat_map(|(view, place)| {
                let seen = here.to(place);
                view.walls.iter().map(move |wall| wall.seen_from(&seen))
            })
            .collect()
    }

    /// Closes the loops of all candidates of which enough agree.
    fn close_loops(&mut self) {
        let agrees = |one: &Link, other: &Link| one.to == other.to || self.agree(one, other);
        let agreed: Vec<_> = self
            .candidates
            .iter()
            .filter(|one| {
                let mut places: Vec<_> = self
                    .candidates
                    .iter()
                    .filter(|other| agrees(one, other))
                    .map(|other| other.to)
                    .collect();
                places.dedup();
                places.len() >= AGREED
            })
            .copied()
            .collect();
        if agreed.is_empty() {
            return;
        }
        let is_new = agreed.iter().any(|link| !self.graph.has(link));
        if !is_new {
            return;
        }
        for link in agreed {
            self.graph.close(link);
        }
        self.graph.settle();
        self.notice_correction();
    }

    /// Counts a correction if a place has moved so far that the map shows it.
    fn notice_correction(&mut self) {
        let largest = self.config.grid.cell.get::<meter>() / 2.0;
        let mut pairs = self.told.iter().zip(self.graph.places());
        let has_moved = |(told, now): (&Place, &Place)| {
            let moved = told.to(now);
            moved.position.norm() > largest || moved.heading.abs() > largest / FAR
        };
        if pairs.any(has_moved) {
            self.corrections = self.corrections.saturating_add(1);
            self.told = self.graph.places().to_vec();
            self.mapped = 0;
        }
    }

    /// Whether two candidates say the same about where the robot is.
    fn agree(&self, one: &Link, other: &Link) -> bool {
        let place = |at| self.graph.place(at);
        // From the earlier place of the other to its newest, but by way of the one.
        let there = place(other.from).to(&place(one.from));
        let onwards = place(one.to).to(&place(other.to));
        let seen = Uncertain {
            place: there,
            covariance: self.config.drifted(&there),
        };
        let seen = seen.then(&Uncertain {
            place: one.moved,
            covariance: covariance_of(&one.information, UNKNOWN),
        });
        let seen = seen.then(&Uncertain {
            place: onwards,
            covariance: self.config.drifted(&onwards),
        });
        is_possible(other, &seen)
    }

    /// Where the robot is on the map, at the end of the last scan.
    pub fn pose(&self) -> PlanarPose {
        self.place().pose()
    }

    fn place(&self) -> Place {
        self.graph.place(self.graph.last()).then(&self.since.place)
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

    /// How many times the robot recognized a place, not counting what was taken back.
    pub fn loops(&self) -> usize {
        self.graph.believed()
    }

    /// The way of the robot on the map, with a place about every 50 cm.
    pub fn way(&self) -> impl Iterator<Item = PlanarPose> + '_ {
        self.graph.places().iter().map(Place::pose)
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
        let done = self.views.len().saturating_sub(1);
        // If a scan doesn't fit on it, the next call makes the whole map again, so that no scan counts twice.
        let mapped = std::mem::replace(&mut self.mapped, 0);
        let new = self.views.iter().zip(&self.told).take(done).skip(mapped);
        for (view, place) in new {
            for scan in &view.scans {
                self.map.add(&scan.points, &place.then(&scan.seen).pose())?;
            }
        }
        self.mapped = done;
        Ok(&self.map)
    }
}

fn is_beyond(moved: &Place, (way, turn): (f64, f64)) -> bool {
    moved.position.norm() > way || moved.heading.abs() > turn
}

/// The larger of the standard deviations of a position, or a little more.
fn deviation(seen: &Uncertain) -> f64 {
    libm::sqrt(seen.covariance.m11 + seen.covariance.m22)
}

/// The information that is left if something else is uncertain too. A direction of which nothing is known stays so.
fn less_sure(information: &Matrix3<f64>, covariance: &Matrix3<f64>) -> Matrix3<f64> {
    let rest = (Matrix3::identity() + covariance * information).try_inverse();
    let left = information * rest.unwrap_or_default();
    (left + left.transpose()) / 2.0
}

/// Whether a link can be true if the same place is thought to be there.
fn is_possible(link: &Link, seen: &Uncertain) -> bool {
    let off = link.moved.position - seen.place.position;
    let off = Vector3::new(off.x, off.y, wrapped(link.moved.heading - seen.place.heading));
    off.dot(&(less_sure(&link.information, &seen.covariance) * off)) < TOO_FAR
}

#[cfg(test)]
mod tests {
    use super::{Mapper, MapperConfig};
    use crate::place::Place;
    use crate::{GridConfig, LaserScan, MapError};
    use strapdown::nalgebra::Vector2;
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
        let newest = mapper.graph.last();
        assert_eq!((newest, mapper.left_before(newest)), (5, 4));
        let walls = |places: std::ops::Range<usize>| -> usize {
            mapper.views[places].iter().map(|view| view.walls.len()).sum()
        };
        assert_eq!(mapper.walls_around(3, 4).len(), walls(0..4));
        assert_eq!(mapper.walls_around(3, 6).len(), walls(0..6));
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
