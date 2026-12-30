//! Everything that a map was made of, so that mapping can go on from it another day.

use strapdown::nalgebra::{Vector2, try_convert};
use strapdown::{NavError, PlanarPose};

use crate::graph::{Graph, Link};
use crate::loops::{AGREED, LoopSearch};
use crate::place::{Place, Uncertain};
use crate::surfaces::{Surface, surfaces_of};
use crate::{GridConfig, Located, MapError, MapperConfig, OccupancyGrid, ScanPoints};

/// A place is seen anew if the robot was this near to it again, in metres.
const SAME_PLACE: f64 = 0.5;
/// That has to be this sure, as a standard deviation in metres.
const SURE: f64 = 0.3;
/// On one drive, it has to be this many metres of way later.
const LATER: f64 = 10.0;
/// Something moved if this many points of a scan are where the other looked through, by at least this many metres.
const MOVED: usize = 4;
const THROUGH: f64 = 0.15;
/// All around has so many directions. This part of what one view shows has to be in directions in which another shows something, too.
const DIRECTIONS: usize = 120;
const LEAST_COVERED: f64 = 0.9;
/// A scan, and where the robot was as seen from the place that it belongs to.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Kept {
    pub(crate) points: ScanPoints,
    pub(crate) seen: Place,
}

/// What the robot saw at one place of its way.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct View {
    /// The number of the drive. Each drive that goes on with a map has the next one.
    pub(crate) drive: u32,
    /// How far the robot had gone, in metres.
    pub(crate) way: f64,
    /// The walls of the first scan, from the place itself.
    pub(crate) walls: Vec<Surface>,
    /// Never empty.
    pub(crate) scans: Vec<Kept>,
}

/// Which of two views from nearly the same spot isn't needed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Double {
    Earlier,
    Later,
    /// Each shows something that the other doesn't.
    Neither,
}

impl View {
    /// From the scan that was taken at the place itself.
    pub(crate) fn new(drive: u32, way: f64, points: ScanPoints) -> Self {
        Self {
            drive,
            way,
            walls: surfaces_of(points.points()),
            scans: vec![Kept {
                points,
                seen: Place::HERE,
            }],
        }
    }

    /// The points of the first scan, from the place itself.
    pub(crate) fn points(&self) -> &[Vector2<f64>] {
        self.scans.first().map_or(&[], |scan| scan.points.points())
    }

    /// Compares this view with an earlier one. This one is from `there`, as seen from the earlier.
    fn double(&self, earlier: &Self, there: &Place) -> Double {
        let back = there.to(&Place::HERE);
        let (now, before) = (Around::new(self.points()), Around::new(earlier.points()));
        let old_from_here: Vec<_> = earlier.points().iter().map(|point| back.out_of(*point)).collect();
        let new_from_there: Vec<_> = self.points().iter().map(|point| there.out_of(*point)).collect();
        let has_moved = now.count_through(&old_from_here) >= MOVED || before.count_through(&new_from_there) >= MOVED;
        if !has_moved && before.covers(&new_from_there) {
            Double::Later
        } else if now.covers(&old_from_here) {
            Double::Earlier
        } else {
            Double::Neither
        }
    }
}

/// How far a scan saw in each direction, in metres: the nearest point there. Infinite where it saw nothing.
struct Around([f64; DIRECTIONS]);

impl Around {
    fn new(points: &[Vector2<f64>]) -> Self {
        let mut around = [f64::INFINITY; DIRECTIONS];
        for point in points {
            if let Some(nearest) = around.get_mut(direction(point)) {
                *nearest = nearest.min(point.norm());
            }
        }
        Self(around)
    }

    fn nearest(&self, direction: usize) -> f64 {
        let nearest = direction.checked_rem(DIRECTIONS).and_then(|at| self.0.get(at));
        nearest.copied().unwrap_or(f64::INFINITY)
    }

    /// Whether it saw something in nearly all directions in which these points are.
    fn covers(&self, points: &[Vector2<f64>]) -> bool {
        let is_shown = |point: &&Vector2<f64>| self.nearest(direction(point)).is_finite();
        points.iter().filter(is_shown).count() as f64 >= LEAST_COVERED * points.len() as f64
    }

    /// How many of these points it looked through, so that nothing can have been there.
    fn count_through(&self, points: &[Vector2<f64>]) -> usize {
        let is_through = |point: &&Vector2<f64>| {
            let here = direction(point).saturating_add(DIRECTIONS);
            let beside = [here.saturating_sub(1), here, here.saturating_add(1)];
            let nearest = beside.map(|direction| self.nearest(direction));
            nearest
                .iter()
                .all(|far| far.is_finite() && *far > point.norm() + THROUGH)
        };
        points.iter().filter(is_through).count()
    }
}

/// The number of the direction in which a point is.
fn direction(point: &Vector2<f64>) -> usize {
    let part = libm::atan2(point.y, point.x) / std::f64::consts::TAU + 0.5;
    let number = try_convert::<f64, u32>(libm::floor(part * DIRECTIONS as f64));
    let number = number.and_then(|number| usize::try_from(number).ok());
    number.and_then(|number| number.checked_rem(DIRECTIONS)).unwrap_or(0)
}

/// A map with everything that it was made of: the places where the robot was, how they are linked, and what it saw there.
///
/// An [`OccupancyGrid`] is only a picture, which can't be corrected any more. With the record, a [`Mapper`](crate::Mapper) can
/// [go on](crate::Mapper::go_on) on another day, and recognize the places of the days before.
///
/// # It stays small
///
/// Without [`thin`](Self::thin), each drive makes it larger. Call that after a drive, before you save it.
///
/// # Examples
///
/// ```no_run
/// use brant_map::{GridConfig, MapRecord};
///
/// # fn main() -> Result<(), brant_map::MapError> {
/// let record = MapRecord::load("office.record")?;
/// // As a picture, to find the robot on it or to plan its way.
/// let map = record.map(GridConfig::default())?;
/// # Ok(())
/// # }
/// ```
#[derive(Clone, Debug, PartialEq)]
pub struct MapRecord {
    pub(crate) graph: Graph,
    /// One for each place of the graph.
    pub(crate) views: Vec<View>,
}

impl MapRecord {
    /// How many places it has, which are about 50 cm apart.
    pub const fn places(&self) -> usize {
        self.views.len()
    }

    /// How many scans it has. They are most of what it needs of memory.
    pub fn scans(&self) -> usize {
        self.views.iter().map(|view| view.scans.len()).sum()
    }

    /// The places where the robot was, on the map.
    pub fn way(&self) -> impl Iterator<Item = PlanarPose> + '_ {
        self.graph.places().iter().map(Place::pose)
    }

    /// The map. Newer scans count more, so what has gone fades from it.
    ///
    /// # Errors
    ///
    /// Returns [`MapError::Number`] if a number of `config` can't be used, and [`MapError::TooLarge`] if the map would be larger
    /// than it allows.
    pub fn map(&self, config: GridConfig) -> Result<OccupancyGrid, MapError> {
        let mut map = OccupancyGrid::new(config)?;
        for (scan, place) in self.placed_scans() {
            map.add(scan, &place.pose())?;
        }
        Ok(map)
    }

    /// Every scan, and where the robot was then.
    fn placed_scans(&self) -> impl Iterator<Item = (&ScanPoints, Place)> {
        let views = self.views.iter().zip(self.graph.places());
        views.flat_map(|(view, place)| {
            let scans = view.scans.iter();
            scans.map(move |scan| (&scan.points, place.then(&scan.seen)))
        })
    }

    /// How many places the robot had left on an earlier drive, or more than this many metres of way ago, when it came to this one.
    pub(crate) fn left_before(&self, newest: usize, way: f64) -> usize {
        let Some(now) = self.views.get(newest) else { return 0 };
        let is_earlier = |view: &&View| view.drive < now.drive || now.way - view.way > way;
        self.views.iter().take_while(is_earlier).count()
    }

    /// Forgets what is double: places where the robot has been again later. If something has moved there, the later view stays, and
    /// otherwise the earlier one. So a shelf that has been moved is no longer where it was, and the record grows with the building and
    /// not with the way driven.
    ///
    /// Where the robot hasn't been again, everything stays. It takes a moment for a large building, so call it when a drive is over.
    pub fn thin(&mut self) {
        let mut is_kept = vec![true; self.views.len()];
        for newest in 1..self.views.len() {
            let again = self.seen_again(newest, &is_kept);
            // What replaces an older view has to stay itself.
            let has_replaced = again.iter().any(|(_, double)| *double == Double::Earlier);
            for (old, double) in again {
                let gone = match double {
                    Double::Earlier => old,
                    Double::Later if !has_replaced => newest,
                    Double::Later | Double::Neither => continue,
                };
                if let Some(is_kept) = is_kept.get_mut(gone) {
                    *is_kept = false;
                }
            }
        }
        for (at, is_kept) in is_kept.iter().enumerate().rev() {
            if !is_kept {
                self.graph.remove(at);
                self.views.remove(at);
            }
        }
        self.graph.drop_doubles();
        self.graph.settle();
    }

    /// The earlier places that are left and that the robot was at again with this one, and which of the two is double.
    fn seen_again(&self, newest: usize, is_kept: &[bool]) -> Vec<(usize, Double)> {
        let here = self.graph.place(newest);
        let Some(view) = self.views.get(newest) else {
            return Vec::new();
        };
        let earlier = self.views.iter().zip(self.graph.places()).zip(is_kept);
        let near: Vec<_> = earlier
            .take(self.left_before(newest, LATER))
            .enumerate()
            .filter(|(_, ((_, place), is_kept))| **is_kept && (place.position - here.position).norm() < SAME_PLACE)
            .map(|(at, ((old, place), _))| (at, old, place.to(&here)))
            .collect();
        if near.is_empty() {
            return Vec::new();
        }
        let seen = self.graph.seen_from(newest);
        let is_sure = |at: usize| {
            seen.get(at)
                .copied()
                .flatten()
                .is_some_and(|seen| seen.deviation() < SURE)
        };
        let sure = near.into_iter().filter(|(at, ..)| is_sure(*at));
        sure.map(|(at, old, there)| (at, view.double(old, &there))).collect()
    }

    /// Adds a place that lies there on the map, and links it to the nearest one before `end`.
    pub(crate) fn begin_at(&mut self, at: &Uncertain, end: usize) -> Result<(), NavError> {
        let nearest = self.nearest(at.place.position, end);
        let from = self.graph.place(nearest);
        self.graph.push_from(nearest, &at.on_map_from(&from))
    }

    /// The nearest place before `end`.
    fn nearest(&self, point: Vector2<f64>, end: usize) -> usize {
        let places = self.graph.places().iter().take(end);
        let far = places.map(|place| (place.position - point).norm());
        let nearest = far.enumerate().min_by(|(_, one), (_, other)| one.total_cmp(other));
        nearest.map_or(0, |(at, _)| at)
    }

    /// Joins another map of the same building to this one. This one stays where it is, and the other is laid on it.
    ///
    /// `origin` is about where the origin of the other map is on this one, and how sure that is. Look at the pictures of both maps to
    /// find out. A few metres and degrees off will do, unless the building looks alike in many places. Both robots must have
    /// been at the same places for some metres, as only those tell how the maps lie on each other.
    ///
    /// Where the two contradict each other, the map shows what the `other` saw. So take the older one for `self`.
    ///
    /// # Errors
    ///
    /// Returns [`MapError::Apart`] if they aren't recognized to be of the same place, and [`MapError::Number`] if a number of
    /// `origin` or of `config` can't be used. Nothing has changed then.
    pub fn join(&mut self, other: &Self, origin: &Located, config: &MapperConfig) -> Result<(), MapError> {
        config.check()?;
        let (at, seen) = other.seen_with(&Uncertain::new(origin)?, self);
        let mut joined = self.clone();
        let count = joined.places();
        joined.append(other, at, &seen)?;
        let mut search = LoopSearch::new(*config);
        for newest in count..joined.places() {
            search.look(&mut joined, newest, count);
        }
        if joined.graph.believed_across(count) < AGREED {
            return Err(MapError::Apart);
        }
        *self = joined;
        Ok(())
    }

    /// The place of this map that is nearest to one of the older map, and where it is there if this map's origin is at `origin`.
    fn seen_with(&self, origin: &Uncertain, older: &Self) -> (usize, Uncertain) {
        let on_older = |place: &Place| origin.place.then(place);
        let far = |place: &Place| {
            let point = on_older(place).position;
            (older.graph.place(older.nearest(point, older.places())).position - point).norm()
        };
        let places = self.graph.places().iter().map(far).enumerate();
        let nearest = places.min_by(|(_, one), (_, other)| one.total_cmp(other));
        let at = nearest.map_or(0, |(at, _)| at);
        let seen = Uncertain {
            place: self.graph.place(at),
            ..Uncertain::HERE
        };
        (at, origin.then(&seen))
    }

    /// Adds the places of another map, of which the one with the number `at` is there on this one.
    fn append(&mut self, other: &Self, at: usize, seen: &Uncertain) -> Result<(), NavError> {
        let count = self.places();
        let nearest = self.nearest(seen.place.position, count);
        let step = seen.on_map_from(&self.graph.place(nearest));
        self.graph.append(&other.graph, nearest, at, &step)?;
        let (drives, way) = self
            .views
            .last()
            .map_or((0, 0.0), |view| (view.drive.saturating_add(1), view.way));
        self.views.extend(other.views.iter().map(|view| View {
            drive: view.drive.saturating_add(drives),
            way: view.way + way,
            ..view.clone()
        }));
        Ok(())
    }

    /// Puts a record together from what a file says, or says what is wrong with it.
    pub(crate) fn from_parts(
        places: Vec<Place>,
        way: Vec<Link>,
        loops: Vec<Link>,
        views: Vec<View>,
    ) -> Result<Self, &'static str> {
        let is_later = |pair: &[View]| match pair {
            [one, next] => one.drive <= next.drive && one.way <= next.way,
            _ => false,
        };
        if views.is_empty() || views.len() != places.len() || views.iter().any(|view| view.scans.is_empty()) {
            return Err("a place has no scan");
        }
        if !views.windows(2).all(is_later) {
            return Err("its places aren't in the order of the drives");
        }
        let graph = Graph::from_parts(places, way, loops).ok_or("its links don't fit its places")?;
        Ok(Self { graph, views })
    }

    /// The number of the last drive.
    pub(crate) fn last_drive(&self) -> u32 {
        self.views.last().map_or(0, |view| view.drive)
    }
}
