//! A map of cells that are free, taken or not yet seen.

use strapdown::nalgebra::{Vector2, try_convert};
use strapdown::uom::si::f64::Length;
use strapdown::uom::si::length::{centimeter, meter};
use strapdown::{NavError, PlanarPose};

use crate::map::error::check_positive;
use crate::map::place::Place;
use crate::map::{MapError, ScanPoints};

/// How an [`OccupancyGrid`] is made.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GridConfig {
    /// The side of a cell.
    pub cell: Length,
    /// How probable it is that a cell is taken if a beam ends in it and nothing else is known. More than 0.5.
    pub hit: f64,
    /// How probable it is that a cell is taken if a beam goes through it and nothing else is known. Less than 0.5.
    pub miss: f64,
    /// No cell counts as taken with more than this probability, or as free with more than this. The nearer to 1, the longer
    /// the map holds on to something that has gone.
    pub surest: f64,
    /// The map never gets more cells than this. Each needs 8 bytes.
    pub most_cells: usize,
}

impl Default for GridConfig {
    /// Cells of 5 cm, and at most 33 million of them, which is a square of 290 m. Something that stood in one place for long is
    /// gone after 15 scans that see through it.
    fn default() -> Self {
        Self {
            cell: Length::new::<centimeter>(5.0),
            hit: 0.7,
            miss: 0.42,
            surest: 0.97,
            most_cells: 1 << 25,
        }
    }
}

impl GridConfig {
    pub(super) fn check(&self) -> Result<(), NavError> {
        check_positive(self.cell.get::<meter>(), "grid cell size")?;
        let is_right = 0.0 < self.miss
            && self.miss < 0.5
            && 0.5 < self.hit
            && self.hit <= self.surest
            && self.surest < 1.0
            && 1.0 - self.surest <= self.miss;
        if !is_right {
            return Err(NavError::Invalid {
                what: "grid probabilities: a miss is below 0.5, a hit above, and the surest one farther away from it",
            });
        }
        Ok(())
    }
}

/// What is known of one cell of a map.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cell {
    /// Nobody has seen it, or what was seen contradicts itself.
    Unknown,
    /// Nothing is there.
    Free,
    /// Something is there.
    Taken,
}

/// From which probability on a cell counts as taken. It is what the ROS tools write into their maps.
pub(super) const TAKEN_FROM: f64 = 0.65;
/// Below this, a cell counts as free.
pub(super) const FREE_BELOW: f64 = 0.35;

/// The logarithm of the odds, which can be added up.
fn log_odds(probability: f64) -> f32 {
    let odds = libm::log(probability / (1.0 - probability));
    // A probability between 0 and 1 always fits.
    try_convert(odds).unwrap_or_default()
}

/// One cell as it is stored.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Stored {
    /// The logarithm of the odds that it is taken. Zero if nothing is known.
    evidence: f32,
    /// The number of the last scan that saw it, so that each scan counts once.
    seen_by: u32,
}

/// How many cells the grid grows by at least, so that it doesn't grow with every scan.
const GROWTH: i32 = 64;

/// The number of a cell to the north and to the east, counted from the grid's anchor.
pub(super) type Index = Vector2<i32>;

/// A map of square cells, each free, taken or unknown. It grows with what the scans see.
///
/// Every scan is a vote. A beam that ends in a cell says that it is taken, and one that goes through it says that it is free.
/// So something that has gone fades from the map once the beams go through where it was.
///
/// This is the method of Moravec and Elfes (1985), with the odds kept within bounds as Yguel, Aycard and Laugier (2007) do.
///
/// # Examples
///
/// ```
/// use brant::map::{Cell, GridConfig, LaserScan, OccupancyGrid, ScanPoints};
/// use strapdown::nalgebra::Vector2;
/// use strapdown::uom::si::f64::{Angle, Length};
/// use strapdown::uom::si::{angle, length};
/// use strapdown::{Micros, PlanarPose};
///
/// let metres = Length::new::<length::meter>;
/// // Something is 2 m to the north.
/// let ranges = [Some(metres(2.02))];
/// let scan = LaserScan {
///     started_at: Micros(0),
///     duration: Micros(100_000),
///     first_angle: Angle::default(),
///     angle_step: Angle::default(),
///     smallest_range: metres(0.1),
///     largest_range: metres(12.0),
///     ranges: &ranges,
/// };
/// let pose = PlanarPose::default();
/// let points = ScanPoints::straighten(&scan, &pose, |_| pose)?;
///
/// let mut map = OccupancyGrid::new(GridConfig::default())?;
/// map.add(&points, &pose)?;
/// assert_eq!(map.cell_at(Vector2::new(2.02, 0.0)), Cell::Taken);
/// assert_eq!(map.cell_at(Vector2::new(3.0, 0.0)), Cell::Unknown);
/// // One beam isn't enough to call the way there free.
/// for _ in 0..5 {
///     map.add(&points, &pose)?;
/// }
/// assert_eq!(map.cell_at(Vector2::new(1.0, 0.0)), Cell::Free);
/// # Ok::<(), brant::map::MapError>(())
/// ```
#[derive(Clone, Debug, PartialEq)]
pub struct OccupancyGrid {
    config: GridConfig,
    /// The south-west corner of the cell with the number (0, 0).
    anchor: Vector2<f64>,
    /// The number of the south-westernmost cell.
    first: Index,
    /// How many cells there are to the north and to the east.
    size: Index,
    /// Row by row from the south, each from the west.
    cells: Vec<Stored>,
    /// How many scans were added.
    scans: u32,
}

impl OccupancyGrid {
    /// A map of nothing.
    ///
    /// # Errors
    ///
    /// Returns [`NavError::NonFinite`] or [`NavError::Invalid`] if a number of `config` can't be used.
    pub fn new(config: GridConfig) -> Result<Self, NavError> {
        config.check()?;
        Ok(Self {
            config,
            anchor: Vector2::zeros(),
            first: Index::zeros(),
            size: Index::zeros(),
            cells: Vec::new(),
            scans: 0,
        })
    }

    /// A map with these cells, row by row from the south, each from the west. What is known counts as seen for long.
    ///
    /// # Errors
    ///
    /// Returns [`NavError::NonFinite`] or [`NavError::Invalid`] if a number can't be used, and [`MapError::TooLarge`] if there are too
    /// many cells.
    pub(super) fn of_cells(
        config: GridConfig,
        south_west: Vector2<f64>,
        width: usize,
        cells: impl Iterator<Item = Cell>,
    ) -> Result<Self, MapError> {
        config.check()?;
        if !(south_west.x.is_finite() && south_west.y.is_finite()) {
            return Err(NavError::NonFinite {
                what: "corner of the map",
            }
            .into());
        }
        let known = log_odds(config.surest);
        let cells: Vec<_> = cells
            .take(config.most_cells.saturating_add(1))
            .map(|cell| Stored {
                evidence: match cell {
                    Cell::Unknown => 0.0,
                    Cell::Free => -known,
                    Cell::Taken => known,
                },
                seen_by: 0,
            })
            .collect();
        let too_large = || MapError::TooLarge {
            most: config.most_cells,
        };
        if cells.len() > config.most_cells {
            return Err(too_large());
        }
        let height = cells.len().checked_div(width).unwrap_or(0);
        let number = |count: usize| i32::try_from(count).map_err(|_| too_large());
        Ok(Self {
            config,
            anchor: south_west,
            first: Index::zeros(),
            size: Index::new(number(height)?, number(width)?),
            cells,
            scans: 0,
        })
    }

    /// Adds what a scan saw, with the robot at `pose` at the end of it.
    ///
    /// A beam that didn't come back says nothing: there may be nothing within reach, or something black.
    ///
    /// # Errors
    ///
    /// Returns [`NavError::NonFinite`] if the pose isn't finite, and [`MapError::TooLarge`] if the map would need too many
    /// cells. The map hasn't changed then.
    pub fn add(&mut self, scan: &ScanPoints, pose: &PlanarPose) -> Result<(), MapError> {
        let robot = Place::new(pose);
        if !robot.is_finite() {
            return Err(NavError::NonFinite { what: "robot pose" }.into());
        }
        if scan.points().is_empty() {
            return Ok(());
        }
        let sensor = robot.out_of(scan.sensor());
        let mut points: Vec<_> = scan.points().iter().map(|point| robot.out_of(*point)).collect();
        points.push(sensor);
        self.reach(&points)?;
        points.pop();
        let ends = points;
        self.scans = self.scans.wrapping_add(1);
        // First all ends: a beam that grazes a wall goes through cells in which others end.
        let hit = log_odds(self.config.hit);
        for end in &ends {
            if let Some(index) = self.index(*end) {
                self.vote(index, hit);
            }
        }
        let miss = log_odds(self.config.miss);
        for end in &ends {
            for index in self.cells_between(sensor, *end) {
                self.vote(index, miss);
            }
        }
        Ok(())
    }

    /// What is known of the cell with this point, north and east in metres. Everything outside the map is unknown.
    pub fn cell_at(&self, point: Vector2<f64>) -> Cell {
        kind(self.probability_at(point))
    }

    /// How probable it is that the cell with this point is taken: 0.5 if nothing is known.
    pub fn probability_at(&self, point: Vector2<f64>) -> f64 {
        let stored = self.index(point).and_then(|index| self.position_of(index));
        let stored = stored.and_then(|at| self.cells.get(at));
        stored.map_or(0.5, |stored| probability(stored.evidence))
    }

    /// The middle of every cell, north and east in metres, and what is known of it. Row by row from the south, each from the
    /// west.
    pub fn cells(&self) -> impl Iterator<Item = (Vector2<f64>, Cell)> {
        let width = self.width().max(1);
        let rows = (0..self.size.x).zip(self.cells.chunks(width));
        rows.flat_map(move |(north, row)| {
            (0..self.size.y).zip(row).map(move |(east, stored)| {
                let index = Index::new(self.first.x.saturating_add(north), self.first.y.saturating_add(east));
                let middle = self.corner_of(index) + Vector2::repeat(self.side() / 2.0);
                (middle, kind(probability(stored.evidence)))
            })
        })
    }

    /// The south-west corner of the map, north and east in metres.
    pub fn south_west(&self) -> Vector2<f64> {
        self.corner_of(self.first)
    }

    /// How many cells there are from south to north.
    pub fn height(&self) -> usize {
        usize::try_from(self.size.x).unwrap_or(0)
    }

    /// How many cells there are from west to east.
    pub fn width(&self) -> usize {
        usize::try_from(self.size.y).unwrap_or(0)
    }

    /// The settings that it was made with.
    pub const fn config(&self) -> &GridConfig {
        &self.config
    }

    fn side(&self) -> f64 {
        self.config.cell.get::<meter>()
    }

    /// The number of the cell with a point, or `None` if the point isn't finite or too far away for a number. The largest
    /// number isn't used, so that there is always one after it.
    fn index(&self, point: Vector2<f64>) -> Option<Index> {
        let number = |along: f64| {
            let cells = libm::floor(along / self.side());
            let has_number = (f64::from(i32::MIN)..f64::from(i32::MAX)).contains(&cells);
            has_number.then(|| try_convert(cells)).flatten()
        };
        let from_anchor = point - self.anchor;
        Some(Index::new(number(from_anchor.x)?, number(from_anchor.y)?))
    }

    fn corner_of(&self, index: Index) -> Vector2<f64> {
        self.anchor + index.map(f64::from) * self.side()
    }

    /// Where a cell is in the list, if it is in the map.
    fn position_of(&self, index: Index) -> Option<usize> {
        let row = index.x.checked_sub(self.first.x).filter(|row| *row < self.size.x)?;
        let column = index
            .y
            .checked_sub(self.first.y)
            .filter(|column| *column < self.size.y)?;
        let (row, column) = (usize::try_from(row).ok()?, usize::try_from(column).ok()?);
        row.checked_mul(self.width())?.checked_add(column)
    }

    /// Counts one scan's word on a cell. Only its first word counts.
    fn vote(&mut self, index: Index, evidence: f32) {
        let limit = log_odds(self.config.surest);
        let scan = self.scans;
        let position = self.position_of(index);
        if let Some(stored) = position.and_then(|at| self.cells.get_mut(at))
            && stored.seen_by != scan
        {
            stored.seen_by = scan;
            stored.evidence = (stored.evidence + evidence).clamp(-limit, limit);
        }
    }

    /// The cells that a beam goes through before the one in which it ends (Amanatides and Woo, 1987).
    fn cells_between(&self, from: Vector2<f64>, to: Vector2<f64>) -> impl Iterator<Item = Index> + use<> {
        let ends = self.index(from).zip(self.index(to));
        // Both are in the map, so they have numbers. Without them, there would be no cells between.
        let (mut index, end) = ends.unwrap_or_default();
        let count = end.x.abs_diff(index.x).saturating_add(end.y.abs_diff(index.y));
        let way = to - from;
        let start = from - self.corner_of(index);
        let side = self.side();
        let step = way.map(|along| if along < 0.0 { -1 } else { 1 });
        // Which part of the way is between two borders, and at which the next one is.
        let between = way.map(|along| (side / along).abs());
        let mut next = way.zip_map(&start, |along, start| {
            let left = if along < 0.0 { start } else { side - start };
            (left / along).abs()
        });
        (0..count).map(move |_| {
            let here = index;
            // Also if one isn't a number, which it is for a beam along a border.
            if next.x < next.y || next.y.is_nan() {
                index.x = index.x.saturating_add(step.x);
                next.x += between.x;
            } else {
                index.y = index.y.saturating_add(step.y);
                next.y += between.y;
            }
            here
        })
    }

    /// Makes the map large enough for these points.
    fn reach(&mut self, points: &[Vector2<f64>]) -> Result<(), MapError> {
        let too_large = MapError::TooLarge {
            most: self.config.most_cells,
        };
        let indices: Option<Vec<_>> = points.iter().map(|point| self.index(*point)).collect();
        let Some(indices) = indices else { return Err(too_large) };
        let Some(one) = indices.first() else { return Ok(()) };
        let (low, high) = indices
            .iter()
            .fold((*one, *one), |(low, high), index| (low.inf(index), high.sup(index)));
        // With some room for what comes next, or without if that is too much.
        let larger = [GROWTH, 0]
            .into_iter()
            .find_map(|room| self.bounds_around(low, high, room));
        let (start, size, total) = larger.ok_or(too_large)?;
        if start != self.first || size != self.size {
            self.move_into(start, size, total);
        }
        Ok(())
    }

    /// The first cell, the size and the number of cells of a map that has all of this one, and the cells from `low` to
    /// `high`. On each side where it has to grow, it gets `room` more. `None` if that is too large.
    fn bounds_around(&self, low: Index, high: Index, room: i32) -> Option<(Index, Index, usize)> {
        let is_new = self.cells.is_empty();
        let last = self.first.zip_map(&self.size, i32::saturating_add);
        let start = low.zip_map(&self.first, |low, first| {
            if is_new || low < first {
                low.saturating_sub(room)
            } else {
                first
            }
        });
        // The one after the last.
        let end = high.zip_map(&last, |high, last| {
            if is_new || high >= last {
                high.saturating_add(room.max(1))
            } else {
                last
            }
        });
        let size = Index::new(end.x.checked_sub(start.x)?, end.y.checked_sub(start.y)?);
        let count = |cells: i32| usize::try_from(cells).ok();
        let total = count(size.x)?.checked_mul(count(size.y)?)?;
        (total <= self.config.most_cells).then_some((start, size, total))
    }

    /// Copies the cells into a larger map.
    fn move_into(&mut self, start: Index, size: Index, total: usize) {
        let larger = Self {
            first: start,
            size,
            cells: vec![Stored::default(); total],
            ..*self
        };
        let old = std::mem::replace(self, larger);
        let width = old.width().max(1);
        for (row, cells) in (0..old.size.x).zip(old.cells.chunks(width)) {
            let index = Index::new(old.first.x.saturating_add(row), old.first.y);
            let place = self.position_of(index).and_then(|at| self.cells.get_mut(at..));
            if let Some(place) = place.and_then(|cells| cells.get_mut(..width)) {
                place.copy_from_slice(cells);
            }
        }
    }
}

fn probability(evidence: f32) -> f64 {
    let odds = libm::exp(f64::from(evidence));
    odds / (1.0 + odds)
}

fn kind(probability: f64) -> Cell {
    if probability >= TAKEN_FROM {
        Cell::Taken
    } else if probability <= FREE_BELOW {
        Cell::Free
    } else {
        Cell::Unknown
    }
}

#[cfg(test)]
mod tests {
    use super::{Cell, GridConfig, Index, OccupancyGrid};
    use crate::map::MapError;
    use strapdown::nalgebra::Vector2;

    fn map() -> OccupancyGrid {
        OccupancyGrid::new(GridConfig::default()).unwrap()
    }

    fn passed(from: [f64; 2], to: [f64; 2]) -> Vec<[i32; 2]> {
        map()
            .cells_between(from.into(), to.into())
            .map(|index| [index.x, index.y])
            .collect()
    }

    #[test]
    fn a_beam_goes_through_the_cells_on_its_way() {
        assert_eq!(passed([0.01, 0.01], [0.16, 0.01]), [[0, 0], [1, 0], [2, 0]]);
        assert_eq!(passed([0.01, 0.01], [0.01, -0.09]), [[0, 0], [0, -1]]);
        assert_eq!(passed([0.01, 0.02], [0.06, 0.09]), [[0, 0], [0, 1]]);
        assert_eq!(passed([0.01, 0.01], [0.02, 0.04]).len(), 0);
    }

    #[test]
    fn a_beam_always_ends_beside_the_cell_of_its_end() {
        for turn in 0..1000 {
            let angle = f64::from(turn) * 0.1;
            let from = Vector2::new(0.05, 0.1);
            let to = from + Vector2::new(libm::cos(angle), libm::sin(angle)) * (0.05 * f64::from(turn));
            let map = map();
            let end = map.index(to).unwrap();
            if let Some(last) = map.cells_between(from, to).last() {
                let far = (end - last).abs();
                assert_eq!(far.x + far.y, 1, "{angle}");
            }
        }
    }

    #[test]
    fn the_map_keeps_its_cells_when_it_grows() {
        let mut map = map();
        let point = Vector2::new(1.0, -2.0);
        map.reach(&[point]).unwrap();
        map.scans = 1;
        map.vote(map.index(point).unwrap(), 3.0);
        for far in [[9.0, 0.0], [-9.0, 0.0], [0.0, 9.0], [0.0, -9.0]] {
            map.reach(&[far.into()]).unwrap();
            assert!(map.position_of(map.index(far.into()).unwrap()).is_some());
            assert_eq!(map.cell_at(point), Cell::Taken);
            let taken = map.cells().filter(|(_, cell)| *cell == Cell::Taken);
            assert_eq!(taken.count(), 1);
        }
        assert_eq!(map.cells.len(), map.width() * map.height());
    }

    #[test]
    fn a_map_that_would_be_too_large_stays_as_it_is() {
        let mut map = map();
        map.reach(&[Vector2::zeros()]).unwrap();
        let before = map.clone();
        for far in [1e4, 1e9, 1e300] {
            let result = map.reach(&[Vector2::new(far, -far)]);
            assert!(matches!(result, Err(MapError::TooLarge { .. })), "{far}");
            assert_eq!(map, before);
        }
    }

    #[test]
    fn a_new_map_takes_no_point_without_a_number() {
        for far in [1e9, -1e9, f64::from(i32::MAX) * 0.05, f64::INFINITY, f64::NAN] {
            for place in [[far, 0.0], [0.0, far], [far, far]].map(Vector2::from) {
                let mut map = map();
                let result = map.reach(&[place]);
                assert!(matches!(result, Err(MapError::TooLarge { .. })), "{place:?}");
                assert_eq!(map.cells.len(), 0);
            }
        }
    }

    #[test]
    fn what_has_no_number_is_unknown() {
        let mut map = map();
        map.reach(&[Vector2::zeros()]).unwrap();
        map.scans = 1;
        for corner in [Index::zeros(), map.first] {
            map.vote(corner, 3.0);
        }
        for far in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, -1e300] {
            assert_eq!(map.cell_at(Vector2::repeat(far)), Cell::Unknown, "{far}");
        }
    }

    /// It takes room for what comes next only if there is some.
    #[test]
    fn a_small_map_uses_all_the_cells_it_may_have() {
        let config = GridConfig {
            most_cells: 100,
            ..GridConfig::default()
        };
        let mut map = OccupancyGrid::new(config).unwrap();
        map.reach(&[Vector2::repeat(0.01)]).unwrap();
        assert_eq!(map.cells.len(), 1);
        map.reach(&[Vector2::repeat(0.49)]).unwrap();
        assert_eq!((map.width(), map.height()), (10, 10));
        assert!(map.reach(&[Vector2::new(0.51, 0.0)]).is_err());
    }

    #[test]
    fn the_middle_of_a_cell_is_in_it() {
        let mut map = map();
        map.reach(&[Vector2::new(3.0, -7.0)]).unwrap();
        let first = map.cells().next().unwrap().0;
        assert_eq!(map.index(first), Some(map.first));
        assert_eq!(map.position_of(Index::new(i32::MAX, i32::MIN)), None);
    }

    #[test]
    fn settings_that_can_not_be_right_are_refused() {
        let right = GridConfig::default();
        for wrong in [
            GridConfig {
                cell: right.cell * 0.0,
                ..right
            },
            GridConfig { hit: 0.5, ..right },
            GridConfig { miss: 0.5, ..right },
            GridConfig { surest: 1.0, ..right },
            GridConfig {
                miss: f64::NAN,
                ..right
            },
        ] {
            assert!(OccupancyGrid::new(wrong).is_err(), "{wrong:?}");
        }
    }
}
