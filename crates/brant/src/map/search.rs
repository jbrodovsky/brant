//! Finds where a scan fits on walls without a good guess, by looking at every place of a region.

use strapdown::nalgebra::{Rotation2, Vector2, try_convert};

use crate::map::place::{Place, wrapped};

/// How often the squares double: the largest have 64 cells to each side.
const LEVELS: u32 = 6;
/// How far from a wall a cell still counts, in cells.
const BLUR: i32 = 3;
/// The deviation of a point from its wall, in cells.
const DEVIATION: f64 = 1.2;
/// Of points nearer to each other than this many cells, only one is looked at. So a near wall doesn't count more than a far
/// one.
const SPACING: f64 = 3.0;
/// A field has at most so many cells, 32 MB with all its levels.
const MOST_CELLS: usize = 1 << 22;
/// A beam may end so far behind a wall, in metres, without having gone through it.
const NEAR_END: f64 = 0.25;
/// How far a second place has to be from the first one to be another, in metres and radians.
const APART: (f64, f64) = (0.8, 0.5);

/// How well each cell fits to the end of a beam, from 0 to 255, and the best in ever larger squares of cells.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Field {
    side: f64,
    /// The south-west corner.
    corner: Vector2<f64>,
    rows: i32,
    columns: i32,
    /// Row by row. In the level `n`, each cell has the best of the square of `2^n` cells that begins there.
    levels: Vec<Vec<u8>>,
}

/// Where to look.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Region {
    pub(super) middle: Place,
    /// How far to each side, in metres.
    pub(super) reach: Vector2<f64>,
    /// How far to each side, in radians.
    pub(super) turn: f64,
}

/// A place where the scan fits.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Fit {
    pub(super) place: Place,
    /// From 0 to 1, if every point is on a wall.
    pub(super) score: f64,
}

/// A square of places with one heading, by its south-west corner.
#[derive(Clone, Copy, Debug)]
struct Square {
    turn: usize,
    row: i32,
    column: i32,
    level: u32,
    /// No place in it is better than this.
    bound: u32,
}

impl Field {
    /// From the points of walls, in metres, and the size of a cell. Returns `None` if the walls are so far apart that it would
    /// be too large.
    pub(super) fn new(walls: &[Vector2<f64>], side: f64) -> Option<Self> {
        let low = walls
            .iter()
            .copied()
            .reduce(|low, point| low.inf(&point))
            .unwrap_or_default();
        let high = walls
            .iter()
            .copied()
            .reduce(|high, point| high.sup(&point))
            .unwrap_or_default();
        // Room for the blur, and for the largest squares, which begin before the walls do.
        let largest = 1_i32 << LEVELS;
        let before = largest.saturating_add(BLUR);
        let corner = low - Vector2::repeat(f64::from(before) * side);
        let count = |length: f64| {
            cell(length / side)
                .saturating_add(before)
                .saturating_add(BLUR)
                .saturating_add(2)
        };
        let (rows, columns) = (count(high.x - low.x), count(high.y - low.y));
        let size = [rows, columns].map(|count| usize::try_from(count).unwrap_or(0));
        let size = size.into_iter().fold(1, usize::saturating_mul);
        if size > MOST_CELLS {
            return None;
        }
        let mut field = Self {
            side,
            corner,
            rows,
            columns,
            levels: vec![vec![0; size]],
        };
        for wall in walls {
            field.stamp(*wall);
        }
        for level in 0..LEVELS {
            field.levels.push(field.coarser(level));
        }
        Some(field)
    }

    fn stamp(&mut self, wall: Vector2<f64>) {
        let at = (wall - self.corner) / self.side;
        let (row, column) = (cell(at.x), cell(at.y));
        for (north, east) in (-BLUR..=BLUR).flat_map(|north| (-BLUR..=BLUR).map(move |east| (north, east))) {
            let distance = f64::from(north).hypot(f64::from(east)) / DEVIATION;
            let value = libm::round(255.0 * libm::exp(-0.5 * distance * distance));
            let value: u8 = try_convert(value).unwrap_or(u8::MAX);
            let (row, column) = (row.saturating_add(north), column.saturating_add(east));
            let position = position(row, column, self.rows, self.columns);
            let cells = self.levels.first_mut();
            if let Some(stored) = position.zip(cells).and_then(|(at, cells)| cells.get_mut(at)) {
                *stored = value.max(*stored);
            }
        }
    }

    /// The next level: each cell has the best of four squares.
    fn coarser(&self, level: u32) -> Vec<u8> {
        let step = 1_i32 << level;
        let places = (0..self.rows).flat_map(|row| (0..self.columns).map(move |column| (row, column)));
        places
            .map(|(row, column)| {
                let (above, beside) = (row.saturating_add(step), column.saturating_add(step));
                let four = [(row, column), (above, column), (row, beside), (above, beside)];
                four.map(|(row, column)| self.value(level, row, column))
                    .into_iter()
                    .max()
                    .unwrap_or(0)
            })
            .collect()
    }

    /// Whether a beam from here to there goes through a wall. One that ends near the wall doesn't.
    pub(super) fn is_wall_between(&self, from: Vector2<f64>, to: Vector2<f64>) -> bool {
        let way = to - from;
        let length = (way.norm() - NEAR_END) / self.side;
        // Two looks in each cell, so that it doesn't slip between two of them.
        let looks = u32::try_from(cell(length * 2.0)).unwrap_or(0);
        let step = way.normalize() * (self.side / 2.0);
        (1..=looks).any(|look| {
            let at = (from + step * f64::from(look) - self.corner) / self.side;
            self.value(0, cell(at.x), cell(at.y)) == u8::MAX
        })
    }

    fn value(&self, level: u32, row: i32, column: i32) -> u8 {
        let cells = usize::try_from(level).ok().and_then(|level| self.levels.get(level));
        let at = position(row, column, self.rows, self.columns);
        cells
            .zip(at)
            .and_then(|(cells, at)| cells.get(at))
            .copied()
            .unwrap_or(0)
    }

    /// The places where these points fit best, the best one first, and each apart from the others. Every one is at least as
    /// good as `least`, and at least this `part` as good as the best.
    ///
    /// It finds the best places for certain, up to the size of a cell, without trying each one: a whole square of places is
    /// left out if even the best cells within reach of its points wouldn't be enough. This is the method of Hess, Kohler, Rapp
    /// and Andor (2016), which builds on that of Olson (2009).
    pub(super) fn search(
        &self,
        points: &[Vector2<f64>],
        region: &Region,
        least: f64,
        part: f64,
        most: usize,
    ) -> Vec<Fit> {
        let search = Search::new(self, points, region);
        let mut fits: Vec<Fit> = Vec::new();
        while fits.len() < most {
            let least = fits.first().map_or(least, |best| least.max(part * best.score));
            let Some(fit) = search.best(least, &fits) else { break };
            fits.push(fit);
        }
        fits
    }
}

struct Search<'a> {
    field: &'a Field,
    /// The headings, each with the cells in which the points end if the robot is in the cell (0, 0).
    turns: Vec<(f64, Vec<(i32, i32)>)>,
    /// The largest squares, the most promising first.
    squares: Vec<Square>,
    /// How many points there are.
    points: usize,
    /// The first and the last cell of the region.
    low: (i32, i32),
    high: (i32, i32),
}

impl<'a> Search<'a> {
    fn new(field: &'a Field, points: &[Vector2<f64>], region: &Region) -> Self {
        let points = thinned(points, SPACING * field.side);
        let farthest = points.iter().map(Vector2::norm).fold(1.0, f64::max);
        // The farthest point moves by one cell from one heading to the next.
        let step = field.side / farthest;
        let each_side = cell(libm::ceil(region.turn / step)).max(0);
        let turn = |step: i32| region.turn * f64::from(step) / f64::from(each_side.max(1));
        let turns = (each_side.saturating_neg()..=each_side)
            .map(|step| {
                let heading = region.middle.heading + turn(step);
                let axes = Rotation2::new(heading);
                let ends = points.iter().map(|point| (axes * point) / field.side);
                (heading, ends.map(|end| (cell(end.x), cell(end.y))).collect())
            })
            .collect();
        let corner = |at: Vector2<f64>| {
            let at = (at - field.corner) / field.side;
            (cell(at.x), cell(at.y))
        };
        let (low, high) = (
            corner(region.middle.position - region.reach),
            corner(region.middle.position + region.reach),
        );
        // From farther away than this, no point is on the field.
        let away = cell(farthest / field.side).saturating_add(1);
        let mut search = Self {
            field,
            turns,
            squares: Vec::new(),
            points: points.len(),
            low: (low.0.max(away.saturating_neg()), low.1.max(away.saturating_neg())),
            high: (
                high.0.min(field.rows.saturating_add(away)),
                high.1.min(field.columns.saturating_add(away)),
            ),
        };
        search.squares = search.largest_squares();
        search
    }

    fn largest_squares(&self) -> Vec<Square> {
        let step = 1_usize << LEVELS;
        let rows = || (self.low.0..=self.high.0).step_by(step);
        let columns = || (self.low.1..=self.high.1).step_by(step);
        let mut squares: Vec<_> = (0..self.turns.len())
            .flat_map(|turn| rows().flat_map(move |row| columns().map(move |column| (turn, row, column))))
            .map(|(turn, row, column)| self.square(turn, row, column, LEVELS))
            .collect();
        squares.sort_by_key(|square| std::cmp::Reverse(square.bound));
        squares
    }

    fn square(&self, turn: usize, row: i32, column: i32, level: u32) -> Square {
        let ends = self.turns.get(turn).map_or(&[][..], |(_, ends)| ends.as_slice());
        let values = ends.iter().map(|(north, east)| {
            let value = self
                .field
                .value(level, row.saturating_add(*north), column.saturating_add(*east));
            u32::from(value)
        });
        Square {
            turn,
            row,
            column,
            level,
            bound: values.fold(0, u32::saturating_add),
        }
    }

    fn place(&self, square: &Square) -> Place {
        let cells = Vector2::new(f64::from(square.row), f64::from(square.column));
        Place {
            // Both the walls and the ends of the beams were rounded down, so that takes nothing from the place between them.
            position: self.field.corner + cells * self.field.side,
            heading: self.turns.get(square.turn).map_or(0.0, |(heading, _)| *heading),
        }
    }

    /// The best place that is apart from those already `found`.
    fn best(&self, least: f64, found: &[Fit]) -> Option<Fit> {
        let whole = self.points as f64 * 255.0;
        // One less than what is good enough.
        let mut most = try_convert::<f64, u32>(libm::ceil(least * whole))
            .unwrap_or(u32::MAX)
            .max(1)
            .saturating_sub(1);
        let mut best = None;
        for square in &self.squares {
            if square.bound <= most {
                break;
            }
            let mut open = vec![*square];
            while let Some(square) = open.pop() {
                if square.bound <= most {
                    continue;
                }
                if square.level > 0 {
                    open.extend(self.quarters(&square));
                } else if is_new(&self.place(&square), found) {
                    most = square.bound;
                    best = Some(square);
                }
            }
        }
        best.map(|square| Fit {
            place: self.place(&square),
            score: f64::from(square.bound) / whole,
        })
    }

    /// The four squares in one, the best one last.
    fn quarters(&self, square: &Square) -> impl Iterator<Item = Square> + use<> {
        let level = square.level.saturating_sub(1);
        let step = 1_i32 << level;
        let (above, beside) = (square.row.saturating_add(step), square.column.saturating_add(step));
        let four = [
            (square.row, square.column),
            (above, square.column),
            (square.row, beside),
            (above, beside),
        ];
        let mut four = four.map(|(row, column)| self.square(square.turn, row, column, level));
        four.sort_by_key(|square| square.bound);
        let high = self.high;
        four.into_iter()
            .filter(move |square| square.row <= high.0 && square.column <= high.1)
    }
}

/// Whether a place is apart from all that were found before.
fn is_new(place: &Place, found: &[Fit]) -> bool {
    let is_apart = |fit: &Fit| {
        (fit.place.position - place.position).norm() > APART.0
            || wrapped(fit.place.heading - place.heading).abs() > APART.1
    };
    found.iter().all(is_apart)
}

/// Leaves only one of the points that are in the same square.
fn thinned(points: &[Vector2<f64>], side: f64) -> Vec<Vector2<f64>> {
    let square = |point: &Vector2<f64>| (cell(point.x / side), cell(point.y / side));
    let mut kept: Vec<_> = points.iter().map(|point| (square(point), *point)).collect();
    // The sort is stable, so the first of each square stays.
    kept.sort_by_key(|(square, _)| *square);
    kept.dedup_by_key(|(square, _)| *square);
    kept.into_iter().map(|(_, point)| point).collect()
}

/// The number of a cell, from its place in cells.
fn cell(at: f64) -> i32 {
    // Far enough from the largest number that nothing overflows.
    try_convert(libm::floor(at).clamp(-1e9, 1e9)).unwrap_or(0)
}

/// Where a cell is in a list, row by row.
fn position(row: i32, column: i32, rows: i32, columns: i32) -> Option<usize> {
    let is_in = (0..rows).contains(&row) && (0..columns).contains(&column);
    let at = i64::from(row)
        .saturating_mul(i64::from(columns))
        .saturating_add(i64::from(column));
    is_in.then(|| usize::try_from(at).ok()).flatten()
}

#[cfg(test)]
mod tests {
    use super::{Field, Region};
    use crate::map::place::Place;
    use strapdown::nalgebra::Vector2;

    /// The walls of a room of 4 by 6 m with a cupboard in a corner, a point each 5 cm.
    fn room() -> Vec<Vector2<f64>> {
        let corners = [
            [0.0, 0.0],
            [4.0, 0.0],
            [4.0, 5.0],
            [3.2, 5.0],
            [3.2, 6.0],
            [0.0, 6.0],
            [0.0, 0.0],
        ];
        let corners = corners.map(Vector2::from);
        let walls = corners.iter().zip(&corners[1..]);
        walls
            .flat_map(|(from, to)| (0..100).map(move |step| from.lerp(to, f64::from(step) / 100.0)))
            .collect()
    }

    /// The whole field, with every heading.
    fn everywhere(field: &Field) -> Region {
        let half = Vector2::new(f64::from(field.rows), f64::from(field.columns)) * (field.side / 2.0);
        Region {
            middle: Place {
                position: field.corner + half,
                heading: 0.0,
            },
            reach: half,
            turn: std::f64::consts::PI,
        }
    }

    fn seen_from(place: &Place, walls: &[Vector2<f64>]) -> Vec<Vector2<f64>> {
        walls.iter().map(|wall| place.seen(*wall)).collect()
    }

    #[test]
    fn a_scan_is_found_wherever_it_is_from() {
        let walls = room();
        let field = Field::new(&walls, 0.05).unwrap();
        let mut sum = Vector2::zeros();
        for step in 0..60 {
            let step = f64::from(step);
            let place = Place {
                position: Vector2::new(1.0 + 0.0371 * step, 4.6 - 0.0617 * step),
                heading: 0.7 * step - 3.0,
            };
            let fits = field.search(&seen_from(&place, &walls), &everywhere(&field), 0.5, 0.95, 3);
            assert_eq!(fits.len(), 1, "{fits:?}");
            let off = place.to(&fits[0].place);
            assert!(off.position.norm() < 0.08 && off.heading.abs() < 0.02, "{off:?}");
            assert!(fits[0].score > 0.8, "{fits:?}");
            sum += fits[0].place.position - place.position;
        }
        // It is off to every side, not always to the same one.
        let off = sum / 60.0;
        assert!(off.amax() < 0.015, "{off}");
    }

    /// Looking everywhere without leaving anything out gives the same score.
    #[test]
    fn nothing_better_is_left_out() {
        let walls = room();
        let field = Field::new(&walls, 0.2).unwrap();
        let place = Place {
            position: Vector2::new(2.0, 2.0),
            heading: 0.4,
        };
        // Some of the points are of something else.
        let mut points = seen_from(&place, &walls);
        points.iter_mut().step_by(3).for_each(|point| *point *= 0.7);
        let region = everywhere(&field);
        let search = super::Search::new(&field, &points, &region);
        let mut best = 0;
        for turn in 0..search.turns.len() {
            for row in search.low.0..=search.high.0 {
                for column in search.low.1..=search.high.1 {
                    best = best.max(search.square(turn, row, column, 0).bound);
                }
            }
        }
        let fit = search.best(0.1, &[]).unwrap();
        assert_eq!(fit.score, f64::from(best) / (search.points as f64 * 255.0));
    }

    #[test]
    fn a_room_that_looks_the_same_from_both_ends_has_two_places() {
        let corners = [[0.0, 0.0], [3.0, 0.0], [3.0, 5.0], [0.0, 5.0], [0.0, 0.0]].map(Vector2::from);
        let walls: Vec<_> = corners
            .iter()
            .zip(&corners[1..])
            .flat_map(|(from, to)| (0..100).map(move |step| from.lerp(to, f64::from(step) / 100.0)))
            .collect();
        let field = Field::new(&walls, 0.05).unwrap();
        let place = Place {
            position: Vector2::new(1.0, 1.0),
            heading: 0.0,
        };
        let fits = field.search(&seen_from(&place, &walls), &everywhere(&field), 0.5, 0.9, 5);
        assert_eq!(fits.len(), 2, "{fits:?}");
        let sum = fits[0].place.position + fits[1].place.position;
        assert!((sum - Vector2::new(3.0, 5.0)).norm() < 0.15, "{fits:?}");
    }

    #[test]
    fn walls_that_are_too_far_apart_are_refused() {
        let walls = [Vector2::new(0.0, 0.0), Vector2::new(5000.0, 5000.0)];
        assert_eq!(Field::new(&walls, 0.05), None);
    }

    /// Only places from which something may be seen are looked at.
    #[test]
    fn a_huge_region_takes_no_longer() {
        let walls = room();
        let field = Field::new(&walls, 0.05).unwrap();
        let place = Place {
            position: Vector2::new(1.5, 2.0),
            heading: 0.1,
        };
        let region = Region {
            middle: Place::HERE,
            reach: Vector2::repeat(1e7),
            turn: 0.2,
        };
        let points = seen_from(&place, &walls);
        assert!(super::Search::new(&field, &points, &region).squares.len() < 2000);
        let fits = field.search(&points, &region, 0.5, 0.95, 2);
        assert_eq!(fits.len(), 1, "{fits:?}");
        assert!((fits[0].place.position - place.position).norm() < 0.08);
    }

    #[test]
    fn nothing_fits_where_nothing_is() {
        let points = [Vector2::new(1.0, 0.0), Vector2::new(2.0, 0.0)];
        let field = Field::new(&[], 0.05).unwrap();
        assert_eq!(field.search(&points, &everywhere(&field), 0.1, 0.5, 3), []);
        let field = Field::new(&room(), 0.05).unwrap();
        assert_eq!(field.search(&[], &everywhere(&field), 0.1, 0.5, 3), []);
    }

    #[test]
    fn a_beam_goes_through_a_wall_if_it_ends_well_behind_it() {
        let wall: Vec<_> = (-40..=40)
            .map(|east| Vector2::new(2.0, f64::from(east) * 0.05))
            .collect();
        let field = Field::new(&wall, 0.05).unwrap();
        let is_through = |to: [f64; 2]| field.is_wall_between(Vector2::zeros(), Vector2::from(to));
        assert!(is_through([2.5, 0.0]) && is_through([2.9, 2.4]));
        assert!(
            !is_through([1.0, 0.0]) && !is_through([2.1, 0.5]) && !is_through([-3.0, 1.0]) && !is_through([0.0, 0.0])
        );
    }
}
