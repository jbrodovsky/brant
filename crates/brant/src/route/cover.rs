//! Drives over a whole floor.

use strapdown::NavError;
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::angle::radian;
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length::meter;

use crate::route::driver::Limits;
use crate::route::error::check_positive;
use crate::route::ground::{Frame, Ground};
use crate::route::ways::Ways;
use crate::route::{Guide, RouteError, Stop};

/// A row goes on over so much floor that is done already, in metres, if there is more to do behind it.
const LONGEST_GAP: f64 = 0.5;
/// A tool reaches fewer cells than this to each side.
const MOST_REACH: i32 = 1 << 12;
/// Half the width of a tool has to be this many cells, so that it covers one from its middle.
const LEAST_HALF: f64 = 0.75;

/// Brings a tool over a whole floor, such as a brush or a sensor that looks down, and knows what is left.
///
/// The tool is in the middle of the robot, and round. [`stops`](Self::stops) gives the ends of rows beside each other, for a [`Job`](crate::route::Job).
/// Tell it with [`pass`](Self::pass) where the robot has been. If something was in the way, ask for the stops again later: they
/// only lead over what is left.
#[derive(Clone, Debug)]
pub struct Coverage {
    ground: Ground,
    limits: Limits,
    /// Half the width of the tool, in metres.
    half: f64,
    /// Where the robot can get to, and has all the room that it wants.
    fits: Vec<bool>,
    /// The corners of the cells that the tool has been over. A cell is done once all four of its corners are.
    swept: Corners,
    /// The cells that the tool can reach from there, and that aren't done yet.
    is_left: Vec<bool>,
    /// How many cells it can reach.
    all: usize,
}

impl Coverage {
    /// For all of the floor that the robot of `guide` can get to from a place, north and east on the map in metres. It keeps out of
    /// what the layers of the guide close now.
    ///
    /// `tool` is how wide the tool is. Only cells that it covers whole count, so the rows are a whole number of cells wide, and overlap by
    /// up to two cells: with a tool of 20 cm on cells of 5 cm, they are 15 cm apart.
    ///
    /// A robot that isn't round keeps as far from everything as if it were as large as its farthest corner. So it can turn at the end of
    /// each row.
    ///
    /// # Errors
    ///
    /// Returns [`RouteError::Number`] if the tool can't cover a cell of the map, for which it has to be 1.5 times as wide, if it reaches
    /// farther to the side than the robot and the [`room`](crate::route::GuideConfig::room) that it keeps, or if the guide keeps to lanes, as
    /// rows go over all of the floor. Returns [`RouteError::StartTaken`] if the robot doesn't fit at `from`.
    pub fn new(guide: &Guide, tool: Length, from: Vector2<f64>) -> Result<Self, RouteError> {
        let (ground, limits) = guide.ground_and_limits();
        let half = tool.get::<meter>() / 2.0;
        check_positive(half, "width of the tool")?;
        let cell = ground.frame().cell;
        let refused = |what| Err(NavError::Invalid { what }.into());
        if half > limits.radius + limits.room {
            return refused("tool: wider than the robot and the room it keeps");
        }
        if half < LEAST_HALF * cell {
            return refused("tool: too narrow for the cells of the map");
        }
        if guide.has_lanes() {
            return refused("guide: keeps to lanes, and rows go over all of the floor");
        }
        let ways = Ways::to(from, &ground, &limits).ok_or(RouteError::StartTaken)?;
        let clearance = ground.clearance();
        // A wall hardly ever ends where a cell does. With a cell more, the robot gets to every end of a row.
        let room = limits.outline.largest() + limits.room;
        let fits: Vec<_> = clearance
            .iter()
            .enumerate()
            .map(|(index, clearance)| *clearance >= room + cell && ways.gets_to(index))
            .collect();
        let frame = *ground.frame();
        let mut can_reach = Corners::new(frame);
        for index in indices(&fits) {
            can_reach.sweep(frame.middle(index), half);
        }
        let is_left: Vec<_> = (0..fits.len()).map(|index| can_reach.is_done(index)).collect();
        Ok(Self {
            all: indices(&is_left).count(),
            is_left,
            swept: Corners::new(frame),
            ground,
            limits,
            half,
            fits,
        })
    }

    /// The tool has been at this place, north and east in metres. Call it for each scan, while the tool works.
    pub fn pass(&mut self, place: Vector2<f64>) {
        for index in self.swept.sweep(place, self.half) {
            if self.swept.is_done(index)
                && let Some(is_left) = self.is_left.get_mut(index)
            {
                *is_left = false;
            }
        }
    }

    /// Which part of the floor that the tool can reach it has been over, from 0 to 1.
    ///
    /// It hardly ever gets to 1, as [`stops`](Self::stops) leaves out small bits. It is over when that gives none.
    pub fn done(&self) -> f64 {
        let left = indices(&self.is_left).count() as f64;
        1.0 - left / (self.all.max(1) as f64)
    }

    /// The middles of the cells of the map that the tool can reach and hasn't been over, north and east in metres.
    ///
    /// The small bits that [`stops`](Self::stops) leaves out stay here.
    pub fn left(&self) -> impl Iterator<Item = Vector2<f64>> {
        indices(&self.is_left).map(|index| self.ground.frame().middle(index))
    }

    /// The ends of the rows over all that is left, in the order in which a robot at `from` should drive them.
    ///
    /// The rows run north or east, whichever takes fewer of them. Bits of less than half the size of the tool are left out, such as
    /// the corners where a round tool doesn't get. The next one is always the one that the robot gets to first. It
    /// looks over the whole map for each row, so this can take seconds.
    ///
    /// None are given if nothing is left that the robot can get to from there. What it can't get to stays in [`left`](Self::left).
    ///
    /// # Errors
    ///
    /// Returns [`RouteError::StartTaken`] if the robot doesn't fit at `from`, by the map and the layers.
    pub fn stops(&self, from: Vector2<f64>) -> Result<Vec<Stop>, RouteError> {
        let [north, east] = [Along::North, Along::East].map(|along| self.rows(along));
        let rows = if north.len() < east.len() { north } else { east };
        self.in_order(rows, from).ok_or(RouteError::StartTaken)
    }

    /// Rows over all that is left. It goes from one side of the map to the other. Each row is as far on as it can be while it
    /// still takes along the first cell that is left.
    fn rows(&self, along: Along) -> Vec<[usize; 2]> {
        let frame = *self.ground.frame();
        let mut left = Mask::new(frame, self.is_left.clone());
        let disc = left.disc(self.half);
        // Half of how many cells are as large as the tool.
        let worth_it = std::f64::consts::PI * (self.half / frame.cell).powi(2) / 2.0;
        // A row counts as done to its corners, where a round tool doesn't get. Else each of them would get a row of its own.
        let square = left.square(self.half);
        let mut rows = Vec::new();
        for index in along.all(&frame) {
            // The row that takes this cell along isn't always the first one that is laid from here.
            while left.is_set(index)
                && let Some(middle) = self.next_place(index, along, &left, &disc)
            {
                let back = self.end(middle, along, -1, &left, &square);
                let ahead = self.end(middle, along, 1, &left, &square);
                let done = left.clear_row([back, ahead], along, &square);
                if done as f64 >= worth_it {
                    rows.push([back, ahead]);
                }
            }
        }
        rows
    }

    /// Where the next row begins: where the tool reaches a cell that is left and is beside this one or farther along, and the
    /// robot is as far on across the rows as it can be. Then the rows don't overlap more than they must.
    fn next_place(&self, from: usize, along: Along, left: &Mask, disc: &[(isize, isize)]) -> Option<usize> {
        let frame = self.ground.frame();
        let line = std::iter::successors(Some(from), |index| along.step(frame, *index, 1));
        let places = line
            .filter(|index| left.is_set(*index))
            .filter_map(|index| self.place_for(index, along, disc));
        // The first of the best ones.
        let best = places.reduce(|best, next| if next.0 < best.0 { next } else { best });
        best.map(|(.., place)| place)
    }

    /// Where the robot has to be for the tool to reach this cell: the farthest on across the rows, and of those the nearest along
    /// them. The numbers before it are the less the better.
    fn place_for(&self, index: usize, along: Along, disc: &[(isize, isize)]) -> Option<(isize, usize, usize)> {
        let frame = self.ground.frame();
        let places = disc.iter().filter_map(|(row, column)| {
            let place = offset(frame, index, *row, *column)?;
            let fits = self.fits.get(place).copied().unwrap_or(false);
            let (across, aside) = along.across_and_along(*row, *column);
            fits.then_some((across.saturating_neg(), aside.unsigned_abs(), place))
        });
        places.min()
    }

    /// How far a row goes from here in one direction: as long as the robot fits, and there is something left for the tool.
    fn end(&self, from: usize, along: Along, step: isize, left: &Mask, square: &[(isize, isize)]) -> usize {
        let frame = self.ground.frame();
        let (mut end, mut at, mut gap) = (from, from, 0.0);
        while let Some(next) = along.step(frame, at, step)
            && self.fits.get(next).copied().unwrap_or(false)
            && gap < LONGEST_GAP
        {
            at = next;
            if left.has_any(at, along, square) {
                (end, gap) = (at, 0.0);
            } else {
                gap += frame.cell;
            }
        }
        end
    }

    /// Puts the rows in order: always the one next whose nearer end the robot gets to first. Leaves out those that it can't get to, and
    /// gives `None` if it doesn't fit at `from`.
    fn in_order(&self, mut rows: Vec<[usize; 2]>, from: Vector2<f64>) -> Option<Vec<Stop>> {
        let frame = self.ground.frame();
        let mut stops = Vec::new();
        let mut ways = Ways::to(from, &self.ground, &self.limits)?;
        rows.retain(|ends| ends.iter().any(|end| ways.gets_to(*end)));
        loop {
            let ends = rows.iter().enumerate().flat_map(|(row, ends)| {
                let [back, ahead] = *ends;
                [(row, back, ahead), (row, ahead, back)]
            });
            let nearest = ends.min_by(|(_, one, _), (_, other, _)| ways.time_at(*one).total_cmp(&ways.time_at(*other)));
            let Some((row, near, far)) = nearest else { break };
            rows.swap_remove(row);
            let ends = [near, far].map(|index| frame.middle(index));
            // It turns to the row before it begins, so that it drives it straight.
            let along = ends[1] - ends[0];
            let heading = (near != far).then(|| Angle::new::<radian>(along.y.atan2(along.x)));
            stops.push(Stop {
                place: ends[0],
                heading,
            });
            if near != far {
                stops.push(Stop {
                    place: ends[1],
                    heading,
                });
            }
            // The robot fits at each end of a row.
            let Some(next) = Ways::to(frame.middle(far), &self.ground, &self.limits) else {
                break;
            };
            ways = next;
        }
        Some(stops)
    }
}

/// Which way rows run.
#[derive(Clone, Copy, Debug)]
enum Along {
    North,
    East,
}

impl Along {
    /// All cells, row by row.
    fn all(self, frame: &Frame) -> impl Iterator<Item = usize> {
        let (height, width) = (frame.height, frame.width);
        let (rows, columns) = match self {
            Self::North => (width, height),
            Self::East => (height, width),
        };
        (0..rows).flat_map(move |across| {
            (0..columns).map(move |along| match self {
                Self::North => along.saturating_mul(width).saturating_add(across),
                Self::East => across.saturating_mul(width).saturating_add(along),
            })
        })
    }

    /// An offset in rows and columns of the map, as one across the rows of the robot and one along them.
    const fn across_and_along(self, row: isize, column: isize) -> (isize, isize) {
        match self {
            Self::North => (column, row),
            Self::East => (row, column),
        }
    }

    /// The next cell of a row.
    fn step(self, frame: &Frame, index: usize, step: isize) -> Option<usize> {
        match self {
            Self::North => offset(frame, index, step, 0),
            Self::East => offset(frame, index, 0, step),
        }
    }
}

/// The cell that is so many rows and columns away, if it is on the map.
fn offset(frame: &Frame, index: usize, row: isize, column: isize) -> Option<usize> {
    let (from_row, from_column) = frame.row_and_column(index);
    let row = from_row.checked_add_signed(row).filter(|row| *row < frame.height)?;
    let column = from_column
        .checked_add_signed(column)
        .filter(|column| *column < frame.width)?;
    row.checked_mul(frame.width)?.checked_add(column)
}

/// The numbers of the cells that are set.
fn indices(cells: &[bool]) -> impl Iterator<Item = usize> {
    cells
        .iter()
        .enumerate()
        .filter_map(|(index, is_set)| is_set.then_some(index))
}

/// Which corners of the cells of a map something has been over.
#[derive(Clone, Debug)]
struct Corners {
    /// Of the corners: there is one more of them than cells, in each row and in each column.
    frame: Frame,
    is_done: Vec<bool>,
}

impl Corners {
    fn new(cells: Frame) -> Self {
        let frame = Frame {
            south_west: cells.south_west.add_scalar(-cells.cell / 2.0),
            height: cells.height.saturating_add(1),
            width: cells.width.saturating_add(1),
            ..cells
        };
        Self {
            is_done: vec![false; frame.height.saturating_mul(frame.width)],
            frame,
        }
    }

    /// Takes the corners that are within this many metres of a place, and gives the numbers of the cells around them.
    fn sweep(&mut self, place: Vector2<f64>, radius: f64) -> Vec<usize> {
        let frame = self.frame;
        let mut beside = Vec::new();
        for corner in frame.box_around(&[place], radius) {
            // A little more, so that rounding leaves none out.
            let is_near = (frame.middle(corner) - place).norm() <= radius + 1e-9;
            if is_near && let Some(is_done @ false) = self.is_done.get_mut(corner) {
                *is_done = true;
                beside.extend(self.cells_beside(corner));
            }
        }
        beside
    }

    /// The numbers of the cells that have this corner.
    fn cells_beside(&self, corner: usize) -> impl Iterator<Item = usize> + use<> {
        let (row, column) = self.frame.row_and_column(corner);
        let last = (self.frame.height.saturating_sub(1), self.frame.width.saturating_sub(1));
        let cells = [(0, 0), (0, 1), (1, 0), (1, 1)].map(|(down, left)| {
            let row = row.checked_sub(down).filter(|row| *row < last.0)?;
            let column = column.checked_sub(left).filter(|column| *column < last.1)?;
            row.checked_mul(last.1)?.checked_add(column)
        });
        cells.into_iter().flatten()
    }

    /// Whether all corners of the cell with this number are taken.
    fn is_done(&self, cell: usize) -> bool {
        let cells = self.frame.width.saturating_sub(1).max(1);
        let (row, column) = (cell.checked_div(cells), cell.checked_rem(cells));
        let first = row
            .unwrap_or(0)
            .saturating_mul(self.frame.width)
            .saturating_add(column.unwrap_or(0));
        let corners = [(0, 0), (0, 1), (1, 0), (1, 1)].map(|(row, column)| offset(&self.frame, first, row, column));
        let is_done = |corner: &Option<usize>| corner.and_then(|corner| self.is_done.get(corner)).copied();
        corners.iter().all(|corner| is_done(corner).unwrap_or(false))
    }
}

/// Some of the cells of a map.
#[derive(Debug)]
struct Mask {
    frame: Frame,
    cells: Vec<bool>,
}

impl Mask {
    const fn new(frame: Frame, cells: Vec<bool>) -> Self {
        Self { frame, cells }
    }

    /// The cells of which all is within this many metres to the north or south, and to the east or west, of the middle of one, as offsets
    /// in rows and columns.
    fn square(&self, half: f64) -> Vec<(isize, isize)> {
        let most = self.cells_in(half) - 0.5;
        let reach = (1..MOST_REACH).take_while(|cells| f64::from(*cells) <= most).count();
        let reach = isize::try_from(reach).unwrap_or(0);
        let all = move || reach.saturating_neg()..=reach;
        all().flat_map(|row| all().map(move |column| (row, column))).collect()
    }

    /// Clears these cells around each cell of a row, and gives how many were set.
    fn clear_row(&mut self, [back, ahead]: [usize; 2], along: Along, cells: &[(isize, isize)]) -> usize {
        let frame = self.frame;
        let row = std::iter::successors(Some(back), |index| {
            (*index != ahead).then(|| along.step(&frame, *index, 1)).flatten()
        });
        row.map(|index| self.set(index, cells, false)).sum()
    }

    /// How many cells this many metres are, and a little more, so that rounding doesn't leave out the last cell.
    fn cells_in(&self, length: f64) -> f64 {
        length / self.frame.cell + 1e-6
    }

    /// The cells of which all is within this many metres of the middle of one, as offsets in rows and columns.
    fn disc(&self, radius: f64) -> Vec<(isize, isize)> {
        let most = self.cells_in(radius);
        self.square(radius)
            .into_iter()
            .filter(|(row, column)| {
                let corner = [row, column].map(|cells| cells.unsigned_abs() as f64 + 0.5);
                libm::hypot(corner[0], corner[1]) <= most
            })
            .collect()
    }

    fn is_set(&self, index: usize) -> bool {
        self.cells.get(index).copied().unwrap_or(false)
    }

    /// Sets these cells around one, and gives how many of them it changed.
    fn set(&mut self, middle: usize, cells: &[(isize, isize)], to: bool) -> usize {
        let mut changed = 0_usize;
        for (row, column) in cells {
            let index = offset(&self.frame, middle, *row, *column);
            if let Some(cell) = index.and_then(|index| self.cells.get_mut(index))
                && *cell != to
            {
                *cell = to;
                changed = changed.saturating_add(1);
            }
        }
        changed
    }

    /// Whether any of these cells is set straight across the row.
    fn has_any(&self, middle: usize, along: Along, cells: &[(isize, isize)]) -> bool {
        cells
            .iter()
            .filter(|(row, column)| along.across_and_along(*row, *column).1 == 0)
            .filter_map(|(row, column)| offset(&self.frame, middle, *row, *column))
            .any(|index| self.is_set(index))
    }
}
