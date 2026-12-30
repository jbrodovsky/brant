//! Drives over a whole floor.

use strapdown::NavError;
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::angle::radian;
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length::meter;

use crate::driver::Limits;
use crate::error::check_positive;
use crate::ground::{Frame, Ground};
use crate::ways::Ways;
use crate::{Guide, RouteError, Stop};

/// A row goes on over so much floor that is done already, in metres, if there is more to do behind it.
const LONGEST_GAP: f64 = 0.5;
/// A tool reaches fewer cells than this to each side.
const MOST_REACH: i32 = 1 << 12;

/// Brings a tool over a whole floor, such as a brush or a sensor that looks down, and knows what is left.
///
/// The tool is in the middle of the robot. [`stops`](Self::stops) gives the ends of rows beside each other, for a [`Job`](crate::Job).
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
    /// What the tool can reach from there, and hasn't yet.
    is_left: Vec<bool>,
    /// How many cells it can reach.
    all: usize,
}

impl Coverage {
    /// For all of the floor that the robot of `guide` can get to from a place, north and east on the map in metres. It keeps out of
    /// what the layers of the guide close now.
    ///
    /// `tool` is how wide the tool is. Say some less than that, and the rows overlap.
    ///
    /// # Errors
    ///
    /// Returns [`RouteError::Number`] if the tool isn't wider than nothing or reaches farther to the side than the robot and the
    /// [`room`](crate::GuideConfig::room) that it keeps, and [`RouteError::StartTaken`] if the robot doesn't fit at `from`.
    pub fn new(guide: &Guide, tool: Length, from: Vector2<f64>) -> Result<Self, RouteError> {
        let (ground, limits) = guide.ground_and_limits();
        let half = tool.get::<meter>() / 2.0;
        check_positive(half, "width of the tool")?;
        let room = limits.radius + limits.room;
        if half > room {
            return Err(NavError::Invalid {
                what: "tool: wider than the robot and the room it keeps",
            }
            .into());
        }
        let ways = Ways::to(from, &ground, &limits).ok_or(RouteError::StartTaken)?;
        let clearance = ground.clearance();
        // A wall hardly ever ends where a cell does. With a cell more, the robot gets to every end of a row.
        let cell = ground.frame().cell;
        let fits: Vec<_> = clearance
            .iter()
            .enumerate()
            .map(|(index, clearance)| *clearance >= room + cell && ways.gets_to(index))
            .collect();
        let mut can_reach = Mask::new(*ground.frame(), vec![false; fits.len()]);
        let disc = can_reach.disc(half);
        for index in indices(&fits) {
            can_reach.set(index, &disc, true);
        }
        Ok(Self {
            all: indices(&can_reach.cells).count(),
            is_left: can_reach.cells,
            ground,
            limits,
            half,
            fits,
        })
    }

    /// The tool has been at this place, north and east in metres. Call it for each scan, while the tool works.
    pub fn pass(&mut self, place: Vector2<f64>) {
        let frame = *self.ground.frame();
        let mut left = Mask::new(frame, std::mem::take(&mut self.is_left));
        if let Some(index) = frame.index(place) {
            let disc = left.disc(self.half);
            left.set(index, &disc, false);
        }
        self.is_left = left.cells;
    }

    /// Which part of the floor that the tool can reach it has been over, from 0 to 1.
    pub fn done(&self) -> f64 {
        let left = indices(&self.is_left).count() as f64;
        1.0 - left / (self.all.max(1) as f64)
    }

    /// The middles of the cells of the map that the tool can reach and hasn't been over, north and east in metres.
    pub fn left(&self) -> impl Iterator<Item = Vector2<f64>> {
        indices(&self.is_left).map(|index| self.ground.frame().middle(index))
    }

    /// The ends of the rows over all that is left, in the order in which a robot at `from` should drive them.
    ///
    /// The rows run north or east, whichever takes fewer of them. Bits of less than half the size of the tool are left out, such as
    /// the corners where a round tool doesn't get. The next one is always the one that the robot gets to first. It
    /// looks over the whole map for each row, so this can take seconds.
    pub fn stops(&self, from: Vector2<f64>) -> Vec<Stop> {
        let [north, east] = [Along::North, Along::East].map(|along| self.rows(along));
        let rows = if north.len() < east.len() { north } else { east };
        self.in_order(rows, from)
    }

    /// Rows over all that is left. It goes from one side of the map to the other. Each row is as far on as it can be while it
    /// still takes along the first cell that is left.
    fn rows(&self, along: Along) -> Vec<[usize; 2]> {
        let frame = *self.ground.frame();
        let mut left = Mask::new(frame, self.is_left.clone());
        let disc = left.disc(self.half);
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
                if done.saturating_mul(2) >= disc.len() {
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

    /// Puts the rows in order: always the one next whose nearer end the robot gets to first.
    fn in_order(&self, mut rows: Vec<[usize; 2]>, from: Vector2<f64>) -> Vec<Stop> {
        let frame = self.ground.frame();
        let (mut at, mut stops) = (from, Vec::new());
        while let Some(ways) = Ways::to(at, &self.ground, &self.limits) {
            let ends = rows.iter().enumerate().flat_map(|(row, ends)| {
                let [back, ahead] = *ends;
                [(row, back, ahead), (row, ahead, back)]
            });
            let nearest = ends.min_by(|(_, one, _), (_, other, _)| ways.time_at(*one).total_cmp(&ways.time_at(*other)));
            let Some((row, near, far)) = nearest else { break };
            rows.swap_remove(row);
            let ends = [near, far].map(|index| frame.middle(index));
            at = frame.middle(far);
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
        }
        stops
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

    /// The cells that are no more than this many metres away to the north or south, and to the east or west, as offsets in rows
    /// and columns.
    fn square(&self, half: f64) -> Vec<(isize, isize)> {
        let most = self.cells_in(half);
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

    /// The cells whose middle is within this many metres, as offsets in rows and columns.
    fn disc(&self, radius: f64) -> Vec<(isize, isize)> {
        let most = self.cells_in(radius);
        self.square(radius)
            .into_iter()
            .filter(|(row, column)| libm::hypot(*row as f64, *column as f64) <= most)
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
