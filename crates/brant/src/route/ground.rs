//! Where a robot can drive.

use std::sync::Arc;

use crate::map::{Cell, OccupancyGrid};
use strapdown::nalgebra::{Vector2, try_convert};
use strapdown::uom::si::length::meter;

use crate::route::layer::{Layer, Rules};

/// Which cell is where.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Frame {
    pub(super) south_west: Vector2<f64>,
    /// The side of a cell, in metres.
    pub(super) cell: f64,
    pub(super) height: usize,
    pub(super) width: usize,
}

impl Frame {
    pub(super) fn of(map: &OccupancyGrid) -> Self {
        Self {
            south_west: map.south_west(),
            cell: map.config().cell.get::<meter>(),
            height: map.height(),
            width: map.width(),
        }
    }

    /// Its other corner.
    pub(super) fn north_east(&self) -> Vector2<f64> {
        self.south_west + Vector2::new(self.height as f64, self.width as f64) * self.cell
    }

    /// The same cells with as many more as it takes to have `room` metres around `place`. `None` if that would be more than `most`, or if
    /// the place isn't finite.
    pub(super) fn reaching(&self, place: Vector2<f64>, room: f64, most: usize) -> Option<Self> {
        let from = place - self.south_west;
        if !(from.x.is_finite() && from.y.is_finite()) {
            return None;
        }
        let cells =
            |metres: f64| try_convert::<f64, u32>(libm::ceil(metres / self.cell).clamp(0.0, f64::from(u32::MAX)));
        let count = |number: u32| usize::try_from(number).ok();
        // Beyond the first and the last row and column.
        let south = cells(room - from.x)?;
        let west = cells(room - from.y)?;
        let north = cells(from.x + room)?;
        let east = cells(from.y + room)?;
        let height = self.height.max(count(north)?).checked_add(count(south)?)?;
        let width = self.width.max(count(east)?).checked_add(count(west)?)?;
        let is_small = height.checked_mul(width).is_some_and(|cells| cells <= most);
        is_small.then(|| Self {
            south_west: self.south_west - Vector2::new(f64::from(south), f64::from(west)) * self.cell,
            height,
            width,
            ..*self
        })
    }

    /// The cells whose middles are at most `reach` metres to the north, south, east or west of the box around these points.
    pub(super) fn box_around(&self, points: &[Vector2<f64>], reach: f64) -> impl Iterator<Item = usize> {
        let empty = (Vector2::repeat(f64::INFINITY), Vector2::repeat(f64::NEG_INFINITY));
        let (least, most) = points
            .iter()
            .fold(empty, |(least, most): (Vector2<f64>, Vector2<f64>), point| {
                (least.inf(point), most.sup(point))
            });
        // One more to each side, so that rounding leaves none out.
        let number = |along: f64, most: usize| {
            let along = along.clamp(0.0, f64::from(u32::MAX));
            try_convert::<f64, usize>(along).unwrap_or(most).min(most)
        };
        let from = (least - self.south_west).add_scalar(-reach) / self.cell;
        let to = (most - self.south_west).add_scalar(reach) / self.cell;
        let rows = number(from.x - 1.0, self.height)..number(to.x + 2.0, self.height);
        let columns = number(from.y - 1.0, self.width)..number(to.y + 2.0, self.width);
        let width = self.width;
        rows.flat_map(move |row| {
            columns
                .clone()
                .map(move |column| row.saturating_mul(width).saturating_add(column))
        })
    }

    pub(super) fn index(&self, place: Vector2<f64>) -> Option<usize> {
        let at = (place - self.south_west) / self.cell;
        let number = |along: f64, most: usize| {
            let is_one = (0.0..f64::from(u32::MAX)).contains(&along);
            let number: usize = is_one.then(|| try_convert(along)).flatten()?;
            (number < most).then_some(number)
        };
        let (row, column) = (number(at.x, self.height)?, number(at.y, self.width)?);
        row.checked_mul(self.width)?.checked_add(column)
    }

    pub(super) fn row_and_column(&self, index: usize) -> (usize, usize) {
        let width = self.width.max(1);
        (
            index.checked_div(width).unwrap_or(0),
            index.checked_rem(width).unwrap_or(0),
        )
    }

    /// The cells to the north, south, east and west.
    pub(super) fn beside(&self, index: usize) -> [Option<usize>; 4] {
        let (_, column) = self.row_and_column(index);
        let cells = self.height.saturating_mul(self.width);
        [
            index.checked_add(self.width).filter(|index| *index < cells),
            index.checked_sub(self.width),
            index.checked_add(1).filter(|_| column.saturating_add(1) < self.width),
            index.checked_sub(1).filter(|_| column > 0),
        ]
    }

    /// The middle of a cell.
    pub(super) fn middle(&self, index: usize) -> Vector2<f64> {
        let (row, column) = self.row_and_column(index);
        self.south_west + Vector2::new(row as f64 + 0.5, column as f64 + 0.5) * self.cell
    }
}

/// Where a robot can drive, and how much room it has there.
#[derive(Clone, Debug)]
pub(super) struct Ground {
    frame: Frame,
    /// Whether something is in the cell, or nobody has seen it.
    is_taken: Vec<bool>,
    rules: Rules,
}

impl Ground {
    /// Everything that isn't free on the map is taken, also what nobody has seen and what a layer closes.
    pub(super) fn new(map: &OccupancyGrid, layers: &[Arc<dyn Layer>]) -> Self {
        let frame = Frame::of(map);
        let rules = Rules::of(layers, frame);
        let cells = map.cells().enumerate();
        Self {
            is_taken: cells
                .map(|(index, (_, cell))| cell != Cell::Free || rules.fastest(index) <= 0.0)
                .collect(),
            frame,
            rules,
        }
    }

    /// The same, but what nobody has seen is free. `frame` has all cells of the map, and may have more.
    pub(super) fn with_unseen(map: &OccupancyGrid, layers: &[Arc<dyn Layer>], frame: Frame) -> Self {
        let rules = Rules::of(layers, frame);
        let cells = frame.height.saturating_mul(frame.width);
        let open = Self {
            is_taken: (0..cells).map(|index| rules.fastest(index) <= 0.0).collect(),
            frame,
            rules,
        };
        open.without(map)
    }

    /// What the layers say.
    pub(super) const fn rules(&self) -> &Rules {
        &self.rules
    }

    #[cfg(test)]
    pub(super) fn of(frame: Frame, is_taken: Vec<bool>) -> Self {
        let rules = Rules::of(&[], frame);
        Self { frame, is_taken, rules }
    }

    /// The same without the places where `seen` has something.
    pub(super) fn without(mut self, seen: &OccupancyGrid) -> Self {
        let places = seen.cells().filter(|(_, cell)| *cell == Cell::Taken);
        for (place, _) in places {
            let index = self.frame.index(place);
            if let Some(is_taken) = index.and_then(|index| self.is_taken.get_mut(index)) {
                *is_taken = true;
            }
        }
        self
    }

    pub(super) const fn frame(&self) -> &Frame {
        &self.frame
    }

    /// How far it is from each cell to the next thing in the way, in metres.
    pub(super) fn clearance(&self) -> Vec<f64> {
        clearance(&self.frame, &self.is_taken)
    }
}

/// How far the middle of each cell is from the edge of the next taken one, about. What is outside the map counts as taken.
///
/// This is the exact distance transform of Felzenszwalb and Huttenlocher (2012): first along each column, then along each row.
fn clearance(frame: &Frame, is_taken: &[bool]) -> Vec<f64> {
    let (height, width) = (frame.height, frame.width);
    let far = (height as f64 + 2.0) * (height as f64 + 2.0) + (width as f64 + 2.0) * (width as f64 + 2.0);
    let mut squares: Vec<f64> = is_taken
        .iter()
        .map(|is_taken| if *is_taken { 0.0 } else { far })
        .collect();
    let mut line = Vec::new();
    let mut envelope = Envelope::default();
    for column in 0..width {
        line.clear();
        line.extend(squares.iter().skip(column).step_by(width).copied());
        envelope.fit(&line);
        let cells = squares.iter_mut().skip(column).step_by(width);
        for (row, cell) in cells.enumerate() {
            let row = row as f64;
            // The rows beside the map are taken.
            let edge = (row + 1.0).min(height as f64 - row);
            *cell = envelope.at(row).min(edge * edge);
        }
    }
    for cells in squares.chunks_mut(width.max(1)) {
        envelope.fit(cells);
        for (column, cell) in cells.iter_mut().enumerate() {
            let column = column as f64;
            let edge = (column + 1.0).min(width as f64 - column);
            *cell = envelope.at(column).min(edge * edge);
        }
    }
    let distance = |square: &f64| (libm::sqrt(*square) - 0.5).max(0.0) * frame.cell;
    squares.iter().map(distance).collect()
}

/// The lowest of many parabolas, each as `(x - place)² + height`.
#[derive(Debug, Default)]
struct Envelope {
    /// Those that are the lowest somewhere, from left to right: from where on, the place, and the height.
    parts: Vec<(f64, f64, f64)>,
    next: usize,
}

impl Envelope {
    /// One parabola for each number.
    fn fit(&mut self, heights: &[f64]) {
        self.parts.clear();
        self.next = 0;
        for (place, height) in heights.iter().enumerate() {
            let place = place as f64;
            let mut from = f64::NEG_INFINITY;
            while let Some((begin, other, other_height)) = self.parts.last() {
                // Where the two cross.
                from = ((height + place * place) - (other_height + other * other)) / (2.0 * (place - other));
                if from > *begin {
                    break;
                }
                self.parts.pop();
                from = f64::NEG_INFINITY;
            }
            self.parts.push((from, place, *height));
        }
    }

    /// The lowest one at `x`, which must not go back from call to call.
    fn at(&mut self, x: f64) -> f64 {
        while self
            .parts
            .get(self.next.saturating_add(1))
            .is_some_and(|(from, ..)| *from <= x)
        {
            self.next = self.next.saturating_add(1);
        }
        self.parts
            .get(self.next)
            .map_or(f64::INFINITY, |(_, place, height)| (x - place) * (x - place) + height)
    }
}

#[cfg(test)]
mod tests {
    use super::{Frame, clearance};
    use strapdown::nalgebra::Vector2;

    #[test]
    fn a_frame_grows_to_a_place_and_its_cells_stay_where_they_are() {
        let frame = Frame {
            south_west: Vector2::new(-3.0, 2.0),
            cell: 0.1,
            height: 40,
            width: 20,
        };
        // In the middle nothing has to be added.
        assert_eq!(frame.reaching(Vector2::new(-1.0, 3.0), 0.5, 1_000), Some(frame));
        assert_eq!(frame.reaching(Vector2::new(-1.0, 3.0), 0.5, 799), None);
        assert_eq!(frame.reaching(Vector2::new(f64::NAN, 3.0), 0.5, 1_000), None);
        for place in [[-9.0, 3.0], [9.0, 3.0], [0.0, -7.0], [0.0, 17.0], [20.0, 30.0]].map(Vector2::from) {
            let larger = frame.reaching(place, 2.0, 1_000_000).unwrap();
            for corner in [[1.95, 1.95], [-1.95, -1.95]].map(Vector2::from) {
                assert!(larger.index(place + corner).is_some(), "{place}");
            }
            let middle = frame.middle(333);
            let same = larger.index(middle).unwrap();
            assert!((larger.middle(same) - middle).norm() < 1e-9, "{place}");
        }
    }

    #[test]
    fn distances_are_as_by_looking_at_every_cell() {
        let frame = Frame {
            south_west: Vector2::new(-3.0, 2.0),
            cell: 0.1,
            height: 37,
            width: 23,
        };
        let taken = [40_usize, 41, 300, 555, 556, 700, 820];
        let is_taken: Vec<_> = (0..37 * 23).map(|index| taken.contains(&index)).collect();
        let found = clearance(&frame, &is_taken);
        for (index, found) in found.iter().enumerate() {
            let place = frame.middle(index);
            assert_eq!(frame.index(place), Some(index));
            let to_taken = taken.iter().map(|other| (frame.middle(*other) - place).norm());
            let (row, column) = frame.row_and_column(index);
            let edges = [row + 1, 37 - row, column + 1, 23 - column].map(|cells| cells as f64 * 0.1);
            let nearest = to_taken.chain(edges).fold(f64::INFINITY, f64::min);
            let expected = (nearest - 0.05).max(0.0);
            assert!((found - expected).abs() < 1e-6, "{index}: {found} {expected}");
        }
    }
}
