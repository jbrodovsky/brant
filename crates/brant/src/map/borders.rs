//! The walls of a map, from its cells.

use strapdown::nalgebra::Vector2;
use strapdown::uom::si::length::meter;

use crate::map::grid::{Cell, OccupancyGrid};
use crate::map::surfaces::{Surface, Surfaces, surface_through};

/// Which way a wall runs is found from the taken cells within this many cells.
const PIECE: f64 = 4.0;
/// Cells that face the room at more than this angle to each other aren't of one wall. This is its cosine.
const SAME_SIDE: f64 = 0.5;

/// A taken cell beside a free one: its middle, and the direction to the free ones.
#[derive(Clone, Copy, Debug)]
struct Border {
    middle: Vector2<f64>,
    facing: Vector2<f64>,
}

/// The middles of all taken cells beside a free one, and the pieces of wall through them.
pub(super) fn walls_of(map: &OccupancyGrid) -> (Vec<Vector2<f64>>, Vec<Surface>) {
    let side = map.config().cell.get::<meter>();
    let borders: Vec<_> = borders(map, side).collect();
    let as_surfaces: Vec<_> = borders
        .iter()
        .map(|border| Surface {
            point: border.middle,
            normal: border.facing,
        })
        .collect();
    let sorted = Surfaces::new(&as_surfaces);
    let reach = (PIECE + 0.5) * side;
    let pieces = borders.iter().filter_map(|border| {
        let beside = sorted.within(border.middle, reach.min(sorted.side()));
        let group = beside.filter(|(other, _)| other.normal.dot(&border.facing) > SAME_SIDE);
        surface_through(border.middle, group.map(|(other, _)| other.point))
    });
    let pieces = pieces.collect();
    (borders.into_iter().map(|border| border.middle).collect(), pieces)
}

fn borders(map: &OccupancyGrid, side: f64) -> impl Iterator<Item = Border> + '_ {
    let taken = map.cells().filter(|(_, cell)| *cell == Cell::Taken);
    taken.filter_map(move |(middle, _)| {
        let around =
            (-1_i32..=1).flat_map(|north| (-1_i32..=1).map(move |east| Vector2::new(north, east).map(f64::from)));
        let free = around.filter(|step| map.cell_at(middle + step * side) == Cell::Free);
        let facing = free.fold(Vector2::zeros(), |sum, step| sum + step);
        let facing = facing.try_normalize(1e-9)?;
        Some(Border { middle, facing })
    })
}
