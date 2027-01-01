//! What a lidar has seen, and the map that has come of it.

use brant::map::{Cell, OccupancyGrid, ScanPoints};
use serde::{Deserialize, Serialize};
use strapdown::PlanarPose;
use strapdown::nalgebra::{Rotation2, Vector2};
use strapdown::uom::si::angle::radian;
use strapdown::uom::si::length::meter;

use super::{are_finite, to_the_millimetre};

/// A map, as one letter for each of its square cells.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MapCells {
    /// The south-west corner of the map, north and east.
    pub south_west_m: [f64; 2],
    /// The side of a cell.
    pub cell_m: f64,
    /// Row by row from the south, each from the west: `#` is taken, `.` is free, and `?` is unknown.
    pub rows: Vec<String>,
}

/// Where the beams of one scan ended, on the map.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ScannedPoints {
    /// North and east of each. The motion of the robot during the scan is taken out.
    pub points_m: Vec<[f64; 2]>,
}

impl MapCells {
    pub(super) fn is_finite(&self) -> bool {
        are_finite(self.south_west_m.iter().chain([&self.cell_m]))
    }
}

impl From<&OccupancyGrid> for MapCells {
    fn from(map: &OccupancyGrid) -> Self {
        let letters: Vec<char> = map.cells().map(|(_, cell)| letter(cell)).collect();
        Self {
            south_west_m: map.south_west().into(),
            cell_m: map.config().cell.get::<meter>(),
            rows: letters
                .chunks(map.width().max(1))
                .map(|row| row.iter().collect())
                .collect(),
        }
    }
}

const fn letter(cell: Cell) -> char {
    match cell {
        Cell::Taken => '#',
        Cell::Free => '.',
        Cell::Unknown => '?',
    }
}

impl ScannedPoints {
    pub(super) fn is_finite(&self) -> bool {
        are_finite(self.points_m.iter().flatten())
    }

    /// These `points`, which a robot has seen that was at `pose` when the scan was over.
    pub fn new(points: &ScanPoints, pose: &PlanarPose) -> Self {
        let place = Vector2::new(pose.north.get::<meter>(), pose.east.get::<meter>());
        let turned = Rotation2::new(pose.heading.get::<radian>());
        let on_the_map = |point: &Vector2<f64>| {
            let point = place + turned * point;
            [point.x, point.y].map(to_the_millimetre)
        };
        Self {
            points_m: points.points().iter().map(on_the_map).collect(),
        }
    }
}
