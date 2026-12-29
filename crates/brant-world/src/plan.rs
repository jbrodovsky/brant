//! Floor plans: the walls of a building, seen from above.

use std::path::Path;

use serde::Deserialize;
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::{angle, length};
use strapdown::{NavError, PlanarPose};

use crate::WorldError;
use crate::error::check_not_negative;
use crate::geometry::Wall;

/// The walls of a building on one floor, a good place to start from, and a way to see all of it.
///
/// # Files
///
/// A plan is a TOML file. All numbers are in metres, north and east of a point of your choice. Each entry of `walls` is a
/// line with any number of corners, and `way` has the places that a robot can visit one after the other, in straight lines:
///
/// ```
/// use brant_world::FloorPlan;
///
/// let plan = FloorPlan::from_toml(
///     r#"
///     name = "a room with a door to the north"
///     start = { north = 1.0, east = 1.5, heading_deg = 90.0 }
///     walls = [
///         [[4.0, 1.0], [4.0, 0.0], [0.0, 0.0], [0.0, 3.0], [4.0, 3.0], [4.0, 2.0]],
///     ]
///     way = [[3.0, 1.5]]
///     "#,
/// )?;
/// assert_eq!(plan.walls().len(), 5);
/// # Ok::<(), brant_world::WorldError>(())
/// ```
#[derive(Clone, Debug, PartialEq)]
pub struct FloorPlan {
    name: String,
    start: PlanarPose,
    walls: Vec<Wall>,
    way: Vec<Vector2<f64>>,
}

/// A plan as it is in a file.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct PlanFile {
    #[serde(default)]
    name: String,
    #[serde(default)]
    start: StartFile,
    walls: Vec<Vec<[f64; 2]>>,
    #[serde(default)]
    way: Vec<[f64; 2]>,
}

#[derive(Debug, Default, Deserialize)]
#[serde(deny_unknown_fields)]
struct StartFile {
    north: f64,
    east: f64,
    #[serde(default)]
    heading_deg: f64,
}

impl FloorPlan {
    /// A plan with these walls. `start` is only a suggestion for whoever puts a robot into it.
    ///
    /// # Errors
    ///
    /// Returns [`NavError::NonFinite`] if a number is a NaN or an infinity, and [`NavError::Invalid`] if there are no walls.
    pub fn new(name: impl Into<String>, start: PlanarPose, walls: Vec<Wall>) -> Result<Self, NavError> {
        if walls.is_empty() {
            return Err(NavError::Invalid {
                what: "floor plan: no walls",
            });
        }
        let corners = walls
            .iter()
            .flat_map(|wall| [wall.from.x, wall.from.y, wall.to.x, wall.to.y]);
        let numbers = corners.chain([start.north.value, start.east.value, start.heading.value]);
        for number in numbers {
            check_not_negative(number.abs(), "floor plan")?;
        }
        Ok(Self {
            name: name.into(),
            start,
            walls,
            way: Vec::new(),
        })
    }

    /// The same plan with a way through it: places north and east in metres.
    ///
    /// # Errors
    ///
    /// Returns [`NavError::NonFinite`] if a number is a NaN or an infinity.
    pub fn with_way(mut self, way: Vec<Vector2<f64>>) -> Result<Self, NavError> {
        for number in way.iter().flatten() {
            check_not_negative(number.abs(), "way through a floor plan")?;
        }
        self.way = way;
        Ok(self)
    }

    /// The same plan with another [`start`](Self::start).
    ///
    /// # Errors
    ///
    /// Returns [`NavError::NonFinite`] if a number is a NaN or an infinity.
    pub fn with_start(mut self, start: PlanarPose) -> Result<Self, NavError> {
        for number in [start.north.value, start.east.value, start.heading.value] {
            check_not_negative(number.abs(), "start on a floor plan")?;
        }
        self.start = start;
        Ok(self)
    }

    /// Reads a plan from the text of a TOML file.
    ///
    /// # Errors
    ///
    /// Returns [`WorldError::Toml`] if the text isn't such a plan, [`WorldError::Number`] if a wall has fewer than two corners, and
    /// otherwise the errors of [`new`](Self::new).
    pub fn from_toml(text: &str) -> Result<Self, WorldError> {
        let file: PlanFile = toml::from_str(text)?;
        if file.walls.iter().any(|corners| corners.len() < 2) {
            return Err(NavError::Invalid {
                what: "floor plan: a wall with fewer than two corners",
            }
            .into());
        }
        let start = PlanarPose {
            north: Length::new::<length::meter>(file.start.north),
            east: Length::new::<length::meter>(file.start.east),
            heading: Angle::new::<angle::degree>(file.start.heading_deg),
        };
        let walls = file.walls.iter().flat_map(|corners| {
            corners.iter().zip(corners.iter().skip(1)).map(|(from, to)| Wall {
                from: Vector2::from(*from),
                to: Vector2::from(*to),
            })
        });
        let way = file.way.into_iter().map(Vector2::from).collect();
        Ok(Self::new(file.name, start, walls.collect())?.with_way(way)?)
    }

    /// Reads a plan from a TOML file.
    ///
    /// # Errors
    ///
    /// Returns [`WorldError::Read`] if the file can't be read, and otherwise the errors of [`from_toml`](Self::from_toml).
    pub fn load(path: impl AsRef<Path>) -> Result<Self, WorldError> {
        let path = path.as_ref();
        let text = std::fs::read_to_string(path).map_err(|source| WorldError::Read {
            path: path.to_owned(),
            source,
        })?;
        Self::from_toml(&text)
    }

    /// An office floor of 16 by 11 m: six rooms with doors of 1 m along a corridor, and some furniture.
    ///
    /// # Errors
    ///
    /// None, unless the file that comes with this crate is broken.
    pub fn office() -> Result<Self, WorldError> {
        Self::from_toml(include_str!("../plans/office.toml"))
    }

    /// A corridor of 40 m with smooth walls. A lidar in the middle sees the two sides and nothing else, so nobody can tell
    /// from its scans how far the robot has come.
    ///
    /// # Errors
    ///
    /// None, unless the file that comes with this crate is broken.
    pub fn corridor() -> Result<Self, WorldError> {
        Self::from_toml(include_str!("../plans/corridor.toml"))
    }

    /// A corridor that goes round a block and ends where it begins, 44 m in all.
    ///
    /// # Errors
    ///
    /// None, unless the file that comes with this crate is broken.
    pub fn ring() -> Result<Self, WorldError> {
        Self::from_toml(include_str!("../plans/ring.toml"))
    }

    /// An office floor of 24 by 40 m: corridors of 2 m around two blocks and between them. Most of their walls are bare, and the
    /// long ones look alike but for a few cupboards. Its way goes round twice, 280 m in all.
    ///
    /// # Errors
    ///
    /// None, unless the file that comes with this crate is broken.
    pub fn floor() -> Result<Self, WorldError> {
        Self::from_toml(include_str!("../plans/floor.toml"))
    }

    /// What it is called.
    pub fn name(&self) -> &str {
        &self.name
    }

    /// A good place to start from.
    pub const fn start(&self) -> PlanarPose {
        self.start
    }

    /// The walls.
    pub fn walls(&self) -> &[Wall] {
        &self.walls
    }

    /// A way through the building that shows a robot all of it, north and east in metres. It begins at the start.
    pub fn way(&self) -> &[Vector2<f64>] {
        &self.way
    }
}
