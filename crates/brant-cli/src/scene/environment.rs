//! What is around a vehicle, and how large that is.

use brant_world::{Body, Footprint, Hill, Surroundings};
use serde::{Deserialize, Serialize};
use serde_json::Value;
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::f64::Length;
use strapdown::uom::si::length::meter;

use super::{are_finite, to_the_millimetre};

/// How many squares of its mesh a hill is wide.
const SQUARES: u32 = 24;
/// How many corners stand for a round vehicle.
const CORNERS_OF_A_ROUND_ONE: u32 = 16;

/// What is around the vehicle, and how large that is.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Environment {
    /// Everything that a file of surroundings can have, with the same names, and the walls of the floor plan of a robot. A wall
    /// without a height is as high as it needs to be.
    ///
    /// This is as it stands in the log. A newer Brant may have more in it than [`Surroundings`] can read, which refuse a key that they
    /// don't know.
    pub surroundings: Value,
    /// The surface of each hill, in their order. The ground around them is level, at the height zero.
    pub hills: Vec<HillMesh>,
    /// The height of the still water, if the vehicle is a boat.
    pub water_level_m: Option<f64>,
    /// How large the vehicle is.
    pub body: VehicleShape,
}

/// The surface of a hill, as heights on a square grid.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct HillMesh {
    /// The south-west corner of the grid, north and east.
    pub south_west_m: [f64; 2],
    /// From one point to the next.
    pub step_m: f64,
    /// Row by row from the south, each from the west.
    pub heights_m: Vec<Vec<f64>>,
}

/// The room that a vehicle takes up, around the point that its position is for.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct VehicleShape {
    /// Its outline from above, as corners ahead and to the right.
    pub outline_m: Vec<[f64; 2]>,
    /// How far it reaches down.
    pub below_m: f64,
    /// How far it reaches up.
    pub above_m: f64,
}

impl Environment {
    /// These `surroundings` of a vehicle that is as large as `body`, and that is on water with its still surface at this height if it
    /// is a boat.
    pub fn new(surroundings: &Surroundings, water_level_m: Option<f64>, body: &Body) -> Self {
        Self {
            hills: surroundings.hill.iter().map(HillMesh::from).collect(),
            // Without them, `is_finite` says no.
            surroundings: serde_json::to_value(surroundings).unwrap_or_default(),
            water_level_m,
            body: body.into(),
        }
    }

    pub(super) fn is_finite(&self) -> bool {
        has_no_null(&self.surroundings)
            && self.hills.iter().all(HillMesh::is_finite)
            && are_finite(&self.water_level_m)
            && self.body.is_finite()
    }
}

/// Whether nothing is `null`, as a number is that isn't finite. The surroundings leave out what they don't have.
fn has_no_null(value: &Value) -> bool {
    match value {
        Value::Null => false,
        Value::Array(values) => values.iter().all(has_no_null),
        Value::Object(fields) => fields.values().all(has_no_null),
        _ => true,
    }
}

impl HillMesh {
    fn is_finite(&self) -> bool {
        are_finite(self.south_west_m.iter().chain([&self.step_m])) && are_finite(self.heights_m.iter().flatten())
    }
}

impl VehicleShape {
    fn is_finite(&self) -> bool {
        are_finite(self.outline_m.iter().flatten().chain([&self.below_m, &self.above_m]))
    }
}

impl From<&Hill> for HillMesh {
    fn from(hill: &Hill) -> Self {
        let step = hill.width_m / f64::from(SQUARES);
        let south_west = Vector2::new(hill.north_m, hill.east_m) - Vector2::repeat(hill.width_m / 2.0);
        let height =
            |north: u32, east: u32| hill.height_at(south_west + Vector2::new(f64::from(north), f64::from(east)) * step);
        let row = |north| {
            (0..=SQUARES)
                .map(|east| to_the_millimetre(height(north, east)))
                .collect()
        };
        Self {
            south_west_m: south_west.into(),
            step_m: step,
            heights_m: (0..=SQUARES).map(row).collect(),
        }
    }
}

impl From<&Body> for VehicleShape {
    fn from(body: &Body) -> Self {
        Self {
            outline_m: outline(&body.footprint),
            below_m: body.below.get::<meter>(),
            above_m: body.above.get::<meter>(),
        }
    }
}

fn outline(footprint: &Footprint) -> Vec<[f64; 2]> {
    match footprint {
        Footprint::Round(radius) => {
            let (radius, step) = (
                radius.get::<meter>(),
                std::f64::consts::TAU / f64::from(CORNERS_OF_A_ROUND_ONE),
            );
            let corner = |number: u32| {
                let (right, ahead) = (step * f64::from(number)).sin_cos();
                [ahead, right].map(|part| to_the_millimetre(radius * part))
            };
            (0..CORNERS_OF_A_ROUND_ONE).map(corner).collect()
        }
        Footprint::Box { ahead, aside } => {
            let [ahead, aside] = in_meters([*ahead, *aside]);
            vec![[ahead, aside], [-ahead, aside], [-ahead, -aside], [ahead, -aside]]
        }
    }
}

fn in_meters([ahead, aside]: [Length; 2]) -> [f64; 2] {
    [ahead.get::<meter>(), aside.get::<meter>()]
}

/// How far the surface of the water is recorded on each side of the vehicle, in steps of [`WATER_STEP`].
const WATER_STEPS: i32 = 10;
/// From one point of the surface to the next, in metres. The waves of a light breeze are 14 m long.
const WATER_STEP: f64 = 2.0;

/// The surface of the water around the vehicle, as heights on a square grid. With waves, it is another one all the time.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct WaterSurface {
    /// The south-west corner of the grid, north and east. It moves with the vehicle, by whole steps.
    pub south_west_m: [f64; 2],
    /// From one point to the next.
    pub step_m: f64,
    /// Row by row from the south, each from the west.
    pub heights_m: Vec<Vec<f64>>,
}

impl WaterSurface {
    /// The surface around `place`, north and east in metres. `height_at` says how high it is at each of its points.
    ///
    /// # Errors
    ///
    /// Returns the first error of `height_at`.
    pub fn around<E>(place: Vector2<f64>, height_at: impl Fn(Vector2<f64>) -> Result<f64, E>) -> Result<Self, E> {
        let middle = place.map(|along| (along / WATER_STEP).round() * WATER_STEP);
        let point = |north: i32, east: i32| middle + Vector2::new(f64::from(north), f64::from(east)) * WATER_STEP;
        let steps = -WATER_STEPS..=WATER_STEPS;
        let row = |north| {
            let heights = steps
                .clone()
                .map(|east| height_at(point(north, east)).map(to_the_millimetre));
            heights.collect::<Result<Vec<_>, _>>()
        };
        Ok(Self {
            south_west_m: point(-WATER_STEPS, -WATER_STEPS).into(),
            step_m: WATER_STEP,
            heights_m: steps.clone().map(row).collect::<Result<_, _>>()?,
        })
    }

    pub(super) fn is_finite(&self) -> bool {
        are_finite(self.south_west_m.iter().chain([&self.step_m])) && are_finite(self.heights_m.iter().flatten())
    }
}
