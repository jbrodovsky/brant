//! What is around a vehicle, and how large that is.

use std::io::Cursor;

use base64::Engine as _;
use base64::prelude::BASE64_STANDARD;
use brant::world::{Body, Footprint, Hill, Surroundings, Terrain};
use image::codecs::jpeg::JpegEncoder;
use image::imageops::{self, FilterType};
use serde::{Deserialize, Serialize};
use serde_json::Value;
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::f64::Length;
use strapdown::uom::si::length::meter;

use super::{are_finite, to_the_millimetre};

/// How many squares of its mesh a hill is wide.
const SQUARES: u32 = 24;
/// How many squares of its mesh real ground is long and wide at most.
const MOST_SQUARES_OF_THE_GROUND: usize = 160;
/// How many pixels the picture of the ground is long and wide at most.
const MOST_PIXELS: u32 = 2048;
/// How good that picture is as a JPEG, out of 100.
const QUALITY: u8 = 80;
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
    /// Real ground, if there is some. The ground is then level nowhere.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub terrain: Option<TerrainMesh>,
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

/// Real ground as heights on a grid, and a picture of what lies on it. Both are coarser than the files that they are from.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TerrainMesh {
    /// The south-west corner of the grid, north and east.
    pub south_west_m: [f64; 2],
    /// From one point to the next, to the north and to the east.
    pub step_m: [f64; 2],
    /// Row by row from the south, each from the west.
    pub heights_m: Vec<Vec<f64>>,
    /// A JPEG in Base64 that covers the grid, with the north at the top.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub picture_jpeg: Option<String>,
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
            hills: surroundings
                .hill
                .iter()
                .map(|hill| HillMesh::new(hill, surroundings))
                .collect(),
            terrain: surroundings.terrain.as_ref().map(TerrainMesh::from),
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
    /// The `hill` where it stands in its `surroundings`: on the terrain, if there is one.
    fn new(hill: &Hill, surroundings: &Surroundings) -> Self {
        let step = hill.width_m / f64::from(SQUARES);
        let south_west = Vector2::new(hill.north_m, hill.east_m) - Vector2::repeat(hill.width_m / 2.0);
        let height = |north: u32, east: u32| {
            let place = south_west + Vector2::new(f64::from(north), f64::from(east)) * step;
            surroundings.terrain_at(place) + hill.height_at(place)
        };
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

    fn is_finite(&self) -> bool {
        are_finite(self.south_west_m.iter().chain([&self.step_m])) && are_finite(self.heights_m.iter().flatten())
    }
}

impl VehicleShape {
    fn is_finite(&self) -> bool {
        are_finite(self.outline_m.iter().flatten().chain([&self.below_m, &self.above_m]))
    }
}

impl From<&Terrain> for TerrainMesh {
    fn from(terrain: &Terrain) -> Self {
        let squares = terrain.count().map(|count| count.min(MOST_SQUARES_OF_THE_GROUND));
        let [north, east] = squares;
        let along = |axis: usize, squares: usize| terrain.size_m.get(axis).map_or(0.0, |size| size / squares as f64);
        let step = [along(0, north), along(1, east)];
        let row = |row: usize| {
            let point = |column: usize| {
                let from_corner = Vector2::new(row as f64 * step[0], column as f64 * step[1]);
                to_the_millimetre(terrain.height_at(Vector2::from(terrain.south_west_m) + from_corner))
            };
            (0..=east).map(point).collect()
        };
        Self {
            south_west_m: terrain.south_west_m,
            step_m: step,
            heights_m: (0..=north).map(row).collect(),
            picture_jpeg: terrain.picture().and_then(as_text),
        }
    }
}

/// A picture as a JPEG in Base64. `None` if it has no pixels.
fn as_text(picture: &image::RgbImage) -> Option<String> {
    let [width, height] = [picture.width(), picture.height()].map(|side| side.min(MOST_PIXELS));
    let smaller = imageops::resize(picture, width, height, FilterType::Triangle);
    let mut jpeg = Cursor::new(Vec::new());
    let encoder = JpegEncoder::new_with_quality(&mut jpeg, QUALITY);
    smaller.write_with_encoder(encoder).ok()?;
    Some(BASE64_STANDARD.encode(jpeg.into_inner()))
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
