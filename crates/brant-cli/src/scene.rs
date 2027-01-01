//! What a log has for whoever draws a flight, a drive or a trip: what stands around the vehicle, where it may not go, where it should
//! go, and what its lidar has seen.
//!
//! Each [`SceneRecord`] is a [`LogItem::Extra`], which a replay passes over. The channels are:
//!
//! | Channel | Has | When |
//! | --- | --- | --- |
//! | `/extra/environment` | An [`Environment`] | Once, at the start |
//! | `/extra/fences` | The [`FenceVolumes`] | At the start, if there are any |
//! | `/extra/mission` | The [`PlannedPath`] | When the vehicle is armed for it, or a robot gets its goals |
//! | `/extra/way` | The [`PlannedWay`] | Every second while a robot drives to a goal, and once it has none |
//! | `/extra/water` | The [`WaterSurface`] around a boat | Every 0.2 s if there are waves |
//! | `/extra/map` | The [`MapCells`] | Every 2 s while the map changes |
//! | `/extra/points` | The [`ScannedPoints`] | With each scan |
//! | `/extra/camera` | A [`TakenPicture`] | With each picture of a camera |
//!
//! Where the vehicle is, the log has as its truth and its solutions, and what it is steered to on `/extra/path`.
//!
//! # Where it is
//!
//! Every record has a [`Frame`] of its own, since a mission begins where the vehicle believes that it is, which isn't quite where the
//! world has its origin. Places are so many metres north and east of the origin of that frame, and heights are above it.
//!
//! # Versions
//!
//! Each record has the [`VERSION`] of its fields. A program must refuse a newer one than it knows, as [`SceneRecord::from_item`] does.
//! New fields that can be passed over don't count it up, and new keys of the surroundings don't either.

use serde::{Deserialize, Serialize, ser};
use serde_json::{Map, Value};
use strapdown::uom::si::f64::Length;
use strapdown::uom::si::length::meter;
use strapdown::{Micros, TangentPlane, Vec3};
use strapdown_cli::log::LogItem;

mod camera;
mod environment;
mod map;
mod plans;

pub use camera::TakenPicture;
pub use environment::{Environment, HillMesh, TerrainMesh, VehicleShape, WaterSurface};
pub use map::{MapCells, ScannedPoints};
pub use plans::{FenceVolume, FenceVolumes, ItemKind, PlannedItem, PlannedPath, PlannedWay};

/// The version of the records that this program writes.
pub const VERSION: u32 = 1;

/// Where a record has its origin, and how its axes point.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Frame {
    /// The origin, in the coordinates that all positions of the log have: fixed to the Earth, or those of a local frame.
    pub origin_m: [f64; 3],
    /// What turns north, east and down into those coordinates, as a quaternion with the real part first.
    pub axes_wxyz: [f64; 4],
}

impl From<&TangentPlane> for Frame {
    fn from(plane: &TangentPlane) -> Self {
        let origin = plane.to_ecef(&Vec3::zeros()).get::<meter>();
        let rotation = plane.axes();
        let axes = rotation.raw().quaternion();
        Self {
            origin_m: origin.into(),
            axes_wxyz: [axes.w, axes.i, axes.j, axes.k],
        }
    }
}

/// Something to draw. The [module](self) says when a log has which.
#[derive(Clone, Debug, PartialEq)]
pub enum SceneRecord {
    /// What is around the vehicle, and how large that is.
    Environment(Environment),
    /// Where it may not go.
    Fences(FenceVolumes),
    /// Where it should go.
    Mission(PlannedPath),
    /// The way that a robot has in mind to its next goal.
    Way(PlannedWay),
    /// The water around it.
    Water(WaterSurface),
    /// The map that it makes, or has.
    Map(MapCells),
    /// What its lidar has seen.
    Points(ScannedPoints),
    /// What its camera has seen.
    Camera(TakenPicture),
}

/// The fields of the JSON object that every record has.
#[derive(Serialize, Deserialize)]
struct Fields<R> {
    version: u32,
    frame: Frame,
    #[serde(flatten)]
    record: R,
}

impl SceneRecord {
    /// What the name of its channel has after `/extra/`.
    pub const fn name(&self) -> &'static str {
        match self {
            Self::Environment(_) => ENVIRONMENT,
            Self::Fences(_) => FENCES,
            Self::Mission(_) => MISSION,
            Self::Way(_) => WAY,
            Self::Water(_) => WATER,
            Self::Map(_) => MAP,
            Self::Points(_) => POINTS,
            Self::Camera(_) => CAMERA,
        }
    }

    /// The record for a log, with its places in this `frame`.
    ///
    /// # Errors
    ///
    /// Returns an error if one of the numbers is not finite, since JSON has no such number.
    pub fn to_item(&self, time: Micros, frame: Frame) -> Result<LogItem, serde_json::Error> {
        // `serde_json` would write `null` for such a number.
        if !(are_finite(&frame.origin_m) && are_finite(&frame.axes_wxyz) && self.is_finite()) {
            return Err(ser::Error::custom("a number is not finite"));
        }
        let fields = match self {
            Self::Environment(record) => fields(frame, record),
            Self::Fences(record) => fields(frame, record),
            Self::Mission(record) => fields(frame, record),
            Self::Way(record) => fields(frame, record),
            Self::Water(record) => fields(frame, record),
            Self::Map(record) => fields(frame, record),
            Self::Points(record) => fields(frame, record),
            Self::Camera(record) => fields(frame, record),
        }?;
        let name = self.name().to_owned();
        Ok(LogItem::Extra { name, time, fields })
    }

    /// Whether all of its numbers are finite.
    fn is_finite(&self) -> bool {
        match self {
            Self::Environment(record) => record.is_finite(),
            Self::Fences(record) => record.is_finite(),
            Self::Mission(record) => record.is_finite(),
            Self::Way(record) => record.is_finite(),
            Self::Water(record) => record.is_finite(),
            Self::Map(record) => record.is_finite(),
            Self::Points(record) => record.is_finite(),
            Self::Camera(record) => record.is_finite(),
        }
    }

    /// The record that `item` is, with its frame, or `None` if it is something else.
    ///
    /// # Errors
    ///
    /// Returns an error if the item has the name of such a record, but not its fields, or if it is of a newer [`VERSION`].
    pub fn from_item(item: &LogItem) -> Result<Option<(Frame, Self)>, serde_json::Error> {
        let LogItem::Extra { name, fields, .. } = item else {
            return Ok(None);
        };
        Ok(match name.as_str() {
            ENVIRONMENT => Some(read(fields, Self::Environment)?),
            FENCES => Some(read(fields, Self::Fences)?),
            MISSION => Some(read(fields, Self::Mission)?),
            WAY => Some(read(fields, Self::Way)?),
            WATER => Some(read(fields, Self::Water)?),
            MAP => Some(read(fields, Self::Map)?),
            POINTS => Some(read(fields, Self::Points)?),
            CAMERA => Some(read(fields, Self::Camera)?),
            _ => None,
        })
    }
}

const ENVIRONMENT: &str = "environment";
const FENCES: &str = "fences";
const MISSION: &str = "mission";
const WAY: &str = "way";
const WATER: &str = "water";
const MAP: &str = "map";
const POINTS: &str = "points";
const CAMERA: &str = "camera";

fn fields<R: Serialize>(frame: Frame, record: &R) -> Result<Map<String, Value>, serde_json::Error> {
    let version = VERSION;
    serde_json::from_value(serde_json::to_value(Fields { version, frame, record })?)
}

fn read<R: serde::de::DeserializeOwned>(
    fields: &Map<String, Value>,
    kind: impl Fn(R) -> SceneRecord,
) -> Result<(Frame, SceneRecord), serde_json::Error> {
    let version = fields
        .get("version")
        .ok_or_else(|| ser::Error::custom("it doesn't say its version"))?;
    if version.as_u64() != Some(u64::from(VERSION)) {
        let problem = format!("it has version {version}, and this program reads version {VERSION}");
        return Err(ser::Error::custom(problem));
    }
    let Fields { frame, record, .. } = serde_json::from_value(Value::Object(fields.clone()))?;
    Ok((frame, kind(record)))
}

/// In metres, to the millimetre: more only makes the log longer.
fn to_the_millimetre(length: f64) -> f64 {
    (length * 1e3).round() / 1e3
}

fn are_finite<'a>(numbers: impl IntoIterator<Item = &'a f64>) -> bool {
    numbers.into_iter().all(|number| number.is_finite())
}

/// In metres, or `None` if it has no end.
fn limit(height: Option<Length>) -> Option<f64> {
    height.map(|height| height.get::<meter>())
}
