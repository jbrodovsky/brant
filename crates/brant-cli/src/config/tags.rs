//! A camera and where AprilTags hang, used under `[sensors.tags]` and by [`tags`](crate::tags).

use std::path::{Path, PathBuf};

use serde::Deserialize;

use super::{ConfigError, read_file};

/// A camera on a vehicle and tags of known places.
///
/// # Examples
///
/// ```
/// use brant_cli::config::{Surface, TagsConfig};
///
/// let file = r#"
///     calibration = "camera.yaml"
///
///     [[tags]]
///     number = 7
///     size_m = 0.2
///     north_m = 5.0
///     east_m = 0.0
///     height_m = 1.5
///     on = "wall"
///     direction_deg = 180.0
/// "#;
/// let config: TagsConfig = toml::from_str(file)?;
/// assert_eq!(config.tags[0].on, Surface::Wall);
/// assert_eq!(config.uncertainty.corner_px, 0.3);
/// # Ok::<(), toml::de::Error>(())
/// ```
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TagsConfig {
    /// The calibration file of the camera, from ROS or `OpenCV`.
    /// Unit: path. Default: required.
    pub calibration: PathBuf,
    /// PNG or JPEG camera images to locate in the tag map. The vehicle command writes the results to `tags.txt`.
    /// Unit: paths. Default: `[]`.
    #[serde(default)]
    pub pictures: Vec<PathBuf>,
    /// Where the camera is on the vehicle.
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: `{"down_m":0.0,"forward_m":0.0,"heading_deg":0.0,"pitch_deg":0.0,"right_m":0.0,"roll_deg":0.0}`.
    pub mounting: MountingConfig,
    /// How exact everything is.
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: `{"corner_px":0.3,"place_m":0.01,"turn_deg":0.5}`.
    pub uncertainty: TagUncertaintyConfig,
    /// The tags.
    /// Unit: none (dimensionless or a table). Default: required.
    pub tags: Vec<TagConfig>,
}

impl TagsConfig {
    /// Reads the TOML file at `path`.
    ///
    /// # Errors
    ///
    /// Returns a [`ConfigError`] if the file can't be read, isn't TOML, lacks a key or has one that isn't known.
    pub fn read(path: &Path) -> Result<Self, ConfigError> {
        read_file(path)
    }
}

/// Where a camera is on a vehicle: from the point whose place is asked for to the lens.
#[derive(Clone, Copy, Debug, Default, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct MountingConfig {
    /// Forward.
    /// Unit: metres. Default: `0.0`.
    pub forward_m: f64,
    /// To the right.
    /// Unit: metres. Default: `0.0`.
    pub right_m: f64,
    /// Down.
    /// Unit: metres. Default: `0.0`.
    pub down_m: f64,
    /// How the camera is turned about its line of sight.
    /// Unit: degrees. Default: `0.0`.
    pub roll_deg: f64,
    /// How far up it looks.
    /// Unit: degrees. Default: `0.0`.
    pub pitch_deg: f64,
    /// How far to the right it looks.
    /// Unit: degrees. Default: `0.0`.
    pub heading_deg: f64,
}

/// Standard deviations of what the place is worked out from.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct TagUncertaintyConfig {
    /// Of a corner in the picture, along each axis.
    /// Unit: px. Default: `0.3`.
    pub corner_px: f64,
    /// Of the place of a tag, along each axis.
    /// Unit: metres. Default: `0.01`.
    pub place_m: f64,
    /// Of how the tags and the camera are turned.
    /// Unit: degrees. Default: `0.5`.
    pub turn_deg: f64,
}

impl Default for TagUncertaintyConfig {
    fn default() -> Self {
        Self {
            corner_px: 0.3,
            place_m: 0.01,
            turn_deg: 0.5,
        }
    }
}

/// A tag of the family tag36h11.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TagConfig {
    /// Its number.
    /// Unit: none (dimensionless or a table). Default: required.
    pub number: u16,
    /// The length of an edge of its black square.
    /// Unit: metres. Default: required.
    pub size_m: f64,
    /// How far north its middle is.
    /// Unit: metres. Default: required.
    pub north_m: f64,
    /// How far east.
    /// Unit: metres. Default: required.
    pub east_m: f64,
    /// How high.
    /// Unit: metres. Default: required.
    pub height_m: f64,
    /// What it is on.
    /// Unit: none (dimensionless or a table). Default: required.
    pub on: Surface,
    /// Which way the wall faces, clockwise from north. On a floor or a ceiling, where the upper edge of the tag points.
    /// Unit: degrees. Default: required.
    pub direction_deg: f64,
}

/// What a tag can be on.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Surface {
    /// An upright wall, on which the tag is upright, too.
    Wall,
    /// A level floor.
    Floor,
    /// A level ceiling.
    Ceiling,
}
