//! What `brant tags` reads: a camera, and where the tags hang.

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
    pub calibration: PathBuf,
    /// Where the camera is on the vehicle.
    #[serde(default)]
    pub mounting: MountingConfig,
    /// How exact everything is.
    #[serde(default)]
    pub uncertainty: TagUncertaintyConfig,
    /// The tags.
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
    pub forward_m: f64,
    /// To the right.
    pub right_m: f64,
    /// Down.
    pub down_m: f64,
    /// How the camera is turned about its line of sight.
    pub roll_deg: f64,
    /// How far up it looks.
    pub pitch_deg: f64,
    /// How far to the right it looks.
    pub heading_deg: f64,
}

/// Standard deviations of what the place is worked out from.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct TagUncertaintyConfig {
    /// Of a corner in the picture, along each axis.
    pub corner_px: f64,
    /// Of the place of a tag, along each axis.
    pub place_m: f64,
    /// Of how the tags and the camera are turned.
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
    pub number: u16,
    /// The length of an edge of its black square.
    pub size_m: f64,
    /// How far north its middle is.
    pub north_m: f64,
    /// How far east.
    pub east_m: f64,
    /// How high.
    pub height_m: f64,
    /// What it is on.
    pub on: Surface,
    /// Which way the wall faces, clockwise from north. On a floor or a ceiling, where the upper edge of the tag points.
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
