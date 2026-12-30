//! A mission file: what a vehicle is to do on a flight, and where it may be.

use std::fmt;
use std::path::Path;

use brant_flight::{
    Geofence, GeofenceError, HeightLimits, HeightLimitsError, Mission, MissionError, MissionItem, Place,
};
use serde::{Deserialize, Deserializer};
use strapdown::uom::si::f64::{Length, Time};
use strapdown::uom::si::{length, time};

use super::ConfigError;
use super::sections::{numbered_sections, part_section};

/// A mission as a file has it: its items, and the fences around it.
///
/// All places and heights are from the start, which is where the vehicle stands when it is armed. Both vehicles can fly
/// the same file, and `brant fly` writes one for a planned route. Its text as TOML is what [`Display`](fmt::Display) prints.
///
/// # Examples
///
/// ```
/// use brant_cli::config::MissionConfig;
///
/// let file = r#"
///     [[item]]
///     kind = "take-off"
///     height_m = 60
///
///     [[item]]
///     kind = "waypoint"
///     north_m = 800
///     east_m = 300
///     height_m = 100
///
///     [[item]]
///     kind = "loiter"
///     seconds = 60
///     radius_m = 200
///
///     [[item]]
///     kind = "return"
///
///     [[item]]
///     kind = "land"
///
///     [[fence]]
///     kind = "keep-in"
///     corners_m = [[-1500, -1500], [2500, -1500], [2500, 1500], [-1500, 1500]]
///
///     [heights]
///     ceiling_m = 120
/// "#;
/// let config: MissionConfig = toml::from_str(file)?;
/// assert_eq!(config.mission()?.items().len(), 5);
/// assert_eq!(config.geofences()?.len(), 1);
/// assert_eq!(toml::from_str::<MissionConfig>(&config.to_string())?, config);
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
#[derive(Clone, Debug, Default, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MissionConfig {
    /// What to do, one after the other. The rules are those of [`Mission`].
    #[serde(default, deserialize_with = "item_sections")]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub item: Vec<ItemConfig>,
    /// Where the vehicle may be. There can be none.
    #[serde(default, deserialize_with = "fence_sections")]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub fence: Vec<FenceConfig>,
    /// How low and how high it may fly. Without it, that is anywhere.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub heights: Option<HeightsConfig>,
}

/// One part of a mission, as [`MissionItem`] describes it. In a file, `kind` says which.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(remote = "Self", rename_all = "kebab-case", deny_unknown_fields)]
pub enum ItemConfig {
    /// Take off.
    TakeOff {
        /// How high to climb.
        /// Unit: metres. Default: required.
        height_m: f64,
    },
    /// Fly straight to a place.
    Waypoint {
        /// How far north it is.
        /// Unit: metres. Default: required.
        north_m: f64,
        /// How far east it is.
        /// Unit: metres. Default: required.
        east_m: f64,
        /// How high it is.
        /// Unit: metres. Default: required.
        height_m: f64,
    },
    /// Stay at the last place.
    Loiter {
        /// For how long.
        /// Unit: seconds. Default: required.
        seconds: f64,
        /// The radius of the circle that a fixed-wing flies.
        /// Unit: metres. Default: required.
        radius_m: f64,
    },
    /// Fly back to the start along the waypoints. It has no keys, and the braces are what refuses any.
    Return {},
    /// Land at the last place. It has no keys either.
    Land {},
}

impl<'de> Deserialize<'de> for ItemConfig {
    fn deserialize<D: Deserializer<'de>>(section: D) -> Result<Self, D::Error> {
        part_section(section, Self::deserialize)
    }
}

/// A [`Geofence`].
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FenceConfig {
    /// On which side of it the vehicle has to be.
    /// Unit: none (dimensionless or a table). Default: required.
    pub kind: FenceKind,
    /// Its corners, one after the other: how far north each one is, and how far east.
    /// Unit: metres. Default: required.
    pub corners_m: Vec<[f64; 2]>,
    /// Where a "keep-out" begins, for a volume that the vehicle may fly under. Without it, that is on the ground.
    /// Unit: metres. Default: omitted; see the description for its effect.
    pub bottom_m: Option<f64>,
    /// Where a "keep-out" ends, for a volume that the vehicle may fly over. Without it, it reaches to the sky.
    ///
    /// A planned route never flies over a fence or under one, whatever its heights are.
    /// Unit: metres. Default: omitted; see the description for its effect.
    pub top_m: Option<f64>,
}

/// [`HeightLimits`], from the same zero as the corners of a fence: the start, or the origin of a local frame.
///
/// A mission that leads out of them isn't flown, and a vehicle that gets out of them returns. A boat has no height, so its
/// mission can't have any limits.
#[derive(Clone, Copy, Debug, Default, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct HeightsConfig {
    /// The vehicle has to stay above this height, but for its take-off, its return and its landing.
    /// Unit: metres. Default: omitted; see the description for its effect.
    pub floor_m: Option<f64>,
    /// The vehicle has to stay below this height.
    /// Unit: metres. Default: omitted; see the description for its effect.
    pub ceiling_m: Option<f64>,
}

/// On which side of a fence the vehicle has to be.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum FenceKind {
    /// Inside.
    KeepIn,
    /// Outside.
    KeepOut,
}

/// A fence of a file that can't be one.
#[derive(Clone, Copy, Debug, PartialEq, Eq, thiserror::Error)]
#[error("`[[fence]]` number {number}: {cause}")]
pub struct FenceError {
    /// Which one, counted from 1.
    /// Unit: none (dimensionless or a table). Default: required.
    pub number: usize,
    /// What is wrong with it.
    /// Unit: none (dimensionless or a table). Default: required.
    pub cause: FenceProblem,
}

/// Why a section can't be a fence.
#[derive(Clone, Copy, Debug, PartialEq, Eq, thiserror::Error)]
pub enum FenceProblem {
    /// It can't be one.
    #[error(transparent)]
    Geofence(#[from] GeofenceError),
    /// It has a bottom or a top, and the vehicle has to stay inside.
    #[error("only a \"keep-out\" can have a bottom_m or a top_m, and `[heights]` is what limits the height")]
    HeightsOfKeepIn,
}

fn item_sections<'de, D: Deserializer<'de>>(sections: D) -> Result<Vec<ItemConfig>, D::Error> {
    numbered_sections(sections, "item")
}

pub(super) fn fence_sections<'de, D: Deserializer<'de>>(sections: D) -> Result<Vec<FenceConfig>, D::Error> {
    numbered_sections(sections, "fence")
}

impl MissionConfig {
    /// Reads the mission file at `path`.
    ///
    /// # Errors
    ///
    /// Returns a [`ConfigError`] if the file cannot be read, is not TOML, lacks a key, or has a key or a part that is not
    /// known. [`mission`](Self::mission), [`geofences`](Self::geofences) and [`height_limits`](Self::height_limits) check the
    /// values.
    pub fn read(path: &Path) -> Result<Self, ConfigError> {
        super::read_file(path)
    }

    /// The mission, for a [`Commander`](brant_flight::Commander).
    ///
    /// # Errors
    ///
    /// Returns a [`MissionError`] with the first item that can't be, and why.
    pub fn mission(&self) -> Result<Mission, MissionError> {
        let items: Vec<_> = self.item.iter().map(MissionItem::from).collect();
        Mission::new(&items)
    }

    /// The fences, in their order.
    ///
    /// # Errors
    ///
    /// Returns a [`FenceError`] with the first fence that can't be, and why.
    pub fn geofences(&self) -> Result<Vec<Geofence>, FenceError> {
        geofences(&self.fence)
    }

    /// How low and how high the vehicle may fly.
    ///
    /// # Errors
    ///
    /// Returns a [`HeightLimitsError`] if a limit isn't finite, or if there is nothing between them.
    pub fn height_limits(&self) -> Result<HeightLimits, HeightLimitsError> {
        let HeightsConfig { floor_m, ceiling_m } = self.heights.unwrap_or_default();
        HeightLimits::new(floor_m.map(meters), ceiling_m.map(meters))
    }
}

/// The fences that `configs` describe.
pub(crate) fn geofences(configs: &[FenceConfig]) -> Result<Vec<Geofence>, FenceError> {
    let fence = |(number, config): (usize, &FenceConfig)| {
        let corners: Vec<_> = config.corners_m.iter().map(|corner| place(*corner)).collect();
        let [bottom, top] = [config.bottom_m, config.top_m].map(|height| height.map(meters));
        let fence = match config.kind {
            FenceKind::KeepIn if bottom.or(top).is_some() => Err(FenceProblem::HeightsOfKeepIn),
            FenceKind::KeepIn => Geofence::keep_in(&corners).map_err(FenceProblem::from),
            FenceKind::KeepOut => Geofence::keep_out_volume(&corners, bottom, top).map_err(FenceProblem::from),
        };
        fence.map_err(|cause| FenceError { number, cause })
    };
    (1..).zip(configs).map(fence).collect()
}

fn meters(number: f64) -> Length {
    Length::new::<length::meter>(number)
}

/// The place so many metres to the north and to the east.
fn place([north, east]: [f64; 2]) -> Place {
    Place {
        north: meters(north),
        east: meters(east),
    }
}

impl From<&ItemConfig> for MissionItem {
    fn from(item: &ItemConfig) -> Self {
        match *item {
            ItemConfig::TakeOff { height_m } => Self::TakeOff {
                height: meters(height_m),
            },
            ItemConfig::Waypoint {
                north_m,
                east_m,
                height_m,
            } => Self::Waypoint {
                north: meters(north_m),
                east: meters(east_m),
                height: meters(height_m),
            },
            ItemConfig::Loiter { seconds, radius_m } => Self::Loiter {
                duration: Time::new::<time::second>(seconds),
                radius: meters(radius_m),
            },
            ItemConfig::Return {} => Self::Return,
            ItemConfig::Land {} => Self::Land,
        }
    }
}

/// The text of a mission file, from which the same mission can be read, bit for bit.
impl fmt::Display for MissionConfig {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut is_first = true;
        let mut section = |f: &mut fmt::Formatter<'_>, name: &str| {
            let gap = if is_first { "" } else { "\n" };
            is_first = false;
            writeln!(f, "{gap}[[{name}]]")
        };
        for item in &self.item {
            section(f, "item")?;
            item.fmt(f)?;
        }
        for fence in &self.fence {
            section(f, "fence")?;
            fence.fmt(f)?;
        }
        if let Some(heights) = &self.heights {
            let gap = if is_first { "" } else { "\n" };
            write!(f, "{gap}[heights]\n{heights}")?;
        }
        Ok(())
    }
}

/// Its keys, one in each line.
impl fmt::Display for ItemConfig {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let (kind, keys): (_, &[(&str, f64)]) = match *self {
            Self::TakeOff { height_m } => ("take-off", &[("height_m", height_m)]),
            Self::Waypoint {
                north_m,
                east_m,
                height_m,
            } => (
                "waypoint",
                &[("north_m", north_m), ("east_m", east_m), ("height_m", height_m)],
            ),
            Self::Loiter { seconds, radius_m } => ("loiter", &[("seconds", seconds), ("radius_m", radius_m)]),
            Self::Return {} => ("return", &[]),
            Self::Land {} => ("land", &[]),
        };
        writeln!(f, "kind = \"{kind}\"")?;
        keys.iter()
            .try_for_each(|(key, number)| writeln!(f, "{key} = {number:?}"))
    }
}

/// Its keys, one in each line.
impl fmt::Display for HeightsConfig {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write_optional(f, &[("floor_m", self.floor_m), ("ceiling_m", self.ceiling_m)])
    }
}

/// The keys that have a number, one in each line.
fn write_optional(f: &mut fmt::Formatter<'_>, keys: &[(&str, Option<f64>)]) -> fmt::Result {
    let mut given = keys
        .iter()
        .filter_map(|(key, number)| number.map(|number| (key, number)));
    given.try_for_each(|(key, number)| writeln!(f, "{key} = {number:?}"))
}

/// Its keys, one in each line.
impl fmt::Display for FenceConfig {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let kind = match self.kind {
            FenceKind::KeepIn => "keep-in",
            FenceKind::KeepOut => "keep-out",
        };
        writeln!(f, "kind = \"{kind}\"")?;
        writeln!(f, "corners_m = {:?}", self.corners_m)?;
        write_optional(f, &[("bottom_m", self.bottom_m), ("top_m", self.top_m)])
    }
}

#[cfg(test)]
mod tests {
    use super::{FenceConfig, FenceKind, FenceProblem, HeightsConfig, ItemConfig, MissionConfig};

    fn read(text: &str) -> Result<MissionConfig, String> {
        toml::from_str(text).map_err(|error| error.to_string())
    }

    #[test]
    fn what_is_written_reads_back_bit_for_bit() {
        let config = MissionConfig {
            item: vec![
                ItemConfig::TakeOff { height_m: 60.0 },
                ItemConfig::Waypoint {
                    north_m: 0.1 + 0.2,
                    east_m: -1.0 / 3.0,
                    height_m: 1e-20,
                },
                ItemConfig::Loiter {
                    seconds: 1e300,
                    radius_m: f64::MIN_POSITIVE,
                },
                ItemConfig::Return {},
                ItemConfig::Land {},
            ],
            fence: vec![FenceConfig {
                kind: FenceKind::KeepOut,
                corners_m: vec![[0.0, 1.5], [-2.0, 1e-9], [3.0, 7.0]],
                bottom_m: Some(0.1 + 0.2),
                top_m: None,
            }],
            heights: Some(HeightsConfig {
                floor_m: Some(0.1 + 0.2),
                ceiling_m: Some(120.0),
            }),
        };
        assert_eq!(read(&config.to_string()), Ok(config));
        let only_a_ceiling = MissionConfig {
            heights: Some(HeightsConfig {
                floor_m: None,
                ceiling_m: Some(120.0),
            }),
            ..MissionConfig::default()
        };
        assert_eq!(only_a_ceiling.to_string(), "[heights]\nceiling_m = 120.0\n");
        assert_eq!(read(&only_a_ceiling.to_string()), Ok(only_a_ceiling));
        assert_eq!(read(""), Ok(MissionConfig::default()));
    }

    #[test]
    fn an_error_says_which_section_is_wrong() {
        for (text, parts) in [
            (
                "[[item]]\nkind = \"land\"\n[[item]]\nkind = \"waypoint\"\nnorth_m = 1",
                ["`[[item]]` number 2", "east_m"],
            ),
            ("[[item]]\nkind = \"land\"\nheight_m = 1", ["number 1", "height_m"]),
            ("[[item]]\nkind = \"hover\"", ["number 1", "hover"]),
            ("[item]\nkind = \"land\"", ["[[item]]", "two brackets"]),
            (
                "[[fence]]\nkind = \"keep-off\"\ncorners_m = []",
                ["`[[fence]]` number 1", "keep-off"],
            ),
            ("[[leg]]\nkind = \"line\"", ["leg", "unknown"]),
        ] {
            let message = read(text).unwrap_err();
            for part in parts {
                assert!(message.contains(part), "no {part:?} in: {message}");
            }
        }
    }

    #[test]
    fn a_fence_to_stay_in_has_no_heights() {
        for height in ["bottom_m = 10", "top_m = 20"] {
            let fence = "[[fence]]\nkind = \"keep-in\"\ncorners_m = [[0, 0], [9, 0], [0, 9]]";
            let config = read(&format!("[[item]]\nkind = \"land\"\n{fence}\n{height}")).unwrap();
            let refused = config.geofences().unwrap_err();
            assert_eq!((refused.number, refused.cause), (1, FenceProblem::HeightsOfKeepIn));
        }
    }

    #[test]
    fn the_numbers_are_checked_when_they_are_used() {
        let config = read(
            "[[item]]\nkind = \"take-off\"\nheight_m = -5\n[[item]]\nkind = \"land\"\n\
             [[fence]]\nkind = \"keep-in\"\ncorners_m = [[0, 0], [1, 1]]",
        )
        .unwrap();
        assert!(config.mission().unwrap_err().to_string().contains("item 1"));
        let message = config.geofences().unwrap_err().to_string();
        assert_eq!(message, "`[[fence]]` number 1: it has fewer than 3 corners");
    }
}
