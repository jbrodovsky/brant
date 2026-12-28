//! Where pictures were taken, by the tags in them.
//!
//! When a vehicle config names AprilTag images, [`tag_locator`] makes a [`Locator`] of a config, and [`locate_picture`] looks at one
//! picture. `brant_tags` has the parts for a program that takes the pictures itself.

use std::fmt::Write;
use std::fs;
use std::path::{Path, PathBuf};

use brant_tags::{
    Camera, DetectorConfig, Location, Locator, LocatorConfig, Mounting, NoLocation, Picture, Pose, Tag, TagError,
    find_tags,
};
use strapdown::uom::si::angle::degree;
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length::meter;
use strapdown::{Geodetic, LatitudeLongitude, NavError, RollPitchHeading, SourceId, Vec3};

use crate::config::{Surface, TagConfig, TagsConfig};

/// Why the pictures can't be looked at.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum TagsError {
    /// The calibration file could not be read.
    #[error("{}: {cause}", path.display())]
    Calibration {
        /// The calibration file.
        path: PathBuf,
        /// What the operating system said.
        cause: std::io::Error,
    },
    /// A file isn't a picture that can be read.
    #[error("{}: {cause}", path.display())]
    Picture {
        /// The picture.
        path: PathBuf,
        /// What is wrong with it.
        cause: image::ImageError,
    },
    /// The picture isn't from the camera of the calibration, or somebody has cut it or made it smaller.
    #[error(
        "{}: it has {} times {} pixels, and the calibration is for {} times {}",
        path.display(), size[0], size[1], calibrated[0], calibrated[1]
    )]
    Size {
        /// The picture.
        path: PathBuf,
        /// Its width and height.
        size: [u32; 2],
        /// Those of the calibration.
        calibrated: [u32; 2],
    },
    /// The calibration, a tag or the numbers of the config can't be right.
    #[error(transparent)]
    Tag(#[from] TagError),
    /// The origin of the map can't be.
    #[error(transparent)]
    Navigation(#[from] NavError),
}

/// Finds out where pictures of one camera were taken.
#[derive(Clone, Debug)]
pub struct TagLocator {
    size: [u32; 2],
    locator: Locator,
}

fn degrees(angle: f64) -> Angle {
    Angle::new::<degree>(angle)
}

fn meters(length: f64) -> Length {
    Length::new::<meter>(length)
}

fn tag(config: &TagConfig) -> Result<Tag, TagError> {
    let middle = Vec3::north_east_down::<meter>(config.north_m, config.east_m, -config.height_m);
    let make = match config.on {
        Surface::Wall => Tag::on_wall,
        Surface::Floor => Tag::on_floor,
        Surface::Ceiling => Tag::on_ceiling,
    };
    make(
        config.number,
        meters(config.size_m),
        middle,
        degrees(config.direction_deg),
    )
}

/// Reads the calibration that the config names, and puts everything together.
///
/// # Errors
///
/// Returns a [`TagsError`] if the calibration can't be read, or if a number can't be right.
pub fn tag_locator(config: &TagsConfig) -> Result<TagLocator, TagsError> {
    let calibration = fs::read_to_string(&config.calibration).map_err(|cause| TagsError::Calibration {
        path: config.calibration.clone(),
        cause,
    })?;
    let camera = Camera::from_calibration(&calibration)?;
    let on = config.mounting;
    let mounting = Mounting {
        place: Vec3::forward_right_down::<meter>(on.forward_m, on.right_m, on.down_m),
        turn: RollPitchHeading {
            roll: degrees(on.roll_deg),
            pitch: degrees(on.pitch_deg),
            heading: degrees(on.heading_deg),
        },
    };
    let settings = LocatorConfig {
        corner_sigma: config.uncertainty.corner_px,
        tag_sigma: meters(config.uncertainty.place_m),
        turn_sigma: degrees(config.uncertainty.turn_deg),
        ..LocatorConfig::new(SourceId(0))
    };
    let tags = config.tags.iter().map(tag).collect::<Result<Vec<_>, _>>()?;
    // The places that come out count from the origin of the map, so it makes no difference where on Earth that is.
    let anywhere = LatitudeLongitude {
        latitude: Angle::default(),
        longitude: Angle::default(),
    };
    let origin = Geodetic::new(anywhere, Length::default())?;
    Ok(TagLocator {
        size: camera.size,
        locator: Locator::new(camera, mounting, origin, tags, settings)?,
    })
}

/// Where a picture was taken: a PNG or JPEG file, in colour or not.
///
/// # Errors
///
/// Returns a [`TagsError`] if the file isn't such a picture, or has another size than the calibration. That a picture doesn't say
/// where it was taken is no error.
pub fn locate_picture(locator: &TagLocator, path: &Path) -> Result<Result<Location, NoLocation>, TagsError> {
    let picture = image::open(path).map_err(|cause| TagsError::Picture {
        path: path.to_owned(),
        cause,
    })?;
    let picture = picture.into_luma8();
    let size = picture.dimensions().into();
    if size != locator.size {
        return Err(TagsError::Size {
            path: path.to_owned(),
            size,
            calibrated: locator.size,
        });
    }
    let [width, height] = size.map(|side| side as usize);
    let picture = Picture::new(picture.as_raw(), width, height)?;
    let seen = find_tags(&picture, &DetectorConfig::default());
    Ok(locator.locator.locate(&seen))
}

/// The heads of the columns of [`location_line`].
pub const LOCATION_HEADS: &str = " north (m)   east (m)     up (m)  heading (°)  +- (m)  tags  picture";

/// One line about a picture: where it was taken, and how certain that is, or why it doesn't say it.
pub fn location_line(path: &Path, location: &Result<Location, NoLocation>) -> String {
    let name = path.display();
    match location {
        Ok(location) => {
            let uncertainty = location.position.covariance.si().trace().sqrt();
            let tags = location.tags;
            format!("{}{uncertainty:8.2}{tags:6}  {name}", pose_columns(&location.pose))
        }
        Err(NoLocation::TwoPoses(poses)) => {
            let mut line = format!("{name}: two poses fit equally well, and one of them is wrong");
            for pose in poses {
                // Writing to a string can't fail.
                write!(line, "\n{}", pose_columns(pose)).ok();
            }
            line
        }
        Err(why) => format!("{name}: {why}"),
    }
}

/// North, east, up and the heading.
fn pose_columns(pose: &Pose) -> String {
    let [north, east, down]: [f64; 3] = pose.place.get::<meter>().into();
    let heading = pose.attitude.roll_pitch_heading().heading.get::<degree>();
    // Without the sign of a zero.
    let heading = heading.round().rem_euclid(360.0);
    let [north, east, up] = [north, east, -down].map(|place| (place * 100.0).round() / 100.0 + 0.0);
    format!("{north:10.2}{east:11.2}{up:11.2}{heading:13.0}")
}
