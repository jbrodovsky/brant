//! The pictures that a camera takes on a flight, as files and in the log.
//!
//! They are in a folder of their own until the flight is over. Then they take the place of those of an older flight, as its log does.

use std::fs::{self, File};
use std::io::{BufWriter, ErrorKind, Write as _};
use std::path::{Path, PathBuf};

use brant::world::{Camera, CameraConfig, camera_to_body};
use image::codecs::jpeg::JpegEncoder;
use strapdown::Micros;
use strapdown::nalgebra::{UnitQuaternion, Vector3};
use strapdown::uom::si::angle::degree;
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length::meter;
use strapdown_cli::files::{FileError, io_error};
use strapdown_physics::{BodyState, Seed};

use super::error::{FlightError, Section};
use super::sensors::interval;
use crate::around::Around;
use crate::config::CameraSensorConfig;
use crate::scene::TakenPicture;

/// The folder of the pictures of a flight that came to its end, in that of the flight, and that of one that didn't.
const FOLDER: &str = "camera";
const FAILED_FOLDER: &str = "failed-camera";
/// Both.
pub(crate) const FOLDERS: [&str; 2] = [FOLDER, FAILED_FOLDER];
/// What describes the camera, and the list of the pictures.
const DESCRIPTION: &str = "camera.toml";
const LIST: &str = "pictures.csv";
/// Under how many names a folder for unfinished pictures is tried.
const MOST_NAMES: u32 = 100;
/// How good the pictures are as JPEGs, out of 100.
const QUALITY: u8 = 92;
/// How many pixels a picture can be wide or high.
const MOST_PIXELS: u32 = 8192;

/// A camera on a flight.
#[derive(Debug)]
pub(super) struct Film {
    camera: Camera,
    camera_to_body: UnitQuaternion<f64>,
    /// Forward, right and down of the centre of mass, in metres.
    place_on_body: Vector3<f64>,
    shutter: Shutter,
    count: u32,
    list: BufWriter<File>,
    folder: UnfinishedFolder,
}

/// Says when a camera takes its pictures.
#[derive(Debug)]
pub(super) struct Shutter {
    interval: Micros,
    next: Micros,
}

impl Shutter {
    fn of(config: &CameraSensorConfig) -> Result<Self, FlightError> {
        Ok(Self {
            interval: interval(&Section::new("[sensors.camera]"), Some(config.interval_s), Micros(0))?,
            next: Micros(0),
        })
    }

    /// Whether there is a picture `now`. Ask at every step of the vehicle.
    pub(super) fn opens(&mut self, now: Micros) -> bool {
        let is_due = now >= self.next;
        if is_due {
            self.next = Micros(now.0.saturating_add(self.interval.0));
        }
        is_due
    }
}

/// When the camera of a flight takes its pictures, if its settings can be used.
pub(super) fn shutter(config: &CameraSensorConfig) -> Result<Shutter, FlightError> {
    settings(config)?;
    Shutter::of(config)
}

/// The camera of a flight in these surroundings, if the settings can be used. Nothing is written.
pub(super) fn camera(config: &CameraSensorConfig, around: &Around, seed: u64) -> Result<Camera, FlightError> {
    let section = Section::new("[sensors.camera]");
    let kind = settings(config)?;
    Camera::new(around.surroundings.clone(), kind, Seed::single(seed)).map_err(|error| section.refuse(error))
}

/// What the camera is like, if it can be so.
fn settings(config: &CameraSensorConfig) -> Result<CameraConfig, FlightError> {
    let section = Section::new("[sensors.camera]");
    for (key, pixels) in [("width_px", config.width_px), ("height_px", config.height_px)] {
        if !(1..=MOST_PIXELS).contains(&pixels) {
            return Err(section.refuse(format!("{key}: it must be from 1 to {MOST_PIXELS}")));
        }
    }
    let field_of_view = section.within("field_of_view_deg", config.field_of_view_deg, &(1.0..=170.0))?;
    section.within("tilt_down_deg", config.tilt_down_deg, &(-90.0..=90.0))?;
    Shutter::of(config)?;
    for part in config.position_m {
        section.finite("position_m", part)?;
    }
    Ok(CameraConfig {
        width: config.width_px,
        height: config.height_px,
        field_of_view: Angle::new::<degree>(field_of_view),
        noise: section.zero_or_more("noise", config.noise)?,
    })
}

impl Film {
    /// Makes a folder for the pictures in that of the `flight`. Those of an older flight stay as they are.
    pub(super) fn begin(
        config: &CameraSensorConfig,
        around: &Around,
        seed: u64,
        flight: &Path,
    ) -> Result<Self, FlightError> {
        let camera = camera(config, around, seed)?;
        let folder = UnfinishedFolder::create(flight)?;
        describe(&camera, around, &folder.path.join(DESCRIPTION))?;
        let path = folder.path.join(LIST);
        let mut list = BufWriter::new(File::create(&path).map_err(io_error(&path))?);
        writeln!(list, "file,time_us,north_m,east_m,up_m,qw,qx,qy,qz").map_err(io_error(&path))?;
        Ok(Self {
            camera,
            camera_to_body: camera_to_body(Angle::new::<degree>(config.tilt_down_deg)),
            place_on_body: Vector3::from(config.position_m),
            shutter: Shutter::of(config)?,
            count: 0,
            folder,
            list,
        })
    }

    /// Takes a picture if it is time for one, from a vehicle in this true `state`, at its true `height`.
    pub(super) fn take(
        &mut self,
        now: Micros,
        state: &BodyState,
        height: Length,
        around: &Around,
    ) -> Result<Option<TakenPicture>, FileError> {
        if !self.shutter.opens(now) {
            return Ok(None);
        }
        self.count = self.count.saturating_add(1);
        let body_to_ned = *(around.plane.axes().inverse() * state.attitude).raw();
        let from_body = body_to_ned * self.place_on_body;
        let ned = around.plane.to_local(&state.position).si() + from_body;
        // The plane leaves the Earth far from the start, and the ground doesn't.
        let up = (height - around.ground).get::<meter>() - from_body.z;
        let place = Vector3::new(ned.x, ned.y, up);
        let camera_to_ned = body_to_ned * self.camera_to_body;
        let picture = self.camera.take(place, &camera_to_ned);
        let name = format!("{:06}.jpg", self.count);
        let path = self.folder.path.join(&name);
        let mut file = BufWriter::new(File::create(&path).map_err(io_error(&path))?);
        let encoder = JpegEncoder::new_with_quality(&mut file, QUALITY);
        picture
            .write_with_encoder(encoder)
            .map_err(|error| io_error(&path)(std::io::Error::other(error)))?;
        file.flush().map_err(io_error(&path))?;
        let taken = TakenPicture::new(name.clone(), place, &camera_to_ned, self.camera.config());
        self.add_to_list(&name, now, &taken)
            .map_err(io_error(&self.folder.path))?;
        Ok(Some(taken))
    }

    fn add_to_list(&mut self, name: &str, now: Micros, taken: &TakenPicture) -> std::io::Result<()> {
        let [north, east, up] = taken.place_m;
        let [w, x, y, z] = taken.camera_to_ned_wxyz;
        writeln!(self.list, "{name},{},{north},{east},{up},{w},{x},{y},{z}", now.0)?;
        self.list.flush()
    }

    /// Puts the pictures in the place of those of an older flight that came to its end.
    pub(super) fn finish(self) -> Result<(), FileError> {
        self.put_in(FOLDER)
    }

    /// Keeps the pictures of a flight that failed, where they are in nobody's way.
    pub(super) fn keep_failed(self) -> Result<(), FileError> {
        self.put_in(FAILED_FOLDER)
    }

    fn put_in(self, name: &str) -> Result<(), FileError> {
        // Some systems don't move an open file.
        drop(self.list);
        self.folder.put_in(name, self.count)
    }
}

/// A folder of pictures of a flight that isn't over. If it is dropped before it is put in its place, it is removed.
#[derive(Debug)]
struct UnfinishedFolder {
    path: PathBuf,
    flight: PathBuf,
}

impl UnfinishedFolder {
    /// Makes one in the folder of the `flight`, under a name that isn't taken: another flight may be under way there.
    fn create(flight: &Path) -> Result<Self, FileError> {
        fs::create_dir_all(flight).map_err(io_error(flight))?;
        let path = |number: u32| flight.join(format!("{FOLDER}.unfinished-{number}"));
        for number in 1..MOST_NAMES {
            match fs::create_dir(path(number)) {
                Err(error) if error.kind() == ErrorKind::AlreadyExists => {}
                Err(error) => return Err(io_error(&path(number))(error)),
                Ok(()) => {
                    return Ok(Self {
                        path: path(number),
                        flight: flight.to_owned(),
                    });
                }
            }
        }
        Err(FileError::NoFreeName {
            path: path(1),
            others: MOST_NAMES.saturating_sub(2),
        })
    }

    /// Moves its files into the folder of this `name`, and takes what is left there of more pictures than these out of it. Whatever else is in there stays.
    fn put_in(self, name: &str, count: u32) -> Result<(), FileError> {
        let folder = self.flight.join(name);
        fs::create_dir_all(&folder).map_err(io_error(&folder))?;
        for entry in fs::read_dir(&self.path).map_err(io_error(&self.path))? {
            let entry = entry.map_err(io_error(&self.path))?;
            let to = folder.join(entry.file_name());
            fs::rename(entry.path(), &to).map_err(io_error(&to))?;
        }
        remove_pictures_after(count, &folder)
    }
}

impl Drop for UnfinishedFolder {
    fn drop(&mut self) {
        // There is nobody left to tell.
        fs::remove_dir_all(&self.path).ok();
    }
}

/// Takes the pictures with higher numbers than `count` out of the `folder`. They are of an older and longer flight. A picture is a file whose name is
/// six digits.
fn remove_pictures_after(count: u32, folder: &Path) -> Result<(), FileError> {
    for entry in fs::read_dir(folder).map_err(io_error(folder))? {
        let path = entry.map_err(io_error(folder))?.path();
        let name = path.file_name().and_then(|name| name.to_str());
        let digits = name
            .and_then(|name| name.strip_suffix(".jpg"))
            .filter(|digits| digits.len() == 6 && digits.bytes().all(|byte| byte.is_ascii_digit()));
        if digits
            .and_then(|digits| digits.parse().ok())
            .is_some_and(|number: u32| number > count)
        {
            fs::remove_file(&path).map_err(io_error(&path))?;
        }
    }
    Ok(())
}

/// Writes what a program has to know that uses the pictures.
fn describe(camera: &Camera, around: &Around, path: &Path) -> Result<(), FlightError> {
    let (config, intrinsics) = (camera.config(), camera.config().intrinsics());
    let origin = around
        .origin_on_the_earth()
        .map_or_else(String::new, |[latitude, longitude, height]| {
            format!(
                "\n[origin]                 # the place from which pictures.csv counts\nlatitude_deg = {latitude}\n\
             longitude_deg = {longitude}\nheight_m = {height}   # above the ellipsoid\n"
            )
        });
    let credit = around
        .surroundings
        .terrain
        .as_ref()
        .filter(|terrain| !terrain.credit.is_empty())
        .map_or_else(String::new, |terrain| {
            format!("credit = {}\n", toml::Value::from(terrain.credit.as_str()))
        });
    let text = format!(
        "# The camera of the pictures in this folder. A place that is [x, y, z] from it, to the right in the picture, down in it\n\
         # and ahead, is at the pixel focal_px * [x, y] / z + middle_px. The first pixel is [0, 0], and there is no distortion.\n\
         width_px = {}\nheight_px = {}\nfocal_px = {}\nmiddle_px = [{:?}, {:?}]\n{credit}{origin}",
        config.width, config.height, intrinsics.focal_px, intrinsics.middle_px[0], intrinsics.middle_px[1],
    );
    fs::write(path, text).map_err(io_error(path))?;
    Ok(())
}
