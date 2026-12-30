//! The pictures that a camera takes on a flight, as files and in the log.

use std::fs::{self, File};
use std::io::{BufWriter, Write as _};
use std::path::{Path, PathBuf};

use brant_world::{Camera, CameraConfig, camera_to_body};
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

/// The folder of the pictures, in that of the flight.
const FOLDER: &str = "camera";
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
    interval: Micros,
    next: Micros,
    count: u32,
    folder: PathBuf,
    list: BufWriter<File>,
}

/// The camera of a flight in these surroundings, if the settings can be used. Nothing is written.
pub(super) fn camera(config: &CameraSensorConfig, around: &Around, seed: u64) -> Result<Camera, FlightError> {
    let section = Section::new("[sensors.camera]");
    for (key, pixels) in [("width_px", config.width_px), ("height_px", config.height_px)] {
        if !(1..=MOST_PIXELS).contains(&pixels) {
            return Err(section.refuse(format!("{key}: it must be from 1 to {MOST_PIXELS}")));
        }
    }
    let field_of_view = section.within("field_of_view_deg", config.field_of_view_deg, &(1.0..=170.0))?;
    section.within("tilt_down_deg", config.tilt_down_deg, &(-90.0..=90.0))?;
    interval(&section, Some(config.interval_s), Micros(0))?;
    for part in config.position_m {
        section.finite("position_m", part)?;
    }
    let kind = CameraConfig {
        width: config.width_px,
        height: config.height_px,
        field_of_view: Angle::new::<degree>(field_of_view),
        noise: section.zero_or_more("noise", config.noise)?,
    };
    Camera::new(around.surroundings.clone(), kind, Seed::single(seed)).map_err(|error| section.refuse(error))
}

impl Film {
    /// Makes the folder for the pictures in that of the `flight`, and takes those of an older flight out of it.
    pub(super) fn begin(
        config: &CameraSensorConfig,
        around: &Around,
        seed: u64,
        flight: &Path,
    ) -> Result<Self, FlightError> {
        let camera = camera(config, around, seed)?;
        let folder = flight.join(FOLDER);
        fs::create_dir_all(&folder).map_err(io_error(&folder))?;
        remove_older_pictures(&folder)?;
        describe(&camera, around, &folder.join("camera.toml"))?;
        let path = folder.join("pictures.csv");
        let mut list = BufWriter::new(File::create(&path).map_err(io_error(&path))?);
        writeln!(list, "file,time_us,north_m,east_m,up_m,qw,qx,qy,qz").map_err(io_error(&path))?;
        Ok(Self {
            camera,
            camera_to_body: camera_to_body(Angle::new::<degree>(config.tilt_down_deg)),
            place_on_body: Vector3::from(config.position_m),
            interval: interval(&Section::new("[sensors.camera]"), Some(config.interval_s), Micros(0))?,
            next: Micros(0),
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
        if now < self.next {
            return Ok(None);
        }
        self.next = Micros(now.0.saturating_add(self.interval.0));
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
        let path = self.folder.join(&name);
        let mut file = BufWriter::new(File::create(&path).map_err(io_error(&path))?);
        let encoder = JpegEncoder::new_with_quality(&mut file, QUALITY);
        picture
            .write_with_encoder(encoder)
            .map_err(|error| io_error(&path)(std::io::Error::other(error)))?;
        file.flush().map_err(io_error(&path))?;
        let taken = TakenPicture::new(format!("{FOLDER}/{name}"), place, &camera_to_ned, self.camera.config());
        self.add_to_list(&name, now, &taken).map_err(io_error(&self.folder))?;
        Ok(Some(taken))
    }

    fn add_to_list(&mut self, name: &str, now: Micros, taken: &TakenPicture) -> std::io::Result<()> {
        let [north, east, up] = taken.place_m;
        let [w, x, y, z] = taken.camera_to_ned_wxyz;
        writeln!(self.list, "{name},{},{north},{east},{up},{w},{x},{y},{z}", now.0)?;
        self.list.flush()
    }
}

/// Takes out what this program has written there before: files whose name is six digits.
fn remove_older_pictures(folder: &Path) -> Result<(), FlightError> {
    for entry in fs::read_dir(folder).map_err(io_error(folder))? {
        let path = entry.map_err(io_error(folder))?.path();
        let name = path.file_name().and_then(|name| name.to_str());
        let number = name.and_then(|name| name.strip_suffix(".jpg"));
        if number.is_some_and(|number| number.len() == 6 && number.bytes().all(|byte| byte.is_ascii_digit())) {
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
