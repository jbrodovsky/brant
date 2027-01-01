//! A camera that sees what stands around a vehicle.
//!
//! It follows a ray from each pixel to the first thing on its way. The ground has its picture from above, if it has one, and
//! all else has a pattern that stays where it is, so that a program can find the same spot in two pictures.

mod shape;
mod texture;

use std::f64::consts::PI;
use std::num::NonZero;
use std::thread;

use image::RgbImage;
use num_traits::ToPrimitive as _;
use rand_chacha::ChaCha12Rng;
use rand_core::SeedableRng;
use rand_distr::{Distribution, StandardNormal};
use strapdown::nalgebra::{Rotation3, UnitQuaternion, Vector3};
use strapdown::uom::si::angle::radian;
use strapdown::uom::si::f64::Angle;
use strapdown_physics::Seed;

use crate::world::error::{check_not_negative, check_positive};
use crate::world::{Surroundings, WorldError};
use shape::{Hit, Ray, Scenery, Surface};
use texture::{Color, Picture, pattern};

/// Its number among the streams of random numbers of one seed. That of the [`Lidar`](crate::world::Lidar) is one less.
const CAMERA_STREAM: u64 = 101;

/// The widest view that a flat picture can have, in degrees. At 180 it would have no end.
const WIDEST_VIEW: f64 = 170.0;

/// Where the sun is, as north, east and up. It shines on all but the ground with a picture, on which it shines already.
const SUN: [f64; 3] = [0.35, -0.45, 0.82];
/// How bright a side is on which no sun shines.
const SHADE: f64 = 0.55;

const GRASS: Color = [0.36, 0.42, 0.24];
const HILL: Color = [0.43, 0.42, 0.29];
const CONCRETE: Color = [0.62, 0.60, 0.57];
const ZENITH: Color = [0.32, 0.52, 0.80];
const HORIZON: Color = [0.78, 0.85, 0.92];

/// What a [`Camera`] is like. It has no distortion, and it takes the whole picture at one moment.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CameraConfig {
    /// How many pixels there are from the left to the right.
    pub width: u32,
    /// How many there are from the top to the bottom.
    pub height: u32,
    /// The angle between the left and the right side of what it sees.
    pub field_of_view: Angle,
    /// The standard deviation of the noise of each pixel and color, in steps of the 256 that there are.
    pub noise: f64,
}

/// How a camera maps a place to a pixel.
///
/// That is `focal_px * x / z + middle_px[0]` to the right, and the same with `y` downwards. The place is relative to the camera, with `x` to the right in the picture, `y` down in it and `z` ahead. The middle of the pixel
/// in the upper left corner is at `[0, 0]`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Intrinsics {
    /// The focal length, in pixels.
    pub focal_px: f64,
    /// Where the camera points in its picture: to the right and down.
    pub middle_px: [f64; 2],
}

impl CameraConfig {
    /// How it maps places to pixels.
    pub fn intrinsics(&self) -> Intrinsics {
        let half = f64::from(self.width) / 2.0;
        Intrinsics {
            focal_px: half / libm::tan(self.field_of_view.get::<radian>() / 2.0),
            middle_px: [self.width, self.height].map(|count| (f64::from(count) - 1.0) / 2.0),
        }
    }

    fn check(&self) -> Result<(), WorldError> {
        for count in [self.width, self.height] {
            check_positive(f64::from(count), "the number of pixels of a camera")?;
        }
        let angle = self.field_of_view.get::<radian>();
        check_positive(angle, "the field of view of a camera")?;
        check_not_negative(WIDEST_VIEW.to_radians() - angle, "the field of view of a camera")?;
        check_not_negative(self.noise, "the noise of a camera")?;
        Ok(())
    }
}

/// How a camera is turned that sits on a vehicle, from its own axes to those of the vehicle, forward, right and down.
///
/// With a `tilt` of zero it looks ahead, and with a quarter of a turn it looks straight down, with the front of the vehicle at the
/// top of the picture.
pub fn camera_to_body(tilt: Angle) -> UnitQuaternion<f64> {
    let (sine, cosine) = libm::sincos(tilt.get::<radian>());
    let right = Vector3::new(0.0, 1.0, 0.0);
    let down = Vector3::new(-sine, 0.0, cosine);
    let ahead = Vector3::new(cosine, 0.0, sine);
    let axes = Rotation3::from_basis_unchecked(&[right, down, ahead]);
    UnitQuaternion::from_rotation_matrix(&axes)
}

/// A camera in its surroundings.
///
/// The same seed and the same places give the same pictures, bit for bit, however many threads there are.
#[derive(Clone, Debug)]
pub struct Camera {
    config: CameraConfig,
    scenery: Scenery,
    ground: Option<Picture>,
    rng: ChaCha12Rng,
}

impl Camera {
    /// Places a camera into these `surroundings`. It sees the walls, pillars, blocks and hills, and the ground. It doesn't see
    /// water.
    ///
    /// # Errors
    ///
    /// Returns [`WorldError::Number`] if it has no pixels, or if its field of view isn't between 0 and 170 degrees or its noise is
    /// below zero.
    pub fn new(surroundings: Surroundings, config: CameraConfig, seed: Seed) -> Result<Self, WorldError> {
        config.check()?;
        let mut rng = ChaCha12Rng::seed_from_u64(seed.run);
        rng.set_stream(u64::from(seed.vehicle.0) << 32 | CAMERA_STREAM);
        Ok(Self {
            config,
            ground: surroundings.terrain.as_ref().and_then(Picture::new),
            scenery: Scenery::new(surroundings),
            rng,
        })
    }

    /// What it is like.
    pub const fn config(&self) -> &CameraConfig {
        &self.config
    }

    /// Takes a picture from a place in metres north, east and up of the origin of the surroundings. The camera is turned by
    /// `camera_to_ned` from its own axes, as in [`Intrinsics`], to north, east and down.
    pub fn take(&mut self, place: Vector3<f64>, camera_to_ned: &UnitQuaternion<f64>) -> RgbImage {
        let mut picture = RgbImage::new(self.config.width, self.config.height);
        let view = View::new(self, place, camera_to_ned);
        let threads = thread::available_parallelism().map_or(1, NonZero::get);
        let row = usize::try_from(self.config.width)
            .unwrap_or(usize::MAX)
            .saturating_mul(3);
        let rows = usize::try_from(self.config.height).unwrap_or(usize::MAX);
        let rows_each = rows.div_ceil(threads).max(1);
        thread::scope(|scope| {
            let parts = picture.chunks_mut(row.saturating_mul(rows_each));
            for (number, part) in parts.enumerate() {
                let (view, first) = (&view, number.saturating_mul(rows_each));
                scope.spawn(move || {
                    for (pixels, down) in part.chunks_mut(row).zip(first..) {
                        view.fill_row(down, pixels);
                    }
                });
            }
        });
        self.add_noise(&mut picture);
        picture
    }

    fn add_noise(&mut self, picture: &mut RgbImage) {
        if self.config.noise <= 0.0 {
            return;
        }
        for value in picture.iter_mut() {
            let noise: f64 = StandardNormal.sample(&mut self.rng);
            *value = as_byte(self.config.noise.mul_add(noise, f64::from(*value)));
        }
    }
}

/// A camera at a place.
struct View<'a> {
    scenery: &'a Scenery,
    ground: Option<&'a Picture>,
    intrinsics: Intrinsics,
    place: Vector3<f64>,
    turn: Rotation3<f64>,
    /// The angle that one pixel takes up in the middle.
    pixel: f64,
}

impl<'a> View<'a> {
    fn new(camera: &'a Camera, place: Vector3<f64>, camera_to_ned: &UnitQuaternion<f64>) -> Self {
        let intrinsics = camera.config.intrinsics();
        Self {
            scenery: &camera.scenery,
            ground: camera.ground.as_ref(),
            intrinsics,
            place,
            turn: camera_to_ned.to_rotation_matrix(),
            pixel: intrinsics.focal_px.recip(),
        }
    }

    fn fill_row(&self, down: usize, pixels: &mut [u8]) {
        for (pixel, right) in pixels.chunks_mut(3).zip(0_u32..) {
            let color = self.color_at(f64::from(right), down as f64);
            for (value, part) in pixel.iter_mut().zip(color) {
                *value = as_byte(part * 255.0);
            }
        }
    }

    fn color_at(&self, right: f64, down: f64) -> Color {
        let [middle_right, middle_down] = self.intrinsics.middle_px;
        let ahead = Vector3::new(
            (right - middle_right) * self.pixel,
            (down - middle_down) * self.pixel,
            1.0,
        );
        let ned = self.turn * ahead.normalize();
        let ray = Ray::new(self.place, Vector3::new(ned.x, ned.y, -ned.z));
        self.scenery
            .first_hit(&ray)
            .map_or_else(|| sky(ray.direction.z), |hit| self.color_of(&ray, &hit))
    }

    fn color_of(&self, ray: &Ray, hit: &Hit) -> Color {
        // A slanted surface shows more of itself in a pixel.
        let slant = hit.normal.dot(&ray.direction).abs().max(0.02);
        let size = hit.distance * self.pixel / slant.sqrt();
        let base = match hit.surface {
            Surface::Ground => {
                let place = ray.at(hit.distance).xy();
                if let Some(color) = self.ground.and_then(|picture| picture.color_at(place, size)) {
                    return color;
                }
                GRASS
            }
            Surface::Hill => HILL,
            Surface::Solid => CONCRETE,
        };
        let light = hit.normal.dot(&Vector3::from(SUN)).max(0.0).mul_add(1.0 - SHADE, SHADE);
        let shade = light * pattern(hit.on_surface, size);
        base.map(|part| part * shade)
    }
}

/// The color of the sky, where a ray goes up this much.
fn sky(up: f64) -> Color {
    let part = libm::sin(up.clamp(0.0, 1.0) * PI / 2.0);
    let mut parts = HORIZON.into_iter().zip(ZENITH);
    std::array::from_fn(|_| parts.next().map_or(0.0, |(low, high)| (high - low).mul_add(part, low)))
}

fn as_byte(value: f64) -> u8 {
    value.round().clamp(0.0, 255.0).to_u8().unwrap_or_default()
}

#[cfg(test)]
mod tests;
