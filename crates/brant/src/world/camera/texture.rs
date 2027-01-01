//! What surfaces look like: the picture of the ground, and a pattern for all else.

use image::RgbImage;
use image::imageops::{self, FilterType};
use num_traits::ToPrimitive as _;
use strapdown::nalgebra::Vector2;

use crate::world::Terrain;

/// Red, green and blue from 0 to 1.
pub(super) type Color = [f64; 3];

/// The lengths of the waves of the pattern in metres, and how strong each is.
const WAVES: [(f64, f64); 6] = [
    (40.0, 0.20),
    (11.0, 0.20),
    (3.1, 0.22),
    (0.9, 0.22),
    (0.23, 0.22),
    (0.06, 0.20),
];

/// The picture of the ground, with smaller ones for when it is far away.
#[derive(Clone, Debug)]
pub(super) struct Picture {
    /// Each has half of the pixels of the one before along each side.
    smaller_and_smaller: Vec<RgbImage>,
    south_west: Vector2<f64>,
    size: Vector2<f64>,
}

impl Picture {
    /// `None` if the ground has no picture.
    pub(super) fn new(terrain: &Terrain) -> Option<Self> {
        let mut pictures = vec![terrain.picture()?.clone()];
        while let Some(last) = pictures.last().filter(|last| last.width().min(last.height()) > 8) {
            pictures.push(imageops::resize(
                last,
                last.width().div_ceil(2),
                last.height().div_ceil(2),
                FilterType::Triangle,
            ));
        }
        Some(Self {
            smaller_and_smaller: pictures,
            south_west: Vector2::from(terrain.south_west_m),
            size: Vector2::from(terrain.size_m),
        })
    }

    /// The color at a place north and east, spread over `size` metres. `None` beyond the picture.
    pub(super) fn color_at(&self, place: Vector2<f64>, size: f64) -> Option<Color> {
        let part = (place - self.south_west).component_div(&self.size);
        if !(0.0..=1.0).contains(&part.x) || !(0.0..=1.0).contains(&part.y) {
            return None;
        }
        let first = self.smaller_and_smaller.first()?;
        let pixel = self.size.y / f64::from(first.width());
        let last = self.smaller_and_smaller.len().saturating_sub(1);
        let level = libm::log2(size / pixel).clamp(0.0, last as f64);
        let near = level.floor().to_usize()?;
        // The rows of a picture go from the north to the south.
        let across = Vector2::new(part.y, 1.0 - part.x);
        let color = between(self.smaller_and_smaller.get(near)?, across);
        let Some(next) = self.smaller_and_smaller.get(near.saturating_add(1)) else {
            return Some(color);
        };
        Some(mix(color, between(next, across), level.fract()))
    }
}

/// The color between the four nearest pixels, at a part of the way to the right and down.
fn between(picture: &RgbImage, part: Vector2<f64>) -> Color {
    let along = |part: f64, count: u32| {
        let last = count.saturating_sub(1);
        let at = part.mul_add(f64::from(count), -0.5).clamp(0.0, f64::from(last));
        let before = at.to_u32().unwrap_or_default();
        (before, before.saturating_add(1).min(last), at.fract())
    };
    let (left, right, to_right) = along(part.x, picture.width());
    let (top, bottom, to_bottom) = along(part.y, picture.height());
    let row = |down| mix(pixel(picture, left, down), pixel(picture, right, down), to_right);
    mix(row(top), row(bottom), to_bottom)
}

fn pixel(picture: &RgbImage, right: u32, down: u32) -> Color {
    picture
        .get_pixel_checked(right, down)
        .map_or([0.0; 3], |pixel| pixel.0.map(|value| f64::from(value) / 255.0))
}

fn mix(first: Color, second: Color, part: f64) -> Color {
    let ([a, b, c], [x, y, z]) = (first, second);
    [(a, x), (b, y), (c, z)].map(|(from, to)| (to - from).mul_add(part, from))
}

/// How bright a surface is at a place on it, around 1. Waves that are shorter than the `size` of a pixel don't show.
pub(super) fn pattern(place: Vector2<f64>, size: f64) -> f64 {
    let waves = WAVES.iter().zip(1_u32..).map(|((length, strength), number)| {
        let shows = (length / size / 2.0 - 1.0).clamp(0.0, 1.0);
        if shows <= 0.0 {
            return 0.0;
        }
        shows * strength * smooth_noise(place / *length, number)
    });
    (1.0 + waves.sum::<f64>()).max(0.05)
}

/// A number from -1 to 1 that changes smoothly from one whole number to the next.
fn smooth_noise(place: Vector2<f64>, number: u32) -> f64 {
    let corner = place.map(f64::floor);
    let [to_x, to_y] = <[f64; 2]>::from(place - corner).map(|part| part * part * (-2.0f64).mul_add(part, 3.0));
    let value = |x: f64, y: f64| noise(corner.x + x, corner.y + y, number);
    let row = |y| (value(1.0, y) - value(0.0, y)).mul_add(to_x, value(0.0, y));
    (row(1.0) - row(0.0)).mul_add(to_y, row(0.0))
}

/// A number from -1 to 1 that looks like chance, but is always the same for two whole numbers.
fn noise(x: f64, y: f64, number: u32) -> f64 {
    let bits = |whole: f64| whole.to_i64().unwrap_or_default().cast_unsigned();
    let mut mixed = u64::from(number).wrapping_mul(0x9E37_79B9_7F4A_7C15);
    for part in [bits(x), bits(y)] {
        mixed = (mixed ^ part).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        mixed = (mixed ^ (mixed >> 29)).wrapping_mul(0x94D0_49BB_1331_11EB);
        mixed ^= mixed >> 32;
    }
    let low = u32::try_from(mixed & 0xFFFF_FFFF).unwrap_or_default();
    f64::from(low) / f64::from(u32::MAX) * 2.0 - 1.0
}
