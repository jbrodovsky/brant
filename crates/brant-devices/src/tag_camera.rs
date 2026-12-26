//! A camera that looks at printed AprilTags.

use num_traits::ToPrimitive;
use rand_chacha::ChaCha12Rng;
use rand_core::SeedableRng;
use rand_distr::{Distribution, StandardNormal};
use strapdown::nalgebra::{Vector2, Vector3};
use strapdown::uom::si::f64::Length;
use strapdown::uom::si::length::meter;
use strapdown::{Body, Ltp, Position, Rot, Vec3};
use strapdown_physics::Seed;

/// Its number among the streams of random numbers of one seed.
const PICTURE_STREAM: u64 = 301;

/// How many of the tags of the family tag36h11 it can print: those with the numbers from 0 on.
pub const PRINTED_TAGS: u16 = 32;

/// Their patterns. The first number is that of the first cell of [`CELLS`], a one for white.
const PATTERNS: [u64; PRINTED_TAGS as usize] = [
    0xd_7e00_984b,
    0xd_da66_4ca7,
    0xd_c4a1_c821,
    0xe_17b4_70e9,
    0xe_f91d_01b1,
    0xf_429c_dd73,
    0x0_5da2_9225,
    0x1_106c_ba43,
    0x2_23be_d79d,
    0x2_1f51_213c,
    0x3_3eb1_9ca6,
    0x3_f76e_b0f8,
    0x4_69a9_7414,
    0x4_5dcf_e0b0,
    0x4_a646_5f72,
    0x5_1801_db96,
    0x5_eb94_6b4e,
    0x6_8a7c_c2ec,
    0x6_f0ba_2652,
    0x7_8765_559d,
    0x8_7b83_d129,
    0x8_6cc4_a5c5,
    0x8_b64d_f90f,
    0x9_c577_b611,
    0xa_3810_f2f5,
    0xa_f4d7_5b83,
    0xb_59a0_3fef,
    0xb_b109_6f85,
    0xd_1b92_fc76,
    0xd_0dd5_09d2,
    0xe_2cfd_a160,
    0x2_ff49_7c63,
];

/// In which order the cells of a tag are numbered: from the upper left, clockwise, one quarter after the other. Each is a column and
/// a row, and those with the pattern go from 1 to 6.
const CELLS: [(u8, u8); 36] = [
    (1, 1),
    (2, 1),
    (3, 1),
    (4, 1),
    (5, 1),
    (2, 2),
    (3, 2),
    (4, 2),
    (3, 3),
    (6, 1),
    (6, 2),
    (6, 3),
    (6, 4),
    (6, 5),
    (5, 2),
    (5, 3),
    (5, 4),
    (4, 3),
    (6, 6),
    (5, 6),
    (4, 6),
    (3, 6),
    (2, 6),
    (5, 5),
    (4, 5),
    (3, 5),
    (4, 4),
    (1, 6),
    (1, 5),
    (1, 4),
    (1, 3),
    (1, 2),
    (2, 5),
    (2, 4),
    (2, 3),
    (3, 4),
];

/// How bright paper and ink are.
const WHITE: f64 = 215.0;
const BLACK: f64 = 35.0;

/// Each pixel is the mean of so many points along each axis.
const POINTS: u32 = 3;

/// The camera and its lens.
#[derive(Clone, Copy, Debug)]
pub struct TagCameraConfig {
    /// How many pixels a picture has in a row, and how many rows.
    pub size: [u32; 2],
    /// The focal length in pixels, across and down.
    pub focal_length: [f64; 2],
    /// Where it looks exactly ahead, in pixels from the middle of the first one.
    pub middle: [f64; 2],
    /// How the lens bends lines, with the five numbers of `OpenCV`: `k1`, `k2`, `p1`, `p2` and `k3`.
    pub distortion: [f64; 5],
    /// How unsharp it is: the standard deviation in pixels.
    pub blur: f64,
    /// The standard deviation of the noise of a pixel, of 255.
    pub noise: f64,
}

/// A tag on white paper.
#[derive(Clone, Copy, Debug)]
pub struct PrintedTag {
    /// Its number, below [`PRINTED_TAGS`]. Paper with a larger one is all black.
    pub number: u16,
    /// The length of an edge of its black border.
    pub size: Length,
    /// Its middle: north, east and down.
    pub middle: Vec3<Ltp, Position>,
    /// Which way its right edge is for somebody who reads it: north, east and down, with a length of one.
    pub right: [f64; 3],
    /// The same for its lower edge.
    pub down: [f64; 3],
}

/// A tag and what doesn't change with the ray that meets it.
struct Sheet {
    normal: Vector3<f64>,
    /// How far away it is along its normal.
    away: f64,
    /// Along the edges, so long that a cell counts as one.
    right: Vector3<f64>,
    down: Vector3<f64>,
    middle: Vector3<f64>,
    pattern: u64,
}

/// A camera that takes pictures of tags in front of a wall with a pattern of its own.
#[derive(Clone, Debug)]
pub struct TagCamera {
    config: TagCameraConfig,
    /// For each pixel, how far to the right and down a ray goes on each metre ahead.
    rays: Vec<Vector2<f64>>,
    random: ChaCha12Rng,
}

impl TagCamera {
    /// Works out where each pixel looks.
    pub fn new(config: TagCameraConfig, seed: Seed) -> Self {
        let mut random = ChaCha12Rng::seed_from_u64(seed.run);
        random.set_stream(u64::from(seed.vehicle.0) << 32 | PICTURE_STREAM);
        let [across, down] = config.size;
        let pixels = (0..down).flat_map(|row| (0..across).map(move |column| (f64::from(column), f64::from(row))));
        let rays = pixels.map(|(column, row)| ray(&config, column, row)).collect();
        Self { config, rays, random }
    }

    /// A picture row by row, from the upper left: 0 is black and 255 is white.
    ///
    /// `place` is that of the lens. `attitude` is that of a vehicle with the camera at its nose: the first axis is ahead, the second
    /// to the right and the third down.
    pub fn take(&mut self, place: Vec3<Ltp, Position>, attitude: Rot<Body, Ltp>, tags: &[PrintedTag]) -> Vec<u8> {
        let eye = place.get::<meter>();
        let sheets: Vec<_> = tags.iter().map(|tag| Sheet::new(tag, &eye)).collect();
        let [ahead, right, below] = [Vector3::x(), Vector3::y(), Vector3::z()].map(|axis| attitude.raw() * axis);
        let points: Vec<_> = (0..POINTS)
            .map(|point| (f64::from(point) + 0.5) / f64::from(POINTS) - 0.5)
            .collect();
        let [across, down] = self.config.focal_length;
        let bright: Vec<f64> = self
            .rays
            .iter()
            .map(|ray| {
                let mut sum = 0.0;
                for x in &points {
                    for y in &points {
                        let ray = ahead + right * (ray.x + x / across) + below * (ray.y + y / down);
                        sum += brightness(&sheets, &ray);
                    }
                }
                sum / f64::from(POINTS).powi(2)
            })
            .collect();
        let blurred = blurred(&bright, self.config.size, self.config.blur);
        let noisy = blurred.into_iter().map(|bright| {
            let noise: f64 = StandardNormal.sample(&mut self.random);
            let bright = (bright + noise * self.config.noise).round().clamp(0.0, 255.0);
            bright.to_u8().unwrap_or(u8::MAX)
        });
        noisy.collect()
    }
}

/// Where a pixel looks: undoes the lens step by step.
fn ray(config: &TagCameraConfig, column: f64, row: f64) -> Vector2<f64> {
    let [k1, k2, p1, p2, k3] = config.distortion;
    let ([across, down], [middle, center]) = (config.focal_length, config.middle);
    let bent = Vector2::new((column - middle) / across, (row - center) / down);
    let mut ray = bent;
    for _ in 0..30 {
        let squared = ray.dot(&ray);
        let radial = 1.0 + k1 * squared + k2 * squared.powi(2) + k3 * squared.powi(3);
        let (x, y) = (ray.x, ray.y);
        let sideways = Vector2::new(
            2.0 * p1 * x * y + p2 * (squared + 2.0 * x * x),
            p1 * (squared + 2.0 * y * y) + 2.0 * p2 * x * y,
        );
        ray = (bent - sideways) / radial;
    }
    ray
}

impl Sheet {
    fn new(tag: &PrintedTag, eye: &Vector3<f64>) -> Self {
        let cell = tag.size.get::<meter>() / 8.0;
        let (right, down) = (Vector3::from(tag.right), Vector3::from(tag.down));
        let normal = right.cross(&down);
        let middle = tag.middle.get::<meter>() - eye;
        Self {
            normal,
            away: normal.dot(&middle),
            right: right / cell,
            down: down / cell,
            middle,
            pattern: PATTERNS.get(usize::from(tag.number)).copied().unwrap_or(0),
        }
    }

    /// How far away the ray meets the paper, and how bright it is there. `None` if it doesn't, or only from behind.
    fn meet(&self, ray: &Vector3<f64>) -> Option<(f64, f64)> {
        let along = self.normal.dot(ray);
        let distance = self.away / along;
        (along > 0.0 && distance > 0.0).then_some(())?;
        let place = ray * distance - self.middle;
        // The black border is 8 cells wide, and the paper 10.
        let column = self.right.dot(&place) + 4.0;
        let row = self.down.dot(&place) + 4.0;
        let is_on = |cell: f64, from: f64, to: f64| (from..to).contains(&cell);
        (is_on(column, -1.0, 9.0) && is_on(row, -1.0, 9.0)).then_some(())?;
        if !is_on(column, 0.0, 8.0) || !is_on(row, 0.0, 8.0) {
            return Some((distance, WHITE));
        }
        let cell = (column.floor().to_u8()?, row.floor().to_u8()?);
        let number = CELLS.iter().position(|other| *other == cell);
        let is_white = number.is_some_and(|number| {
            let below = 35_usize.saturating_sub(number);
            below
                .to_u32()
                .is_some_and(|below| self.pattern.unbounded_shr(below) & 1 == 1)
        });
        Some((distance, if is_white { WHITE } else { BLACK }))
    }
}

/// What a ray sees: the nearest paper, or the wall behind.
fn brightness(sheets: &[Sheet], ray: &Vector3<f64>) -> f64 {
    let met = sheets.iter().filter_map(|sheet| sheet.meet(ray));
    let nearest = met.min_by(|(one, _), (other, _)| one.total_cmp(other));
    nearest.map_or_else(|| wall(ray), |(_, bright)| bright)
}

/// Bricks of many greys, so that there is something to mistake for a tag.
fn wall(ray: &Vector3<f64>) -> f64 {
    let ray = ray.normalize();
    let cell = ray.map(|along| (along * 14.0).floor());
    let mixed = (cell.x * 12.9898 + cell.y * 78.233 + cell.z * 37.719).sin() * 43_758.545;
    70.0 + 110.0 * (mixed - mixed.floor())
}

/// Each pixel together with those around it, less the further they are away.
fn blurred(bright: &[f64], size: [u32; 2], blur: f64) -> Vec<f64> {
    let width = size.map(|side| side as usize);
    let [across, _] = width;
    if blur <= 0.0 || across == 0 {
        return bright.to_vec();
    }
    let sideways: Vec<f64> = bright
        .chunks_exact(across)
        .flat_map(|row| smooth(row, 1, blur))
        .collect();
    smooth(&sideways, across, blur)
}

/// Mixes each number with those that are so many `apart` from it.
fn smooth(numbers: &[f64], apart: usize, blur: f64) -> Vec<f64> {
    let weights: Vec<(usize, f64)> = (0..4_u32)
        .map(|step| {
            let weight = (-0.5 * (f64::from(step) / blur).powi(2)).exp();
            ((step as usize).saturating_mul(apart), weight)
        })
        .collect();
    let mixed = numbers.iter().enumerate().map(|(here, number)| {
        let (mut sum, mut all) = (0.0, 0.0);
        for (offset, weight) in &weights {
            for there in [here.checked_sub(*offset), here.checked_add(*offset)] {
                // At the edge of the picture, it goes on as it is there.
                sum += weight * there.and_then(|there| numbers.get(there)).unwrap_or(number);
                all += weight;
            }
        }
        sum / all
    });
    mixed.collect()
}
