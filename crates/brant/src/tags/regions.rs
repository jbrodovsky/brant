//! Splits a picture into black and white, and finds the borders between them.
//!
//! This follows Wang and Olson, "AprilTag 2: Efficient and robust fiducial detection", IROS 2016.

use num_traits::ToPrimitive;
use strapdown::nalgebra::Vector2;

use crate::tags::Picture;

/// A tile has so many pixels on each side. The brightest and the darkest pixel around it say what is black there.
const TILE: usize = 4;

/// Where the brightest and the darkest pixel are nearer to each other than this, there is no border.
const LEAST_CONTRAST: u8 = 12;

/// What a pixel is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Shade {
    /// Everything around it is about as bright.
    Plain,
    Black,
    White,
}

/// The darkest and the brightest pixel of a tile.
#[derive(Clone, Copy, Debug)]
struct Extent {
    darkest: u8,
    brightest: u8,
}

const NOTHING: Extent = Extent {
    darkest: u8::MAX,
    brightest: u8::MIN,
};

impl Extent {
    fn with(self, other: Self) -> Self {
        Self {
            darkest: self.darkest.min(other.darkest),
            brightest: self.brightest.max(other.brightest),
        }
    }

    const fn shade(self, pixel: u8) -> Shade {
        if self.brightest.saturating_sub(self.darkest) < LEAST_CONTRAST {
            return Shade::Plain;
        }
        if pixel > self.darkest.midpoint(self.brightest) {
            Shade::White
        } else {
            Shade::Black
        }
    }
}

/// The points between one black and one white region. Each is in the middle between a black and a white pixel.
pub(crate) type Border = Vec<Vector2<f64>>;

/// All borders with at least `least_points` points.
pub(crate) fn borders(picture: &Picture<'_>, least_points: usize) -> Vec<Border> {
    let shades = shades(picture);
    let mut regions = Regions::of(&shades, picture.width());
    let mut points = Vec::new();
    for (row, line) in shades.chunks_exact(picture.width()).enumerate() {
        let first = row.saturating_mul(picture.width());
        for (column, shade) in line.iter().enumerate() {
            if *shade == Shade::Plain {
                continue;
            }
            let here = first.saturating_add(column);
            // The right one is only a neighbour if this isn't the last in its row.
            let right = line
                .get(column.saturating_add(1))
                .map(|other| (here.saturating_add(1), *other));
            let below = here.saturating_add(picture.width());
            let below = shades.get(below).map(|other| (below, *other));
            for (neighbour, offset) in [(right, (0.5, 0.0)), (below, (0.0, 0.5))] {
                let Some((there, other)) = neighbour else { continue };
                if other == Shade::Plain || other == *shade {
                    continue;
                }
                let (black, white) = if other == Shade::White {
                    (here, there)
                } else {
                    (there, here)
                };
                let point = Vector2::new(column as f64 + offset.0, row as f64 + offset.1);
                points.push(((regions.root(black), regions.root(white)), point));
            }
        }
    }
    // Stable, so that the same picture always gives the same.
    points.sort_by_key(|(regions, _)| *regions);
    points
        .chunk_by(|(one, _), (other, _)| one == other)
        .filter(|border| border.len() >= least_points)
        .map(|border| border.iter().map(|(_, point)| *point).collect())
        .collect()
}

/// What each pixel is, by the brightest and the darkest one around it.
fn shades(picture: &Picture<'_>) -> Vec<Shade> {
    let across = picture.width().div_ceil(TILE);
    let mut tiles = vec![NOTHING; across.saturating_mul(picture.height().div_ceil(TILE))];
    for (rows, tiles) in picture
        .pixels()
        .chunks(picture.width().saturating_mul(TILE))
        .zip(tiles.chunks_exact_mut(across))
    {
        for row in rows.chunks_exact(picture.width()) {
            for (pixels, tile) in row.chunks(TILE).zip(tiles.iter_mut()) {
                for pixel in pixels {
                    *tile = tile.with(Extent {
                        darkest: *pixel,
                        brightest: *pixel,
                    });
                }
            }
        }
    }
    let around = with_neighbours(&tiles, across);
    let mut shades = Vec::with_capacity(picture.pixels().len());
    for (row, pixels) in picture.rows().enumerate() {
        let tiles = around
            .chunks_exact(across)
            .nth(row.div_euclid(TILE))
            .unwrap_or_default();
        for (pixels, tile) in pixels.chunks(TILE).zip(tiles) {
            shades.extend(pixels.iter().map(|pixel| tile.shade(*pixel)));
        }
    }
    shades
}

/// Each tile together with the eight around it.
fn with_neighbours(tiles: &[Extent], across: usize) -> Vec<Extent> {
    let sideways: Vec<_> = tiles.chunks_exact(across).flat_map(three_each).collect();
    let rows: Vec<_> = sideways.chunks_exact(across).collect();
    let mut around = Vec::with_capacity(tiles.len());
    for (number, row) in rows.iter().enumerate() {
        let above = number.checked_sub(1).and_then(|above| rows.get(above)).unwrap_or(row);
        let below = rows.get(number.saturating_add(1)).unwrap_or(row);
        let columns = row.iter().zip(above.iter()).zip(below.iter());
        around.extend(columns.map(|((middle, above), below)| middle.with(*above).with(*below)));
    }
    around
}

/// Each of a row together with the one before and the one after it.
fn three_each(row: &[Extent]) -> Vec<Extent> {
    let mut before = NOTHING;
    let mut row = row.iter().copied().peekable();
    let mut together = Vec::new();
    while let Some(tile) = row.next() {
        let after = row.peek().copied().unwrap_or(NOTHING);
        together.push(before.with(tile).with(after));
        before = tile;
    }
    together
}

/// Which pixels belong together: a forest in which each pixel points to another one of its region.
struct Regions(Vec<u32>);

impl Regions {
    /// Joins each pixel with those of the same shade beside and below it.
    fn of(shades: &[Shade], width: usize) -> Self {
        // Pictures with more than 2^32 pixels don't exist. If one did, its last pixels would belong to nothing.
        let mut regions = Self((0..shades.len()).map(|pixel| pixel.to_u32().unwrap_or(0)).collect());
        for (row, line) in shades.chunks_exact(width).enumerate() {
            let first = row.saturating_mul(width);
            let below = shades.get(first.saturating_add(width)..).unwrap_or_default();
            for (column, shade) in line.iter().enumerate() {
                if *shade == Shade::Plain {
                    continue;
                }
                let here = first.saturating_add(column);
                if line.get(column.saturating_add(1)) == Some(shade) {
                    regions.join(here, here.saturating_add(1));
                }
                if below.get(column) == Some(shade) {
                    regions.join(here, here.saturating_add(width));
                }
            }
        }
        regions
    }

    /// The pixel that stands for the region of this one.
    fn root(&mut self, pixel: usize) -> usize {
        let mut pixel = pixel;
        loop {
            let parent = self.parent(pixel);
            if parent == pixel {
                return pixel;
            }
            // Shortens the way for the next one who asks.
            let grandparent = self.parent(parent);
            self.point(pixel, grandparent);
            pixel = grandparent;
        }
    }

    fn join(&mut self, one: usize, other: usize) {
        let (one, other) = (self.root(one), self.root(other));
        // The first pixel of a region stands for it.
        self.point(one.max(other), one.min(other));
    }

    fn parent(&self, pixel: usize) -> usize {
        self.0.get(pixel).map_or(pixel, |parent| *parent as usize)
    }

    fn point(&mut self, pixel: usize, to: usize) {
        if let (Some(parent), Some(to)) = (self.0.get_mut(pixel), to.to_u32()) {
            *parent = to;
        }
    }
}
