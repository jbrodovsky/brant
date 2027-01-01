//! Finds tags in a picture.

use num_traits::ToPrimitive;
use strapdown::nalgebra::{Matrix3, Vector2, Vector3};

use crate::tags::family::{self, Decoded, INSIDE};
use crate::tags::homography::Homography;
use crate::tags::quad::{self, Corners};
use crate::tags::{Picture, regions};

/// A tag with its black border is this many cells wide.
const WIDTH: u32 = INSIDE.saturating_add(2);

/// White and black have to be further apart than this, on a tag.
const LEAST_CONTRAST: f64 = 12.0;

/// What a detector takes for a tag.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DetectorConfig {
    /// How long the edges of a tag have to be in the picture, in pixels. Its cells are an eighth of that, and with less than two
    /// pixels for each, they can't be read.
    pub smallest_edge: f64,
    /// So many of the 36 cells inside may have the wrong colour. More of them find a dirty tag, and now and then one that isn't
    /// there.
    pub most_wrong_cells: u32,
}

impl Default for DetectorConfig {
    fn default() -> Self {
        Self {
            smallest_edge: 16.0,
            most_wrong_cells: 1,
        }
    }
}

/// A tag in a picture.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SeenTag {
    /// Its number.
    pub number: u16,
    /// The corners of its black border in pixels: to the right and down from the middle of the first pixel. On the upright tag, they
    /// are the upper left, upper right, lower right and lower left one.
    pub corners: [Vector2<f64>; 4],
    /// How many of its cells had the wrong colour.
    pub wrong_cells: u32,
}

impl SeenTag {
    /// Whether the middle of the other one is inside of it.
    fn is_around(&self, other: &Self) -> bool {
        let middle = other.corners.iter().sum::<Vector2<f64>>() / 4.0;
        let next = self.corners.iter().cycle().skip(1);
        self.corners.iter().zip(next).all(|(from, to)| {
            let (along, across) = (to - from, middle - from);
            along.x * across.y - along.y * across.x > 0.0
        })
    }
}

/// Finds the tags of the family tag36h11 in a picture.
///
/// The same picture always gives the same tags in the same order: that of their numbers. A tag has to be flat, whole and in front
/// of something bright: its white margin counts.
///
/// This follows Wang and Olson, "AprilTag 2: Efficient and robust fiducial detection", IROS 2016, with simpler parts where they are
/// good enough.
pub fn find_tags(picture: &Picture<'_>, config: &DetectorConfig) -> Vec<SeenTag> {
    // An edge of so many pixels has about as many points, or more if it is slanted.
    let least_points = (4.0 * config.smallest_edge * 0.8)
        .max(20.0)
        .to_usize()
        .unwrap_or(usize::MAX);
    let borders = regions::borders(picture, least_points);
    let mut found: Vec<SeenTag> = borders
        .iter()
        .filter_map(|border| quad::fit(border, config.smallest_edge * 0.9))
        .filter_map(|corners| read(picture, &corners, config))
        .collect();
    found.sort_by_key(|tag| (tag.number, tag.wrong_cells));
    // The border of a tag can be found twice.
    let mut tags: Vec<SeenTag> = Vec::with_capacity(found.len());
    for tag in found {
        if !tags
            .iter()
            .any(|better| better.number == tag.number && better.is_around(&tag))
        {
            tags.push(tag);
        }
    }
    tags
}

/// The tag with these corners, if it is one.
fn read(picture: &Picture<'_>, corners: &Corners, config: &DetectorConfig) -> Option<SeenTag> {
    let corners = quad::refine(picture, corners)?;
    let [first, second, third, fourth] = corners;
    let side = f64::from(WIDTH);
    let homography = Homography::between(&[
        (Vector2::zeros(), first),
        (Vector2::new(side, 0.0), second),
        (Vector2::new(side, side), third),
        (Vector2::new(0.0, side), fourth),
    ])?;
    let cells = Cells { picture, homography };
    let decoded = family::decode(cells.inside()?, config.most_wrong_cells)?;
    Some(SeenTag {
        number: decoded.number,
        corners: upright(corners, decoded),
        wrong_cells: decoded.wrong_cells,
    })
}

/// The corners in the order that they have on the upright tag.
const fn upright(corners: Corners, decoded: Decoded) -> Corners {
    let mut corners = corners;
    // A turn to the right brings the last corner to the place of the first.
    corners.rotate_right(decoded.quarter_turns as usize);
    corners
}

/// The cells of a tag in the picture. The upper left corner of its border is at zero, and each cell has a width of one.
struct Cells<'a> {
    picture: &'a Picture<'a>,
    homography: Homography,
}

/// How bright a colour is across the tag: more on the side where the light is.
struct Light(Vector3<f64>);

impl Light {
    /// The plane through these brightnesses with the least squares.
    fn through(samples: &[(Vector2<f64>, f64)]) -> Option<Self> {
        let mut rows = Matrix3::zeros();
        let mut sides = Vector3::zeros();
        for (place, brightness) in samples {
            let row = Vector3::new(place.x, place.y, 1.0);
            rows += row * row.transpose();
            sides += row * *brightness;
        }
        Some(Self(rows.cholesky()?.solve(&sides)))
    }

    fn at(&self, place: Vector2<f64>) -> f64 {
        self.0.dot(&Vector3::new(place.x, place.y, 1.0))
    }
}

impl Cells<'_> {
    /// The brightness in the middle of a cell.
    fn sample(&self, column: i32, row: i32) -> Option<(Vector2<f64>, f64)> {
        let middle = Vector2::new(f64::from(column) + 0.5, f64::from(row) + 0.5);
        Some((middle, self.picture.sample(self.homography.see(middle))?))
    }

    /// The brightness of the square ring of cells between two corners.
    fn ring(&self, first: i32, last: i32) -> Vec<(Vector2<f64>, f64)> {
        let sides = (first..=last).flat_map(|step| [(step, first), (step, last), (first, step), (last, step)]);
        sides.filter_map(|(column, row)| self.sample(column, row)).collect()
    }

    /// The colours inside of the border, with a one for each white cell.
    fn inside(&self) -> Option<u64> {
        let width = i32::try_from(WIDTH).ok()?;
        let last = width.saturating_sub(1);
        let black = Light::through(&self.ring(0, last))?;
        let white = Light::through(&self.ring(-1, width))?;
        let mut cells = 0;
        for row in 1..last {
            for column in 1..last {
                let (place, brightness) = self.sample(column, row)?;
                let (black, white) = (black.at(place), white.at(place));
                (white - black > LEAST_CONTRAST).then_some(())?;
                cells = cells << 1 | u64::from(brightness > black.midpoint(white));
            }
        }
        Some(cells)
    }
}
