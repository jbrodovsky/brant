//! Real ground: heights on a grid, and a picture of what lies on it.

use std::fmt;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use image::RgbImage;
use num_traits::ToPrimitive as _;
use serde::{Deserialize, Serialize};
use strapdown::nalgebra::Vector2;

use crate::world::{SurroundingsError, WorldError};

/// How far from the middle of a pixel its bend reaches, in metres. A bend on the spot would give a vehicle that drives over it a kick.
const HALF_OF_A_BEND_M: f64 = 0.5;

/// Real ground, as a map of its heights and, if there is one, a picture from above that lies on it.
///
/// It takes the place of the level ground. **Heights count from the ground at the origin**, so the vehicle stands on the ground
/// where it starts, whatever the map says is the height there. Outside of the map, the ground goes on as high as at its edge.
///
/// The files are named relative to the one that describes the surroundings.
///
/// The heights are a PNG with one channel of 16 bits. Its rows go from the north to the south and its columns from the west to the
/// east, as on any map. The height of a pixel is that of the ground in its middle, and between them the ground is even.
///
/// The picture is a PNG or a JPEG that covers the same area, with the north at the top. It can have more or fewer pixels.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Terrain {
    /// The file with the heights.
    pub heights: PathBuf,
    /// The file with the picture.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub picture: Option<PathBuf>,
    /// How far north and how far east the south-west corner of both is.
    pub south_west_m: [f64; 2],
    /// How far they reach from there to the north and to the east.
    pub size_m: [f64; 2],
    /// How much higher the ground is where the value of a pixel is one more.
    pub height_step_m: f64,
    /// Whom to thank for the map and the picture. Many licenses ask to show that.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub credit: String,
    /// What was read from the files.
    #[serde(skip)]
    pub(super) relief: Relief,
}

/// The files of a [`Terrain`], once they are read.
#[derive(Clone, Default)]
pub(super) struct Relief(Option<Arc<Read>>);

struct Read {
    /// How many rows and columns there are.
    size: [usize; 2],
    /// Row by row from the south, each from the west, above the ground at the origin.
    heights: Vec<f64>,
    picture: Option<RgbImage>,
}

impl PartialEq for Relief {
    /// The names of the files are compared already.
    fn eq(&self, _: &Self) -> bool {
        true
    }
}

impl fmt::Debug for Relief {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match &self.0 {
            Some(read) => write!(f, "{} by {} heights", read.size[0], read.size[1]),
            None => f.write_str("not read"),
        }
    }
}

impl Terrain {
    /// Reads the files, which are named relative to `folder`.
    pub(super) fn read(&mut self, folder: &Path) -> Result<(), WorldError> {
        self.check().map_err(broken)?;
        let path = folder.join(&self.heights);
        let heights = open(&path)?;
        let image::DynamicImage::ImageLuma16(heights) = heights else {
            return Err(broken("`heights`: it isn't a PNG with one channel of 16 bits"));
        };
        let size = [heights.height(), heights.width()].map(|count| usize::try_from(count).unwrap_or(usize::MAX));
        if size.iter().any(|count| *count < 2) {
            return Err(broken("`heights`: it needs two rows and two columns or more"));
        }
        let picture = self.picture.as_ref().map(|picture| open(&folder.join(picture)));
        let picture = picture.transpose()?.map(image::DynamicImage::into_rgb8);
        let mut read = Read {
            size,
            // The rows of a picture go to the south.
            heights: heights
                .rows()
                .rev()
                .flatten()
                .map(|pixel| f64::from(pixel.0[0]) * self.height_step_m)
                .collect(),
            picture,
        };
        let origin = self.height_in(&read, Vector2::zeros());
        read.heights.iter_mut().for_each(|height| *height -= origin);
        self.relief = Relief(Some(Arc::new(read)));
        Ok(())
    }

    /// How high the ground is above that at the origin, at a place north and east in metres.
    pub fn height_at(&self, place: Vector2<f64>) -> f64 {
        self.relief.0.as_ref().map_or(0.0, |read| self.height_in(read, place))
    }

    /// How much higher the ground is one metre to the north, and one to the east. Around the middle of a pixel, where one even piece
    /// meets the next, it is between those of the two.
    pub fn incline_at(&self, place: Vector2<f64>) -> [f64; 2] {
        [Vector2::x(), Vector2::y()].map(|along| {
            let step = along * HALF_OF_A_BEND_M;
            (self.height_at(place + step) - self.height_at(place - step)) / (2.0 * HALF_OF_A_BEND_M)
        })
    }

    fn height_in(&self, read: &Read, place: Vector2<f64>) -> f64 {
        let along = |axis: usize| -> Option<(usize, f64)> {
            let count = *read.size.get(axis)?;
            let pixel = self.size_m.get(axis)? / as_number(count);
            let from_corner = place.get(axis)? - self.south_west_m.get(axis)?;
            // The first height is half a pixel from the edge.
            let at = (from_corner / pixel - 0.5).clamp(0.0, as_number(count.saturating_sub(1)));
            let before = at.to_usize()?.min(count.saturating_sub(2));
            Some((before, at - as_number(before)))
        };
        let height = |north: usize, east: usize| {
            let index = north.checked_mul(read.size[1])?.checked_add(east)?;
            read.heights.get(index).copied()
        };
        let mixed = || {
            let ((north, to_north), (east, to_east)) = (along(0)?, along(1)?);
            let (next_north, next_east) = (north.checked_add(1)?, east.checked_add(1)?);
            let row = |north| Some(mix(height(north, east)?, height(north, next_east)?, to_east));
            Some(mix(row(north)?, row(next_north)?, to_north))
        };
        mixed().unwrap_or_default()
    }

    /// The picture that lies on it, with the north at the top.
    pub fn picture(&self) -> Option<&RgbImage> {
        self.relief.0.as_ref()?.picture.as_ref()
    }

    /// The least and the greatest height.
    pub fn lowest_and_highest(&self) -> [f64; 2] {
        let heights = self.relief.0.iter().flat_map(|read| &read.heights);
        heights.fold([0.0; 2], |[lowest, highest], height| {
            [f64::min(lowest, *height), f64::max(highest, *height)]
        })
    }

    /// How many heights there are to the north and to the east.
    pub fn count(&self) -> [usize; 2] {
        self.relief.0.as_ref().map_or([0; 2], |read| read.size)
    }

    /// How much the ground rises over a metre at most.
    pub(super) fn steepness(&self) -> f64 {
        let Some(read) = &self.relief.0 else {
            return 0.0;
        };
        let [rows, columns] = read.size;
        let [north, east] = self.size_m;
        let steepest = |rises: &mut dyn Iterator<Item = f64>, step: f64| rises.fold(0.0, f64::max) / step;
        let rise = |(one, next): (&f64, &f64)| (next - one).abs();
        let from_row_to_row = &mut read.heights.iter().zip(read.heights.iter().skip(columns)).map(rise);
        let along_each_row = &mut read
            .heights
            .chunks(columns.max(1))
            .flat_map(|row| row.iter().zip(row.iter().skip(1)).map(rise));
        let to_north = steepest(from_row_to_row, north / as_number(rows));
        let to_east = steepest(along_each_row, east / as_number(columns));
        to_north.hypot(to_east)
    }

    pub(super) fn check(&self) -> Result<(), &'static str> {
        let numbers = self
            .south_west_m
            .iter()
            .chain(&self.size_m)
            .chain([&self.height_step_m]);
        if !numbers.clone().all(|number| number.is_finite()) {
            return Err("its numbers have to be finite");
        }
        let has_size = self.size_m.iter().all(|size| *size > 0.0) && self.height_step_m > 0.0;
        has_size
            .then_some(())
            .ok_or("`size_m` and `height_step_m` have to be more than zero")
    }
}

fn open(path: &Path) -> Result<image::DynamicImage, WorldError> {
    let bytes = std::fs::read(path).map_err(|source| WorldError::Read {
        path: path.to_owned(),
        source,
    })?;
    image::load_from_memory(&bytes).map_err(|source| WorldError::Picture {
        path: path.to_owned(),
        source,
    })
}

fn broken(problem: &'static str) -> WorldError {
    WorldError::Surroundings(SurroundingsError {
        part: "[terrain]".into(),
        problem,
    })
}

fn mix(first: f64, second: f64, part: f64) -> f64 {
    (second - first).mul_add(part, first)
}

const fn as_number(count: usize) -> f64 {
    count as f64
}

#[cfg(test)]
mod tests {
    use std::path::Path;

    use image::{ImageBuffer, Luma};
    use num_traits::ToPrimitive as _;
    use strapdown::nalgebra::Vector2;

    use crate::world::{Surroundings, WorldError};

    /// Three rows and four columns of 10 m, from (-15, -20) on. The ground gets 1 m higher with each to the north, and 2 m with
    /// each to the east.
    fn slope(folder: &Path, more: &str) -> Result<Surroundings, WorldError> {
        let heights = ImageBuffer::from_fn(4, 3, |east, south| {
            let height = 200.0f64.mul_add(f64::from(east), -100.0 * f64::from(south)) + 5_200.0;
            Luma([height.to_u16().unwrap()])
        });
        heights.save(folder.join("heights.png")).unwrap();
        let text = format!(
            "[terrain]\nheights = \"heights.png\"\nsouth_west_m = [-15, -20]\nsize_m = [30, 40]\nheight_step_m = 0.01\n{more}"
        );
        let path = folder.join("place.toml");
        std::fs::write(&path, text).unwrap();
        Surroundings::load(path)
    }

    #[test]
    fn heights_are_even_between_the_pixels_and_count_from_the_origin() {
        let folder = tempfile::tempdir().unwrap();
        let place = slope(folder.path(), "").unwrap();
        let expected = [
            ([0.0, 0.0], 0.0),
            ([10.0, 0.0], 1.0),
            ([-10.0, 0.0], -1.0),
            ([0.0, 10.0], 2.0),
            ([5.0, -15.0], -2.5),
            // Outside, as at the edge.
            ([0.0, 900.0], 3.0),
            ([900.0, 0.0], 1.0),
        ];
        for (at, height) in expected {
            let found = place.ground_at(Vector2::from(at));
            assert!((found - height).abs() < 1e-9, "{at:?}: {found}");
        }
        let terrain = place.terrain.unwrap();
        assert_eq!(terrain.count(), [3, 4]);
        // Between the pixels, at the edge of the map, and outside.
        for (at, expected) in [
            ([1.0, 2.0], [0.1, 0.2]),
            ([10.0, 2.0], [0.05, 0.2]),
            ([90.0, 90.0], [0.0; 2]),
        ] {
            let incline = Vector2::from(terrain.incline_at(Vector2::from(at)));
            assert!((incline - Vector2::from(expected)).norm() < 1e-9, "{at:?}: {incline:?}");
        }
    }

    #[test]
    fn a_hill_is_on_top_of_it() {
        let folder = tempfile::tempdir().unwrap();
        let hill = "[[hill]]\nnorth_m = 0\neast_m = 10\nheight_m = 5\nwidth_m = 10\n";
        let place = slope(folder.path(), hill).unwrap();
        assert!((place.ground_at(Vector2::new(0.0, 10.0)) - 7.0).abs() < 1e-9);
    }

    #[test]
    fn what_cannot_be_ground_is_refused() {
        let folder = tempfile::tempdir().unwrap();
        let refused = |more: &str| slope(folder.path(), more).unwrap_err().to_string();
        assert!(refused("picture = \"none.jpg\"\n").contains("none.jpg"));
        assert!(refused("picture = \"place.toml\"\n").contains("can't read"));
        ImageBuffer::from_pixel(4, 3, Luma([7_u8]))
            .save(folder.path().join("eight.png"))
            .unwrap();
        let text = "[terrain]\nheights = \"eight.png\"\nsouth_west_m = [0, 0]\nsize_m = [30, 40]\nheight_step_m = 1\n";
        let path = folder.path().join("eight.toml");
        std::fs::write(&path, text).unwrap();
        assert!(Surroundings::load(&path).unwrap_err().to_string().contains("16 bits"));
        std::fs::write(&path, text.replace("[30, 40]", "[30, 0]")).unwrap();
        assert!(Surroundings::load(&path).unwrap_err().to_string().contains("size_m"));
    }
}
