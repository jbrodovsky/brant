//! Pictures.

use num_traits::ToPrimitive;
use strapdown::nalgebra::Vector2;

use crate::tags::TagError;

/// A picture in shades of grey, from black, 0, to white, 255.
#[derive(Clone, Copy, Debug)]
pub struct Picture<'a> {
    pixels: &'a [u8],
    width: usize,
    height: usize,
}

impl<'a> Picture<'a> {
    /// A picture whose pixels go row by row, from the upper left.
    ///
    /// # Errors
    ///
    /// Returns [`TagError::PictureSize`] if that isn't `width` times `height` pixels, or none.
    pub fn new(pixels: &'a [u8], width: usize, height: usize) -> Result<Self, TagError> {
        let is_whole = width.checked_mul(height) == Some(pixels.len());
        if !is_whole || pixels.is_empty() {
            return Err(TagError::PictureSize {
                width,
                height,
                pixels: pixels.len(),
            });
        }
        Ok(Self { pixels, width, height })
    }

    /// Its pixels, row by row.
    pub const fn pixels(&self) -> &'a [u8] {
        self.pixels
    }

    /// How many pixels are in a row.
    pub const fn width(&self) -> usize {
        self.width
    }

    /// How many rows it has.
    pub const fn height(&self) -> usize {
        self.height
    }

    /// Its rows, from above.
    pub(crate) fn rows(&self) -> impl Iterator<Item = &'a [u8]> + use<'a> {
        self.pixels.chunks_exact(self.width)
    }

    /// How bright it is at a place that may be between pixels. The middle of the first pixel is at zero.
    pub(crate) fn sample(&self, place: Vector2<f64>) -> Option<f64> {
        let (column, row) = (place.x.floor().to_usize()?, place.y.floor().to_usize()?);
        let first = row.checked_mul(self.width)?.checked_add(column)?;
        if column.checked_add(1)? >= self.width {
            return None;
        }
        let pair = |first: usize| match self.pixels.get(first..first.checked_add(2)?)? {
            [left, right] => Some((f64::from(*left), f64::from(*right))),
            _ => None,
        };
        let (upper, lower) = (pair(first)?, pair(first.checked_add(self.width)?)?);
        let (across, down) = (place.x.fract(), place.y.fract());
        let mix = |(left, right): (f64, f64)| left + (right - left) * across;
        Some(mix(upper) + (mix(lower) - mix(upper)) * down)
    }
}

#[cfg(test)]
mod tests {
    use super::Picture;
    use strapdown::nalgebra::Vector2;

    #[test]
    fn it_is_smooth_between_the_pixels() {
        let picture = Picture::new(&[0, 100, 50, 200], 2, 2).unwrap();
        let at = |x, y| picture.sample(Vector2::new(x, y));
        assert_eq!(at(0.0, 0.0), Some(0.0));
        assert_eq!(at(0.5, 0.0), Some(50.0));
        assert_eq!(at(0.0, 0.5), Some(25.0));
        assert_eq!(at(0.5, 0.5), Some(87.5));
        assert_eq!((at(-0.1, 0.0), at(1.0, 0.0), at(0.0, 1.0)), (None, None, None));
    }

    #[test]
    fn a_picture_has_as_many_pixels_as_it_says() {
        assert!(Picture::new(&[0; 6], 3, 2).is_ok());
        assert!(Picture::new(&[0; 6], 2, 2).is_err());
        assert!(Picture::new(&[], 0, 0).is_err());
    }
}
