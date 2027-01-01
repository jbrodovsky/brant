//! How a camera sees.

use strapdown::nalgebra::{Matrix2, Matrix2x3, Vector2, Vector3};

use crate::tags::TagError;

/// A camera with an ordinary lens, as `OpenCV` and ROS describe it.
///
/// Its axes are those of `OpenCV`: x to the right in the picture, y down, and z ahead.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Camera {
    /// How many pixels a picture has in a row, and how many rows.
    pub size: [u32; 2],
    /// How many pixels a thing takes that is as wide as it is far away, and the same for its height.
    pub focal_length: [f64; 2],
    /// Where the camera looks exactly ahead, in pixels to the right and down from the middle of the first one.
    pub middle: [f64; 2],
    /// How the lens bends straight lines: `k1`, `k2`, `p1`, `p2` and `k3` of `OpenCV`. All zero for a lens that doesn't.
    pub distortion: [f64; 5],
}

impl Camera {
    /// Reads the file that a calibration made: the YAML of ROS's `camera_calibration`, or of `OpenCV`'s `FileStorage` as its
    /// calibration sample writes it.
    ///
    /// Only the five usual numbers of a lens are known, the model that ROS calls `plumb_bob`. Not that of a fisheye.
    ///
    /// # Errors
    ///
    /// - [`TagError::Calibration`] if something is missing, or isn't a number.
    /// - [`TagError::LensModel`] if the lens is of another model.
    ///
    /// # Examples
    ///
    /// ```
    /// let camera = brant::tags::Camera::from_calibration(
    ///     "image_width: 640
    /// image_height: 480
    /// camera_name: front
    /// camera_matrix:
    ///   rows: 3
    ///   cols: 3
    ///   data: [600.0, 0.0, 319.5, 0.0, 601.0, 239.5, 0.0, 0.0, 1.0]
    /// distortion_model: plumb_bob
    /// distortion_coefficients:
    ///   rows: 1
    ///   cols: 5
    ///   data: [-0.2, 0.05, 0.001, 0.0, 0.0]
    /// ",
    /// )?;
    /// assert_eq!(camera.focal_length, [600.0, 601.0]);
    /// # Ok::<(), brant::tags::TagError>(())
    /// ```
    pub fn from_calibration(text: &str) -> Result<Self, TagError> {
        if let Some(model) = value(text, "distortion_model")
            && !["plumb_bob", "radtan"].contains(&model)
        {
            return Err(TagError::LensModel(model.to_owned()));
        }
        let whole = |name| {
            let number = value(text, name).and_then(|value| value.parse().ok());
            number.ok_or(TagError::Calibration(name))
        };
        let matrix = numbers(text, "camera_matrix").ok_or(TagError::Calibration("camera_matrix"))?;
        let [across, _, middle, _, down, center, ..] = matrix[..] else {
            return Err(TagError::Calibration("camera_matrix"));
        };
        let lens = numbers(text, "distortion_coefficients").ok_or(TagError::Calibration("distortion_coefficients"))?;
        let mut distortion = [0.0; 5];
        let (known, more) = lens.split_at(lens.len().min(5));
        for (to, from) in distortion.iter_mut().zip(known) {
            *to = *from;
        }
        // OpenCV writes further ones for other lenses.
        if more.iter().any(|number| number.abs() > 0.0) {
            return Err(TagError::LensModel("more than five numbers".to_owned()));
        }
        let camera = Self {
            size: [whole("image_width")?, whole("image_height")?],
            focal_length: [across, down],
            middle: [middle, center],
            distortion,
        };
        camera.check()?;
        Ok(camera)
    }

    /// Checks that the numbers can be those of a camera.
    pub(crate) fn check(&self) -> Result<(), TagError> {
        let is_long = self
            .focal_length
            .iter()
            .all(|length| length.is_finite() && *length > 0.0);
        let is_finite = self
            .middle
            .iter()
            .chain(&self.distortion)
            .all(|number| number.is_finite());
        if self.size.contains(&0) || !is_long || !is_finite {
            return Err(TagError::Setting("the numbers of the camera can't be right"));
        }
        Ok(())
    }

    /// Where in the picture a point is seen, in pixels. Its place is along the axes of the camera. `None` if it isn't in front.
    pub fn see(&self, point: Vector3<f64>) -> Option<Vector2<f64>> {
        (point.z > 1e-6).then(|| self.in_pixels(self.bend(point.xy() / point.z)))
    }

    /// Where a point would be seen by a camera without a lens and with a focal length of one: the way back from pixels.
    pub fn straight(&self, pixel: Vector2<f64>) -> Vector2<f64> {
        let [across, down] = self.focal_length;
        let middle = Vector2::from(self.middle);
        let bent = (pixel - middle).component_div(&Vector2::new(across, down));
        let mut straight = bent;
        for _ in 0..20 {
            straight += bent - self.bend(straight);
        }
        straight
    }

    /// How the place in the picture changes with the place of the point.
    pub(crate) fn slope(&self, point: Vector3<f64>) -> Option<Matrix2x3<f64>> {
        const STEP: f64 = 1e-6;
        let step = STEP * point.z;
        let mut slope = Matrix2x3::zeros();
        for (mut column, axis) in slope.column_iter_mut().zip([Vector3::x(), Vector3::y(), Vector3::z()]) {
            let (after, before) = (self.see(point + axis * step)?, self.see(point - axis * step)?);
            column.copy_from(&((after - before) / (2.0 * step)));
        }
        Some(slope)
    }

    /// What the lens does.
    fn bend(&self, straight: Vector2<f64>) -> Vector2<f64> {
        let [k1, k2, p1, p2, k3] = self.distortion;
        let (x, y) = (straight.x, straight.y);
        let squared = straight.norm_squared();
        let radial = 1.0 + squared * (k1 + squared * (k2 + squared * k3));
        let sideways = Vector2::new(
            2.0 * p1 * x * y + p2 * (squared + 2.0 * x * x),
            p1 * (squared + 2.0 * y * y) + 2.0 * p2 * x * y,
        );
        straight * radial + sideways
    }

    fn in_pixels(&self, bent: Vector2<f64>) -> Vector2<f64> {
        Matrix2::from_diagonal(&Vector2::from(self.focal_length)) * bent + Vector2::from(self.middle)
    }
}

/// What comes after `name:` in its line.
fn value<'a>(text: &'a str, name: &str) -> Option<&'a str> {
    let mut lines = text.lines().map(str::trim);
    let value = lines.find_map(|line| line.strip_prefix(name)?.trim_start().strip_prefix(':'))?;
    Some(value.trim().trim_matches(['"', '\'']))
}

/// The numbers in the first brackets after `name:`.
fn numbers(text: &str, name: &str) -> Option<Vec<f64>> {
    let (_, after) = text.split_once(&format!("{name}:"))?;
    let (_, after) = after.split_once("data:")?;
    let (inside, _) = after.trim_start().strip_prefix('[')?.split_once(']')?;
    let numbers = inside.split(',').map(str::trim).filter(|number| !number.is_empty());
    numbers.map(|number| number.parse().ok()).collect()
}

#[cfg(test)]
mod tests {
    use super::Camera;
    use crate::tags::TagError;
    use strapdown::nalgebra::{Vector2, Vector3};

    /// As the calibration sample of `OpenCV` writes it.
    const OPENCV: &str = r#"%YAML:1.0
---
calibration_time: "Sat 26 Dec 2026 09:00:00"
image_width: 1280
image_height: 720
flags: 0
camera_matrix: !!opencv-matrix
   rows: 3
   cols: 3
   dt: d
   data: [ 9.1e+02, 0., 6.4e+02, 0., 9.2e+02,
       3.6e+02, 0., 0., 1. ]
distortion_coefficients: !!opencv-matrix
   rows: 5
   cols: 1
   dt: d
   data: [ -2.0e-01, 5.0e-02, 1.0e-03,
       -2.0e-03, 1.0e-02 ]
avg_reprojection_error: 2.1e-01
"#;

    #[test]
    fn it_reads_what_opencv_writes() {
        let camera = Camera::from_calibration(OPENCV).unwrap();
        let expected = Camera {
            size: [1280, 720],
            focal_length: [910.0, 920.0],
            middle: [640.0, 360.0],
            distortion: [-0.2, 0.05, 0.001, -0.002, 0.01],
        };
        assert_eq!(camera, expected);
    }

    #[test]
    fn it_says_what_is_missing() {
        let without = |name: &str| Camera::from_calibration(&OPENCV.replace(name, "other"));
        for name in [
            "image_width",
            "image_height",
            "camera_matrix",
            "distortion_coefficients",
        ] {
            assert_eq!(without(name), Err(TagError::Calibration(name)));
        }
        let fisheye = format!("{OPENCV}distortion_model: equidistant\n");
        assert_eq!(
            Camera::from_calibration(&fisheye),
            Err(TagError::LensModel("equidistant".to_owned()))
        );
        assert!(Camera::from_calibration(&OPENCV.replace("9.1e+02", "0.")).is_err());
    }

    #[test]
    fn the_way_back_from_pixels_is_right() {
        let camera = Camera::from_calibration(OPENCV).unwrap();
        for (x, y) in [(0.0, 0.0), (0.4, -0.3), (-0.6, 0.35)] {
            let pixel = camera.see(Vector3::new(2.0 * x, 2.0 * y, 2.0)).unwrap();
            assert!((camera.straight(pixel) - Vector2::new(x, y)).norm() < 1e-9);
        }
        assert_eq!(camera.see(Vector3::new(0.0, 0.0, -1.0)), None);
    }
}
