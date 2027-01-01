//! The pictures of a camera.

use brant::world::CameraConfig;
use serde::{Deserialize, Serialize};
use strapdown::nalgebra::{UnitQuaternion, Vector3};

use super::{are_finite, to_the_millimetre};

/// A picture, and from where it was taken.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TakenPicture {
    /// The JPEG. It is in the folder `camera` beside the log, or for a log whose name begins with `failed-`, in `failed-camera`.
    pub file: String,
    /// Where the camera truly was: north, east and up.
    pub place_m: [f64; 3],
    /// How it was truly turned: from its axes, right and down in the picture and ahead, to north, east and down. The real part is
    /// the first.
    pub camera_to_ned_wxyz: [f64; 4],
    /// How many pixels the picture is wide and high.
    pub size_px: [u32; 2],
    /// Its focal length. The middle of the picture is straight ahead.
    pub focal_px: f64,
}

impl TakenPicture {
    /// The picture in `file`, taken by a camera at this `place`.
    pub(crate) fn new(
        file: String,
        place: Vector3<f64>,
        camera_to_ned: &UnitQuaternion<f64>,
        camera: &CameraConfig,
    ) -> Self {
        Self {
            file,
            place_m: <[f64; 3]>::from(place).map(to_the_millimetre),
            camera_to_ned_wxyz: [camera_to_ned.w, camera_to_ned.i, camera_to_ned.j, camera_to_ned.k],
            size_px: [camera.width, camera.height],
            focal_px: camera.intrinsics().focal_px,
        }
    }

    pub(super) fn is_finite(&self) -> bool {
        are_finite(
            self.place_m
                .iter()
                .chain(&self.camera_to_ned_wxyz)
                .chain([&self.focal_px]),
        )
    }
}
