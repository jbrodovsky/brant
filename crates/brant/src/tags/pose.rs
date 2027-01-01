//! Where a camera is, from points of known places in its picture.

use strapdown::nalgebra::{Matrix2, Matrix2x6, Matrix3, Matrix6, Rotation3, UnitQuaternion, Vector2, Vector3, Vector6};

use crate::tags::Camera;
use crate::tags::homography::Homography;

/// So many times a pose is made better at most.
const STEPS: u32 = 60;

/// A step that is shorter than this, in metres and radians, is the last.
const SMALLEST_STEP: f64 = 1e-9;

/// Two poses are the same if they are nearer to each other than this, in metres and radians.
const SAME: f64 = 1e-3;

/// Where a camera is on a map, and how it is turned.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct CameraPose {
    pub(crate) place: Vector3<f64>,
    /// From the axes of the camera to those of the map.
    pub(crate) turn: UnitQuaternion<f64>,
}

/// A point of the map, and the pixel where it is seen.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Sight {
    pub(crate) point: Vector3<f64>,
    pub(crate) pixel: Vector2<f64>,
}

/// A pose that fits the points as well as any one near it.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Solution {
    pub(crate) pose: CameraPose,
    /// The sum of the squares of how far each point is from its pixel, in pixels squared.
    pub(crate) misfit: f64,
    /// The inverse of the covariance if each pixel is off by one: first of the place, then of a turn about the axes of the camera.
    pub(crate) information: Matrix6<f64>,
}

/// A flat square on the map.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Square {
    pub(crate) middle: Vector3<f64>,
    /// From the axes of a camera that looks straight at it and sees it upright, to those of the map.
    pub(crate) turn: UnitQuaternion<f64>,
    pub(crate) size: f64,
}

impl Square {
    /// Its corners in its own plane: upper left, upper right, lower right and lower left.
    fn flat_corners(&self) -> [Vector2<f64>; 4] {
        let half = self.size / 2.0;
        [(-half, -half), (half, -half), (half, half), (-half, half)].map(|(x, y)| Vector2::new(x, y))
    }

    /// The same on the map.
    pub(crate) fn corners(&self) -> [Vector3<f64>; 4] {
        let corner = |flat: Vector2<f64>| self.middle + self.turn * Vector3::new(flat.x, flat.y, 0.0);
        self.flat_corners().map(corner)
    }

    /// Two poses from which the square looks about like this. If it is far away or seen from nearly straight ahead, both fit equally
    /// well: a square that is turned a little to the left looks like one that is turned to the right.
    pub(crate) fn guesses(&self, camera: &Camera, pixels: &[Vector2<f64>; 4]) -> Option<[CameraPose; 2]> {
        let mut pairs = [(Vector2::zeros(), Vector2::zeros()); 4];
        for ((pair, flat), pixel) in pairs.iter_mut().zip(self.flat_corners()).zip(pixels) {
            *pair = (flat, camera.straight(*pixel));
        }
        let homography = Homography::between(&pairs)?;
        let columns = homography.matrix();
        let (across, down, middle) = (columns.column(0), columns.column(1), columns.column(2));
        let scale = 2.0 / (across.norm() + down.norm());
        // In front of the camera.
        let scale = scale * middle.z.signum();
        let (across, down) = (across * scale, down * scale);
        let turn = nearest_rotation(&Matrix3::from_columns(&[across, down, across.cross(&down)]))?;
        let middle = middle * scale;
        // The other one leans to the other side of the line of sight.
        let sight = middle.try_normalize(1e-9)?;
        let normal = turn * Vector3::z();
        let mirrored = 2.0 * sight.dot(&normal) * sight - normal;
        let to_other = UnitQuaternion::rotation_between(&normal, &mirrored).unwrap_or_default();
        Some([turn, to_other * turn].map(|turn| {
            // `turn` and `middle` say where the square is for the camera. This is the other way round.
            let turn = self.turn * turn.inverse();
            CameraPose {
                place: self.middle - turn * middle,
                turn,
            }
        }))
    }
}

/// The rotation that is nearest to a matrix that is nearly one.
fn nearest_rotation(matrix: &Matrix3<f64>) -> Option<UnitQuaternion<f64>> {
    let parts = matrix.svd(true, true);
    let (left, right) = (parts.u?, parts.v_t?);
    let mut signs = Matrix3::identity();
    signs.m33 = (left * right).determinant().signum();
    let rotation = Rotation3::from_matrix_unchecked(left * signs * right);
    let turn = UnitQuaternion::from_rotation_matrix(&rotation);
    turn.coords.iter().all(|number| number.is_finite()).then_some(turn)
}

impl CameraPose {
    /// The place of a point along the axes of the camera.
    fn seen_from_here(&self, point: Vector3<f64>) -> Vector3<f64> {
        self.turn.inverse() * (point - self.place)
    }

    /// The square of how far off all points are, in pixels squared. `None` if one is behind the camera.
    fn misfit(&self, camera: &Camera, sights: &[Sight]) -> Option<f64> {
        let mut misfit = 0.0;
        for sight in sights {
            misfit += (camera.see(self.seen_from_here(sight.point))? - sight.pixel).norm_squared();
        }
        misfit.is_finite().then_some(misfit)
    }

    /// The equations for a better pose, as if everything were straight.
    fn equations(&self, camera: &Camera, sights: &[Sight]) -> Option<(Matrix6<f64>, Vector6<f64>)> {
        let to_camera = self.turn.inverse().to_rotation_matrix();
        let (mut information, mut sides) = (Matrix6::zeros(), Vector6::zeros());
        for sight in sights {
            let point = self.seen_from_here(sight.point);
            let slope = camera.slope(point)?;
            let mut rows = Matrix2x6::zeros();
            rows.fixed_columns_mut::<3>(0).copy_from(&(-slope * to_camera.matrix()));
            rows.fixed_columns_mut::<3>(3)
                .copy_from(&(slope * point.cross_matrix()));
            information += rows.transpose() * Matrix2::identity() * rows;
            sides += rows.transpose() * (sight.pixel - camera.see(point)?);
        }
        Some((information, sides))
    }

    fn moved(&self, step: &Vector6<f64>) -> Self {
        Self {
            place: self.place + step.fixed_rows::<3>(0),
            turn: self.turn * UnitQuaternion::from_scaled_axis(step.fixed_rows::<3>(3)),
        }
    }

    /// The way from this pose to another one, as [`moved`](Self::moved) takes it.
    pub(crate) fn way_to(&self, other: &Self) -> Vector6<f64> {
        let turn = (self.turn.inverse() * other.turn).scaled_axis();
        let place = other.place - self.place;
        Vector6::new(place.x, place.y, place.z, turn.x, turn.y, turn.z)
    }

    /// From where a square looks nearly the same, with its other side nearer to the camera.
    fn mirrored(&self, square: &Square) -> Option<Self> {
        let sight = (square.middle - self.place).try_normalize(1e-9)?;
        let normal = square.turn * Vector3::z();
        let mirrored = 2.0 * sight.dot(&normal) * sight - normal;
        // Turning the square one way is the same as going round it the other way.
        let round = UnitQuaternion::rotation_between(&mirrored, &normal)?;
        Some(Self {
            place: square.middle + round * (self.place - square.middle),
            turn: round * self.turn,
        })
    }

    /// The best pose near this one: least squares after Levenberg and Marquardt. It doesn't move along `held`.
    fn improve(self, camera: &Camera, sights: &[Sight], held: Option<Vector6<f64>>) -> Option<Solution> {
        let hold = held.and_then(|held| held.try_normalize(1e-9));
        let hold = hold.map_or_else(Matrix6::zeros, |held| held * held.transpose());
        let mut pose = self;
        let mut misfit = pose.misfit(camera, sights)?;
        let mut caution = 1e-3;
        for _ in 0..STEPS {
            let (information, sides) = pose.equations(camera, sights)?;
            let stiff = information.diagonal().max() * 1e6;
            let careful = information + Matrix6::from_diagonal(&(information.diagonal() * caution)) + hold * stiff;
            let step = careful.cholesky()?.solve(&sides);
            let moved = pose.moved(&step);
            match moved.misfit(camera, sights).filter(|new| *new <= misfit) {
                Some(new) => {
                    (pose, misfit) = (moved, new);
                    caution = (caution * 0.1).max(1e-12);
                    if step.norm() < SMALLEST_STEP {
                        break;
                    }
                }
                None if caution > 1e9 => break,
                None => caution *= 10.0,
            }
        }
        let (information, _) = pose.equations(camera, sights)?;
        Some(Solution {
            pose,
            misfit,
            information,
        })
    }
}

/// The poses that fit best, the best one first. Each fits better than any other one near it.
pub(crate) fn solve(camera: &Camera, guesses: &[CameraPose], sights: &[Sight]) -> Vec<Solution> {
    let mut found: Vec<Solution> = guesses
        .iter()
        .filter_map(|guess| guess.improve(camera, sights, None))
        .collect();
    found.sort_by(|one, other| one.misfit.total_cmp(&other.misfit));
    let mut solutions: Vec<Solution> = Vec::new();
    for solution in found {
        if !solutions
            .iter()
            .any(|better| better.pose.way_to(&solution.pose).norm() < SAME)
        {
            solutions.push(solution);
        }
    }
    solutions
}

/// The best poses on the other side of each square, whether or not they are better than those next to them.
///
/// From straight ahead, the two poses from which a square looks the same are the two ends of one flat valley. The best pose may then be at the
/// wrong end, with no other one to warn of it.
pub(crate) fn rivals(camera: &Camera, best: &Solution, squares: &[Square], sights: &[Sight]) -> Vec<Solution> {
    let mirrored = squares.iter().filter_map(|square| best.pose.mirrored(square));
    let rivals = mirrored.filter_map(|pose| pose.improve(camera, sights, Some(best.pose.way_to(&pose))));
    rivals.collect()
}
