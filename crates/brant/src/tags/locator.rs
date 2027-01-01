//! Where a vehicle is, from the tags that its camera sees.

use strapdown::nalgebra::{Matrix3, Matrix6, UnitQuaternion, Vector3};
use strapdown::uom::si::angle::radian;
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length::meter;
use strapdown::{
    Body, Covariance, Geodetic, HeadingFix, Ltp, Micros, Position, PositionFix, RollPitchHeading, Rot, SensorEvent,
    SensorSample, SourceId, TangentPlane, Vec3,
};
use thiserror::Error;

use crate::tags::pose::{Sight, Solution, rivals, solve};
use crate::tags::{Camera, SeenTag, Tag, TagError};

/// The second pose has to fit this much worse before the first is believed: a thousand times less likely, if the errors in the
/// picture are as large as the settings say.
const CLEARLY_WORSE: f64 = 13.8;

/// Two poses that fit equally well are taken for one, with an uncertainty that has room for both, if they are nearer to each other than this.
/// It is the square of their distance in units of the uncertainty.
const NEARLY_ONE: f64 = 9.0;

/// So many times larger than expected the squares of the errors may be, on average. A wrong map or calibration makes them larger.
const LARGEST_MISFIT: f64 = 6.0;

/// Where a camera is on a vehicle.
#[derive(Clone, Copy, Debug)]
pub struct Mounting {
    /// From the point that the estimator describes, usually the IMU, to the lens.
    pub place: Vec3<Body, Position>,
    /// How the camera is turned. With all angles at zero, it looks ahead. A pitch of -90 degrees lets it look down.
    pub turn: RollPitchHeading,
}

/// How exact everything is.
#[derive(Clone, Copy, Debug)]
pub struct LocatorConfig {
    /// The name of this source for the estimator.
    pub source: SourceId,
    /// How far off a corner is in the picture, in pixels: the standard deviation along each axis. In sharp simulated pictures it is 0.05
    /// to 0.1. If the vehicle moves fast while the shutter is open, or if the lens isn't calibrated well, it is more.
    pub corner_sigma: f64,
    /// How exactly the places of the tags are known, along each axis.
    pub tag_sigma: Length,
    /// How exactly it is known which way the camera and the tags are turned.
    pub turn_sigma: Angle,
}

impl LocatorConfig {
    /// Tags that were put up with a tape measure, to 1 cm and 0.5 degrees, and corners that are good to 0.3 pixels.
    pub fn new(source: SourceId) -> Self {
        Self {
            source,
            corner_sigma: 0.3,
            tag_sigma: Length::new::<meter>(0.01),
            turn_sigma: Angle::new::<radian>(0.5_f64.to_radians()),
        }
    }

    fn check(&self) -> Result<(), TagError> {
        let sigmas = [
            self.corner_sigma,
            self.tag_sigma.get::<meter>(),
            self.turn_sigma.get::<radian>(),
        ];
        if sigmas.iter().all(|sigma| sigma.is_finite() && *sigma > 0.0) {
            return Ok(());
        }
        Err(TagError::Setting(
            "the deviations of a locator have to be more than zero",
        ))
    }
}

/// Where the vehicle is and how it is turned.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose {
    /// From the origin of the map to the point that the estimator describes: north, east and down.
    pub place: Vec3<Ltp, Position>,
    /// From the axes of the vehicle to north, east and down.
    pub attitude: Rot<Body, Ltp>,
}

/// What a picture says about the vehicle.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Location {
    /// Where the vehicle is and how it is turned.
    pub pose: Pose,
    /// The place of the camera, as an estimator takes it: on the Earth, or [north, east and down](Locator::local) of the origin of
    /// the map.
    pub position: PositionFix,
    /// Where the vehicle points, as an estimator takes it. `None` while it points nearly straight up or down.
    pub heading: Option<HeadingFix>,
    /// How many tags it is from.
    pub tags: usize,
    /// How far the corners are from where they should be in the picture, in pixels: the root of the mean of the squares.
    pub misfit: f64,
}

impl Location {
    /// The position and the heading as an estimator takes them, from a picture that was taken at `measured_at`.
    ///
    /// The estimator takes them for independent of the last ones. Their errors aren't, as a wrong place of a tag stays wrong. So don't
    /// send it more than a few pictures a second.
    pub fn events(&self, measured_at: Micros, available_at: Micros) -> impl Iterator<Item = SensorEvent> + use<> {
        let position = Some(SensorSample::Position(self.position));
        let heading = self.heading.map(SensorSample::Heading);
        [position, heading]
            .into_iter()
            .flatten()
            .map(move |sample| SensorEvent {
                measured_at,
                available_at,
                sample,
            })
    }
}

/// Why a picture doesn't say where the vehicle is.
#[derive(Clone, Copy, Debug, PartialEq, Error)]
pub enum NoLocation {
    /// None of the tags is on the map, or their places in the picture make no sense.
    #[error("no tag of the map is seen")]
    NoTag,
    /// Two poses fit about equally well, and nobody can tell which is right. It takes a picture from closer by, more from the
    /// side, or with a second tag.
    #[error("two poses fit equally well")]
    TwoPoses([Pose; 2]),
    /// No pose fits. A tag may hang somewhere else than the map says, or the camera has another calibration.
    #[error("the corners are {pixels:.1} pixels off on average, so the map or the calibration is wrong")]
    DoesNotFit {
        /// How far the corners are from where they should be: the root of the mean of the squares.
        pixels: f64,
    },
}

/// A map of tags, and a camera that sees them.
#[derive(Clone, Debug)]
pub struct Locator {
    camera: Camera,
    lever_arm: Vec3<Body, Position>,
    /// From the axes of the camera to those of the vehicle.
    camera_to_body: UnitQuaternion<f64>,
    plane: TangentPlane,
    tags: Vec<Tag>,
    config: LocatorConfig,
}

impl Locator {
    /// For a vehicle that navigates on the Earth. The places of the tags count from `origin`.
    ///
    /// # Errors
    ///
    /// Returns a [`TagError`] if the numbers of the camera or the deviations can't be, or if two tags have the same number.
    pub fn new(
        camera: Camera,
        mounting: Mounting,
        origin: Geodetic,
        tags: impl IntoIterator<Item = Tag>,
        config: LocatorConfig,
    ) -> Result<Self, TagError> {
        Self::on_plane(camera, mounting, TangentPlane::new(origin), tags, config)
    }

    /// For a vehicle that navigates in a frame that is nowhere on the Earth, such as that of a room. The places of the tags count
    /// from its origin, and so do those that come out.
    ///
    /// # Errors
    ///
    /// Those of [`new`](Self::new).
    pub fn local(
        camera: Camera,
        mounting: Mounting,
        tags: impl IntoIterator<Item = Tag>,
        config: LocatorConfig,
    ) -> Result<Self, TagError> {
        Self::on_plane(camera, mounting, TangentPlane::local(), tags, config)
    }

    fn on_plane(
        camera: Camera,
        mounting: Mounting,
        plane: TangentPlane,
        tags: impl IntoIterator<Item = Tag>,
        config: LocatorConfig,
    ) -> Result<Self, TagError> {
        camera.check()?;
        config.check()?;
        let mut tags: Vec<_> = tags.into_iter().collect();
        tags.sort_by_key(Tag::number);
        let is_same = |pair: &&[Tag]| matches!(pair, [one, other] if one.number() == other.number());
        if let Some([tag, _]) = tags.windows(2).find(is_same) {
            return Err(TagError::SameNumber(tag.number()));
        }
        // What is right, down and ahead for the camera, along the axes of a vehicle in which it looks ahead.
        let ahead = Matrix3::from_columns(&[Vector3::y(), Vector3::z(), Vector3::x()]);
        let ahead = UnitQuaternion::from_matrix(&ahead);
        let turn: Rot<Body, Ltp> = Rot::from_roll_pitch_heading(mounting.turn);
        Ok(Self {
            camera,
            lever_arm: mounting.place,
            camera_to_body: *turn.raw() * ahead,
            plane,
            tags,
            config,
        })
    }

    /// Where the vehicle is, by the tags of one picture. Tags that aren't on the map are left out.
    ///
    /// # Errors
    ///
    /// Returns [`NoLocation`] if the picture doesn't say it. It never guesses between two poses.
    pub fn locate(&self, seen: &[SeenTag]) -> Result<Location, NoLocation> {
        let known: Vec<_> = seen
            .iter()
            .filter_map(|tag| Some((tag, self.known(tag, seen)?)))
            .collect();
        let guesses: Vec<_> = known
            .iter()
            .filter_map(|(tag, known)| known.square.guesses(&self.camera, &tag.corners))
            .flatten()
            .collect();
        let corners = known
            .iter()
            .flat_map(|(tag, known)| known.square.corners().into_iter().zip(tag.corners));
        let sights: Vec<_> = corners.map(|(point, pixel)| Sight { point, pixel }).collect();
        let solutions = solve(&self.camera, &guesses, &sights);
        let best = solutions.first().ok_or(NoLocation::NoTag)?;
        // Two numbers for each corner, and six of them go into the pose.
        let spare = (2.0 * sights.len() as f64 - 6.0).max(1.0);
        let variance = self.config.corner_sigma.powi(2);
        let misfit = (best.misfit / (2.0 * sights.len() as f64)).sqrt();
        if best.misfit / variance / spare > LARGEST_MISFIT {
            return Err(NoLocation::DoesNotFit { pixels: misfit });
        }
        let information = best.information / variance;
        let mut covariance = information.try_inverse().ok_or(NoLocation::NoTag)?;
        let squares: Vec<_> = known.iter().map(|(_, known)| known.square).collect();
        let others = solutions
            .iter()
            .skip(1)
            .copied()
            .chain(rivals(&self.camera, best, &squares, &sights));
        let others = others.filter(|other| (other.misfit - best.misfit) / variance < CLEARLY_WORSE);
        let far = others.map(|other| (other, best.pose.way_to(&other.pose)));
        let far = far.map(|(other, way)| (way.dot(&(information * way)), other, way));
        if let Some((distance, other, way)) = far.max_by(|(one, ..), (other, ..)| one.total_cmp(other)) {
            if distance > NEARLY_ONE {
                return Err(NoLocation::TwoPoses([self.vehicle(best), self.vehicle(&other)]));
            }
            covariance += way * way.transpose();
        }
        self.location(best, &covariance, known.len(), misfit)
            .ok_or(NoLocation::NoTag)
    }

    /// The tag of the map that this is. One that is seen twice is none, as only one of the two can be right.
    fn known(&self, tag: &SeenTag, seen: &[SeenTag]) -> Option<&Tag> {
        let is_single = seen.iter().filter(|other| other.number == tag.number).count() == 1;
        let found = self.tags.binary_search_by_key(&tag.number, Tag::number).ok()?;
        self.tags.get(found).filter(|_| is_single)
    }

    /// The pose of the vehicle that carries the camera.
    fn vehicle(&self, solution: &Solution) -> Pose {
        let attitude = Rot::from_raw(solution.pose.turn * self.camera_to_body.inverse());
        Pose {
            place: Vec3::from_si(solution.pose.place) - attitude * self.lever_arm,
            attitude,
        }
    }

    /// `covariance` is that of the place of the camera and of its turn about its own axes.
    fn location(&self, solution: &Solution, covariance: &Matrix6<f64>, tags: usize, misfit: f64) -> Option<Location> {
        let pose = self.vehicle(solution);
        let place = covariance.fixed_view::<3, 3>(0, 0);
        let tag_variance = self.config.tag_sigma.get::<meter>().powi(2);
        let place = place + Matrix3::identity() * tag_variance;
        // Along the axes of the camera, as the covariance is.
        let forward = self.camera_to_body.inverse() * Vector3::x();
        let per_turn = heading_per_turn(&solution.pose.turn, &forward);
        let of_turn = per_turn.dot(&(covariance.fixed_view::<3, 3>(3, 3) * per_turn));
        // The camera and the tags can be turned a little about any axis.
        let of_mounting = per_turn.norm_squared() * self.config.turn_sigma.get::<radian>().powi(2);
        let heading_variance = of_turn + of_mounting;
        let is_usable = covariance.iter().all(|number| number.is_finite()) && place.cholesky().is_some();
        is_usable.then(|| Location {
            pose,
            position: PositionFix {
                source: self.config.source,
                position: self.plane.to_ecef(&Vec3::from_si(solution.pose.place)),
                // The matrix is symmetric up to rounding.
                covariance: Covariance::from_si((place + place.transpose()) / 2.0),
                lever_arm: self.lever_arm,
                is_reference: false,
            },
            heading: heading(pose.attitude).map(|heading| HeadingFix {
                source: self.config.source,
                heading,
                sigma: Angle::new::<radian>(heading_variance.sqrt()),
            }),
            tags,
            misfit,
        })
    }
}

/// By how much the heading grows with a small turn about each axis of the camera. `turn` is that of the camera, and `forward` the
/// forward axis of the vehicle along those of the camera. The steeper that is, the more the heading changes.
fn heading_per_turn(turn: &UnitQuaternion<f64>, forward: &Vector3<f64>) -> Vector3<f64> {
    let there = turn * forward;
    let level = there.x.mul_add(there.x, there.y * there.y);
    // By how much it grows as the tip of the axis moves north and east.
    let per_move = Vector3::new(-there.y, there.x, 0.0) / level;
    forward.cross(&(turn.inverse() * per_move))
}

/// Where the forward axis points, unless it is within ten degrees of the vertical.
fn heading(attitude: Rot<Body, Ltp>) -> Option<Angle> {
    let forward = attitude.raw() * Vector3::x();
    (forward.z.abs() < 0.985).then(|| Angle::new::<radian>(forward.y.atan2(forward.x)))
}

#[cfg(test)]
mod tests {
    use super::heading_per_turn;
    use strapdown::nalgebra::{UnitQuaternion, Vector3};

    #[test]
    fn the_heading_changes_as_a_small_turn_of_the_camera_shows() {
        let camera_to_body = UnitQuaternion::from_euler_angles(0.4, -0.7, 1.9);
        let forward = camera_to_body.inverse() * Vector3::x();
        for (roll, pitch, heading) in [(0.0, 0.0, 0.0), (0.3, 0.5, 2.0), (-0.2, 60_f64.to_radians(), -1.0)] {
            let turn = UnitQuaternion::from_euler_angles(roll, pitch, heading) * camera_to_body;
            let per_turn = heading_per_turn(&turn, &forward);
            let heading_after = |by: Vector3<f64>| {
                let there = turn * UnitQuaternion::from_scaled_axis(by) * forward;
                there.y.atan2(there.x)
            };
            for axis in 0..3 {
                let mut by = Vector3::zeros();
                by[axis] = 1e-6;
                let expected = (heading_after(by) - heading_after(-by)) / 2e-6;
                assert!(
                    (per_turn[axis] - expected).abs() < 1e-6,
                    "{pitch}: {per_turn} {expected}"
                );
            }
            // A turn about the vertical turns the heading by as much, and one about the horizontal by more as it gets steeper.
            let steep = 1.0 / f64::cos(pitch);
            assert!((per_turn.norm() - steep).abs() < 1e-9, "{pitch}: {}", per_turn.norm());
        }
    }
}
