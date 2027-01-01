//! Scans as points around the robot.

use strapdown::nalgebra::Vector2;
use strapdown::{Micros, NavError, PlanarPose};

use crate::map::LaserScan;
use crate::map::place::Place;

/// The points that one scan saw, forward and to the right of the robot in metres, as if all had been measured at once.
///
/// A lidar needs a tenth of a second for a turn, and the robot moves meanwhile. A robot that turns with 1 rad/s has turned by
/// 6 degrees, which bends every wall. [`straighten`](Self::straighten) takes that out.
///
/// # Examples
///
/// ```
/// use brant::map::{LaserScan, ScanPoints};
/// use strapdown::uom::si::f64::{Angle, Length};
/// use strapdown::uom::si::{angle, length};
/// use strapdown::{Micros, PlanarPose};
///
/// let metres = Length::new::<length::meter>;
/// let ranges = [Some(metres(2.0)), Some(metres(1.9))];
/// let scan = LaserScan {
///     started_at: Micros(0),
///     duration: Micros(200_000),
///     first_angle: Angle::default(),
///     angle_step: Angle::default(),
///     smallest_range: metres(0.1),
///     largest_range: metres(12.0),
///     ranges: &ranges,
/// };
/// // The robot drives at 1 m/s towards a wall, so the second beam is 10 cm shorter.
/// let pose = |time: Micros| PlanarPose { north: metres(time.as_seconds()), ..PlanarPose::default() };
/// let points = ScanPoints::straighten(&scan, &PlanarPose::default(), pose)?;
/// assert_eq!(points.taken_at(), Micros(100_000));
/// // Both beams saw the same wall, 1.9 m ahead of where the robot was in the end.
/// for point in points.points() {
///     assert!((point.x - 1.9).abs() < 1e-12);
/// }
/// # Ok::<(), strapdown::NavError>(())
/// ```
#[derive(Clone, Debug, PartialEq)]
pub struct ScanPoints {
    taken_at: Micros,
    /// Where the sensor was halfway through the scan.
    sensor: Vector2<f64>,
    points: Vec<Vector2<f64>>,
}

impl ScanPoints {
    /// The points of a scan as seen from where the robot was at its last beam.
    ///
    /// `mounting` is where the sensor is on the robot. `pose_at` says where the robot was at a time. Only how it moved during
    /// the scan matters here, so the pose of an estimator will do, however far it has drifted.
    ///
    /// # Errors
    ///
    /// Returns [`NavError::NonFinite`] if a pose or a range isn't finite.
    pub fn straighten(
        scan: &LaserScan<'_>,
        mounting: &PlanarPose,
        pose_at: impl Fn(Micros) -> PlanarPose,
    ) -> Result<Self, NavError> {
        let mounting = Place::new(mounting);
        let sensor_at = |time| Place::new(&pose_at(time)).then(&mounting);
        let taken_at = scan.beams().last().map_or(scan.started_at, |beam| beam.time);
        let robot = Place::new(&pose_at(taken_at));
        let halfway = scan.started_at.0.midpoint(taken_at.0);
        let sensor = robot.seen(sensor_at(Micros(halfway)).position);
        let points: Vec<_> = scan
            .beams()
            .filter_map(|beam| {
                let point = beam.point()?;
                Some(robot.seen(sensor_at(beam.time).out_of(point)))
            })
            .collect();
        let is_finite = |point: &Vector2<f64>| point.x.is_finite() && point.y.is_finite();
        if !mounting.is_finite() || !robot.is_finite() || !is_finite(&sensor) || !points.iter().all(is_finite) {
            return Err(NavError::NonFinite {
                what: "scan or the poses during it",
            });
        }
        Ok(Self {
            taken_at,
            sensor,
            points,
        })
    }

    /// From what a file says.
    pub(super) const fn from_parts(taken_at: Micros, sensor: Vector2<f64>, points: Vec<Vector2<f64>>) -> Self {
        Self {
            taken_at,
            sensor,
            points,
        }
    }

    /// The time of the last beam. The points are as seen from where the robot was then.
    pub const fn taken_at(&self) -> Micros {
        self.taken_at
    }

    /// The points, in the order in which they were measured. Beams that didn't come back have none.
    pub fn points(&self) -> &[Vector2<f64>] {
        &self.points
    }

    /// Where the sensor was halfway through the scan, forward and to the right of the robot at its end.
    pub const fn sensor(&self) -> Vector2<f64> {
        self.sensor
    }
}
