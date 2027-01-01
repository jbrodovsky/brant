//! What the simulator and the program that drives say to each other, a line each.
//!
//! Units are SI, times are in microseconds, and angles count to the left. The wheels begin at zero, with x ahead. On the map, x is east
//! and y is north. So a program for ROS can take the numbers as they are.
//!
//! | The simulator says | |
//! |---|---|
//! | `goal x y` | A place to go to. All of them come first |
//! | `clock time` | The time now |
//! | `wheels time x y heading forward turn` | Where the wheels alone have the robot, and how fast it is |
//! | `scan time first step between range...` | A turn of the lidar: when it began, the angles, the time between two beams, and how far each went, or `inf` |
//! | `go number` | Drive to this goal now |
//!
//! | The program says | |
//! |---|---|
//! | `ready` | It can begin |
//! | `speeds forward turn` | What the wheels should do from now on |
//! | `arrived` | It is at the goal |
//! | `gave-up` | It isn't, and has stopped trying |

use brant::map::LaserScan;
use brant::route::Speeds;
use brant::world::Scan;
use strapdown::uom::si::angle::radian;
use strapdown::uom::si::angular_velocity::radian_per_second;
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length::meter;
use strapdown::uom::si::velocity::meter_per_second;
use strapdown::{Micros, PlanarPose};

use crate::Result;

/// The nearest and the farthest that the lidar sees, in metres.
const RANGES: (f64, f64) = (0.15, 12.0);

/// The first word of a line, and the numbers after it.
pub(crate) fn words(line: &str) -> Result<(&str, Vec<f64>)> {
    let mut words = line.split_whitespace();
    let first = words.next().unwrap_or_default();
    let numbers = words.map(str::parse).collect::<std::result::Result<_, _>>();
    Ok((first, numbers.map_err(|error| format!("{line}: {error}"))?))
}

/// A whole number of microseconds.
pub(crate) fn micros(time: f64) -> Result<Micros> {
    Ok(Micros(format!("{time:.0}").parse()?))
}

/// What the wheels have measured until now.
pub(crate) fn wheels(time: Micros, pose: &PlanarPose, speeds: &Speeds) -> String {
    format!(
        "wheels {} {} {} {} {} {}",
        time.0,
        pose.north.get::<meter>(),
        -pose.east.get::<meter>(),
        -pose.heading.get::<radian>(),
        speeds.forward.get::<meter_per_second>(),
        -speeds.turn_rate.get::<radian_per_second>(),
    )
}

/// The pose of the wheels.
pub(crate) fn wheel_pose(x: f64, y: f64, heading: f64) -> PlanarPose {
    PlanarPose {
        north: Length::new::<meter>(x),
        east: Length::new::<meter>(-y),
        heading: Angle::new::<radian>(-heading),
    }
}

/// A turn of the lidar.
pub(crate) fn scan(scan: &Scan) -> String {
    let scan = scan.view();
    let between = scan.duration.0 as f64 / scan.ranges.len() as f64;
    let ranges = scan.ranges.iter().map(|range| {
        let range = range.map_or(f64::INFINITY, |range| range.get::<meter>());
        format!(" {range:.4}")
    });
    format!(
        "scan {} {} {} {between}{}",
        scan.started_at.0,
        -scan.first_angle.get::<radian>(),
        -scan.angle_step.get::<radian>(),
        ranges.collect::<String>(),
    )
}

/// A turn of the lidar, from its line.
pub(crate) struct Turn {
    started_at: Micros,
    duration: Micros,
    /// Where the first beam points, and the angle to the next one.
    angles: [Angle; 2],
    ranges: Vec<Option<Length>>,
}

impl Turn {
    /// Takes the numbers of a line.
    pub(crate) fn new(numbers: &[f64]) -> Result<Self> {
        let [time, first, step, between, ranges @ ..] = numbers else {
            return Err("a scan has at least four numbers".into());
        };
        let seen = |range: &f64| range.is_finite().then(|| Length::new::<meter>(*range));
        Ok(Self {
            started_at: micros(*time)?,
            duration: micros(between * ranges.len() as f64)?,
            angles: [first, step].map(|angle| Angle::new::<radian>(-angle)),
            ranges: ranges.iter().map(seen).collect(),
        })
    }

    /// As the localizer takes it.
    pub(crate) fn view(&self) -> LaserScan<'_> {
        let [first_angle, angle_step] = self.angles;
        LaserScan {
            started_at: self.started_at,
            duration: self.duration,
            first_angle,
            angle_step,
            smallest_range: Length::new::<meter>(RANGES.0),
            largest_range: Length::new::<meter>(RANGES.1),
            ranges: &self.ranges,
        }
    }
}
