//! What the sensors and the navigation of a robot in rooms do in a second, while it stands.

use brant::world::{LidarRobot, Seen};
use strapdown::uom::si::f64::{AngularVelocity, Velocity};
use strapdown::{Estimator, Micros};
use strapdown_physics::Seed;

use super::{DriveConfig, DriveError};
use crate::config::DriveFile;
use crate::timing::{DURATION, LoopTiming, SensorKind, Tally, Timing};

/// The timing of a drive.
///
/// # Errors
///
/// Returns the [`DriveError`] that a drive would return for its place, its sensors or its start.
pub(crate) fn of_a_drive(file: &DriveFile) -> Result<Timing, DriveError> {
    let config = DriveConfig::try_from(file)?;
    let plane = config.plane();
    let start = config.start.pose(&config.plan)?;
    let mut navigator = config.motion.navigator_on(plane, start)?;
    let seed = Seed::single(config.seed);
    let mut robot = LidarRobot::on_plane(config.plan.clone(), plane, config.lidar, &config.motion, seed)?;
    let mut tally = Tally::default();
    let (begin, mut step) = (robot.now(), None);
    while robot.now() < DURATION {
        for seen in robot.go(Velocity::default(), AngularVelocity::default())? {
            match seen {
                Seen::Sensor(event) => {
                    tally.add_event(&event);
                    tally.estimate(|tally| navigator.handle(&event, &mut |report| tally.add_report(&report)))?;
                }
                Seen::Scan(scan) => tally.add(
                    SensorKind::LIDAR,
                    0,
                    Micros(scan.view().started_at.0.saturating_add(scan.view().duration.0)),
                    scan.available_at,
                ),
            }
        }
        step = step.or_else(|| robot.now().since(begin));
    }
    tally.estimate(|tally| navigator.finish(&mut |report| tally.add_report(&report)))?;
    let loops = step.map(|step| LoopTiming::new("motion control", step));
    Ok(tally.timing(loops.into_iter().collect()))
}
