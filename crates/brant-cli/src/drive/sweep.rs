//! Brings a tool over the whole floor, once the robot has been at its goals.

use std::sync::Arc;

use brant_map::ScanPoints;
use brant_route::{Coverage, Guide, GuideConfig, Job, JobProgress, Layer, RouteError, Rule, Zone};
use brant_world::position;
use strapdown::PlanarPose;
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::f64::Length;
use strapdown::uom::si::length::{centimeter, meter};

use super::summary::FloorSummary;
use super::{Drive, DriveConfig, DriveError, check_route, layers};
use crate::config::CoverConfig;
use crate::scene::{PlannedPath, SceneRecord};

/// So often it sets out for what is left. In the first round, something may have been in the way.
const ROUNDS: usize = 3;
/// How far it keeps from the furniture if nobody says otherwise, in centimetres. A robot that only passes by keeps farther.
const MARGIN: f64 = 10.0;

/// What a robot sweeps, and with what.
#[derive(Clone, Debug, PartialEq)]
pub struct Sweep {
    /// How wide its tool is, such as a brush. It is round and in the middle of the robot.
    pub tool: Length,
    /// The part of the floor to sweep. The robot has to be in there when it begins. `None` is the whole floor.
    pub area: Option<Area>,
}

impl TryFrom<&CoverConfig> for Sweep {
    type Error = DriveError;

    fn try_from(config: &CoverConfig) -> Result<Self, DriveError> {
        Ok(Self {
            tool: Length::new::<meter>(config.tool_width_m),
            area: match &config.corners_m {
                Some(corners) => Some(Area::new(corners.iter().copied().map(Vector2::from).collect())?),
                None => None,
            },
        })
    }
}

/// The part of the floor that a robot doesn't leave while it sweeps.
#[derive(Clone, Debug, PartialEq)]
pub struct Area(Zone);

impl Area {
    /// The part of the floor within these corners, north and east in metres. Name them in their order around it, either way.
    ///
    /// # Errors
    ///
    /// Returns a [`DriveError::CoverArea`] if there are fewer than three corners, or if a number isn't finite.
    pub fn new(corners: Vec<Vector2<f64>>) -> Result<Self, DriveError> {
        let inside = Zone::new(corners, Rule::Closed).map_err(DriveError::CoverArea)?;
        Ok(Self(inside))
    }
}

impl Layer for Area {
    fn rule(&self, place: Vector2<f64>) -> Rule {
        opposite(self.0.rule(place))
    }

    fn rule_in(&self, middle: Vector2<f64>, side: f64) -> Rule {
        opposite(self.0.rule_in(middle, side))
    }
}

/// Closes what is free, and opens what is closed.
fn opposite(rule: Rule) -> Rule {
    if rule == Rule::Closed { Rule::Free } else { Rule::Closed }
}

/// The settings of the route, but nearer to the walls.
fn guide_config(config: &DriveConfig) -> Result<GuideConfig, DriveError> {
    let mut guide = check_route(&config.route)?;
    if config.route.margin_m.is_none() {
        guide.margin = Length::new::<centimeter>(MARGIN);
    }
    Ok(guide)
}

impl Drive<'_> {
    /// Brings a tool over the floor. If the drive is over before that, the summary says how far it came.
    pub(super) fn cover(&mut self, config: &DriveConfig, sweep: &Sweep) -> Result<FloorSummary, DriveError> {
        let mut summary = FloorSummary::new(sweep.tool);
        if self.stopped.is_some() {
            return Ok(summary);
        }
        self.is_guarded = true;
        let mut layers = layers(config);
        layers.extend(sweep.area.clone().map(|area| Arc::new(area) as Arc<dyn Layer>));
        let guide = Guide::new(self.finder.map()?, guide_config(config)?)?.with_layers(layers);
        let mut floor = Coverage::new(&guide, sweep.tool, self.place()).map_err(DriveError::Cover)?;
        for round in 0..=ROUNDS {
            let stops = match floor.stops(self.place()) {
                Ok(stops) => stops,
                // What is new on its map is so near that it can't set out from here.
                Err(RouteError::StartTaken) => break,
                Err(source) => return Err(DriveError::Cover(source)),
            };
            summary.is_finished = stops.is_empty();
            if summary.is_finished || round == ROUNDS {
                break;
            }
            let rows = PlannedPath::to_places(stops.iter().map(|stop| [stop.place.x, stop.place.y]));
            self.recorder
                .add_scene(self.robot.now(), &self.plane, &SceneRecord::Mission(rows))?;
            let job = Job::new(guide.clone(), stops).map_err(DriveError::Cover)?;
            self.sweep(job, &mut floor)?;
            if self.stopped.is_some() {
                break;
            }
        }
        summary.done = floor.done();
        summary.left = floor.left().collect();
        summary.end = self.robot.now();
        Ok(summary)
    }

    /// Drives all rows of `job`, but for those that it has to give up.
    fn sweep(&mut self, mut job: Job, floor: &mut Coverage) -> Result<(), DriveError> {
        job.renew_map(self.finder.map()?)?;
        let mut corrections = self.finder.corrections();
        let mut progress = JobProgress::Waiting;
        while progress != JobProgress::Done && self.stopped.is_none() {
            let Some(view) = self.steer_by(progress.speeds())? else {
                continue;
            };
            if self.finder.corrections() != corrections {
                corrections = self.finder.corrections();
                job.renew_map(self.finder.map()?)?;
            }
            progress = next(&mut job, floor, &view.points, &view.pose)?;
        }
        Ok(())
    }

    /// Where the robot takes itself to be now.
    fn place(&self) -> Vector2<f64> {
        position(&self.pose_at(self.robot.now()))
    }
}

/// The tool works all the time, so there is nothing to do at a stop.
fn next(
    job: &mut Job,
    floor: &mut Coverage,
    points: &ScanPoints,
    pose: &PlanarPose,
) -> Result<JobProgress, RouteError> {
    floor.pass(position(pose));
    let progress = job.step(points, pose)?;
    if matches!(progress, JobProgress::At(_) | JobProgress::GaveUp(..)) {
        job.carry_on();
    }
    Ok(progress)
}
