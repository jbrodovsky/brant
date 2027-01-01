//! Drives onto a dock, once all else is done.

use brant::route::{DockConfig as DockingConfig, DockProgress, DockShape, DockWay, Docking};
use brant::world::{FloorPlan, Wall, position};
use strapdown::nalgebra::{Rotation2, Vector2};
use strapdown::uom::si::angle::{degree, radian};
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length::meter;
use strapdown::{NavError, PlanarPose};

use super::summary::DockSummary;
use super::{Drive, DriveConfig, DriveError};
use crate::config::DockConfig;

/// Where the robot docks, and how.
#[derive(Clone, Debug, PartialEq)]
pub struct Dock {
    /// The pose of the docked robot, on the floor plan.
    pub pose: PlanarPose,
    /// What the lidar sees of the dock. The floor plan has to have that, too. `None` if the robot goes by its map alone.
    pub shape: Option<DockShape>,
    /// Forwards or backwards.
    pub way: DockWay,
}

impl TryFrom<&DockConfig> for Dock {
    type Error = DriveError;

    fn try_from(config: &DockConfig) -> Result<Self, DriveError> {
        let shape = config.shape_m.as_ref().map(|corners| shape_of(corners)).transpose();
        Ok(Self {
            pose: pose(config),
            shape: shape.map_err(DriveError::DockShape)?,
            way: if config.backwards {
                DockWay::BackIn
            } else {
                DockWay::DriveOn
            },
        })
    }
}

fn shape_of(corners: &[[f64; 2]]) -> Result<DockShape, NavError> {
    DockShape::new(corners.iter().copied().map(Vector2::from).collect())
}

fn pose(config: &DockConfig) -> PlanarPose {
    PlanarPose {
        north: Length::new::<meter>(config.north_m),
        east: Length::new::<meter>(config.east_m),
        heading: Angle::new::<degree>(config.heading_deg),
    }
}

/// The floor `plan` with the dock of the config in it, if the lidar can see one.
pub(super) fn with_dock(plan: FloorPlan, config: Option<&DockConfig>) -> Result<FloorPlan, DriveError> {
    let Some((pose, shape)) = config.and_then(|config| Some((pose(config), config.shape_m.as_ref()?))) else {
        return Ok(plan);
    };
    let turn = Rotation2::new(pose.heading.get::<radian>());
    let corners: Vec<_> = shape
        .iter()
        .map(|corner| turn * Vector2::from(*corner) + position(&pose))
        .collect();
    let sides = corners.iter().zip(corners.iter().skip(1));
    let sides = sides.map(|(from, to)| Wall { from: *from, to: *to });
    let walls = plan.walls().iter().copied().chain(sides).collect();
    let with_dock = FloorPlan::new(plan.name(), plan.start(), walls).map_err(DriveError::DockShape)?;
    Ok(with_dock.with_way(plan.way().to_vec())?)
}

impl Drive<'_> {
    /// Drives onto the dock. The map stays as it is from then on. `None` if the drive is over before the robot is there.
    pub(super) fn dock(&mut self, config: &DriveConfig, dock: &Dock) -> Result<Option<DockSummary>, DriveError> {
        if self.stopped.is_some() {
            return Ok(None);
        }
        self.keep_map(&config.output.folder)?;
        let guide = self.guide(config)?;
        let docking = Docking::new(guide, dock.pose, DockingConfig::new(dock.way)).map_err(DriveError::Dock)?;
        let mut docking = match &dock.shape {
            Some(shape) => docking.with_shape(shape.clone()),
            None => docking,
        };
        let mut progress = DockProgress::Waiting;
        while !matches!(progress, DockProgress::Docked | DockProgress::GaveUp(_)) {
            if self.stopped.is_some() {
                return Ok(None);
            }
            // It would keep the robot off the dock. On the last stretch, the docking looks for what is in the way.
            self.is_guarded = !matches!(progress, DockProgress::Docking(_) | DockProgress::Missed(..));
            if let Some(view) = self.steer_by(progress.speeds())? {
                progress = docking.step(&view.points, &view.pose)?;
            }
        }
        Ok(Some(DockSummary::new(
            &dock.pose,
            &self.robot.pose(),
            progress,
            self.robot.now(),
        )))
    }
}
