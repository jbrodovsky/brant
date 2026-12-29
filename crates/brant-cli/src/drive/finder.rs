//! What finds the robot by its lidar: the map that it makes, or one that it has already.

use brant_map::{LaserScan, Localizer, LocalizerConfig, Located, Mapper, MapperConfig, OccupancyGrid};
use strapdown::nalgebra::{Matrix3, Vector3};
use strapdown::{Micros, PlanarPose, PlanarStart, SensorSample, SourceId, TangentPlane};

use super::DriveError;

/// Which positions and headings are those of the lidar on its map, for the navigation of the robot. Whatever else finds it, such as the
/// tags that a camera sees, needs another number.
pub const MAP: SourceId = SourceId(10);

/// The errors of two scans one after the other are nearly the same, so the navigation gets only one of them in this time.
const BETWEEN_FIXES: Micros = Micros(1_000_000);
/// What is taken for the errors of the map that the robot makes, in metres and radians. A [`Mapper`] doesn't say.
const MAPPED_TO: (f64, f64) = (0.02, 0.01);

/// How the lidar knows where the robot is.
pub(super) enum Finder {
    /// It maps rooms that it doesn't know.
    Mapping(Box<Mapper>),
    /// It has a map.
    OnAMap {
        map: Box<OccupancyGrid>,
        localizer: Box<Localizer>,
    },
}

/// Decides when the navigation gets what the lidar has found.
#[derive(Debug)]
pub(super) struct Fixes {
    /// The floor, on which the navigation is.
    plane: TangentPlane,
    /// When the last scan was that it got.
    last: Option<Micros>,
    /// How often the map had been corrected by then.
    corrections: u32,
}

impl Finder {
    /// Maps from `start` on.
    pub(super) fn mapping(start: &PlanarStart) -> Result<Self, DriveError> {
        let mapper = Mapper::new(&start.pose, MapperConfig::default())?;
        Ok(Self::Mapping(Box::new(mapper)))
    }

    /// Looks for the robot on `map`, near `start` at first.
    pub(super) fn on_a_map(map: OccupancyGrid, start: &PlanarStart) -> Result<Self, DriveError> {
        let mut localizer = Localizer::new(&map, LocalizerConfig::default())?;
        localizer.start_at(&start.pose, start.position_sigma, start.heading_sigma)?;
        Ok(Self::OnAMap {
            map: Box::new(map),
            localizer: Box::new(localizer),
        })
    }

    /// Takes a scan, and says where the robot was at its end. `None` while it doesn't know. `pose_at` is what else shows how the
    /// robot moves. **It must not know the map,** or that would count twice.
    pub(super) fn step(
        &mut self,
        scan: &LaserScan<'_>,
        pose_at: impl Fn(Micros) -> PlanarPose,
    ) -> Result<Option<Located>, DriveError> {
        match self {
            Self::Mapping(mapper) => mapper.step(scan, pose_at)?,
            Self::OnAMap { localizer, .. } => {
                localizer.step(scan, pose_at)?;
            }
        }
        Ok(self.located())
    }

    /// Where the robot was at the end of the last scan, if it knows.
    pub(super) fn located(&self) -> Option<Located> {
        match self {
            Self::Mapping(mapper) => {
                let (position, heading) = MAPPED_TO;
                let deviations = Vector3::new(position, position, heading);
                Some(Located {
                    pose: mapper.pose(),
                    covariance: Matrix3::from_diagonal(&deviations.component_mul(&deviations)),
                })
            }
            Self::OnAMap { localizer, .. } => localizer.whereabouts().located(),
        }
    }

    /// How often the map was corrected. When this changes, everything that was planned on it is out of date.
    pub(super) const fn corrections(&self) -> u32 {
        match self {
            Self::Mapping(mapper) => mapper.corrections(),
            Self::OnAMap { .. } => 0,
        }
    }

    /// Whether its map changes.
    pub(super) const fn is_mapping(&self) -> bool {
        matches!(self, Self::Mapping(_))
    }

    pub(super) fn map(&mut self) -> Result<&OccupancyGrid, DriveError> {
        Ok(match self {
            Self::Mapping(mapper) => mapper.map()?,
            Self::OnAMap { map, .. } => map,
        })
    }
}

impl Fixes {
    /// For a navigation on this `plane`.
    pub(super) const fn new(plane: TangentPlane) -> Self {
        Self {
            plane,
            last: None,
            corrections: 0,
        }
    }

    /// The position and the heading for the navigation, from a scan that ended at `time`. Nothing if the last ones are still new, but
    /// at once if the map was corrected.
    pub(super) fn next(&mut self, time: Micros, located: &Located, corrections: u32) -> Option<[SensorSample; 2]> {
        let is_new = |last: Micros| time.since(last).is_some_and(|since| since < BETWEEN_FIXES);
        if self.last.is_some_and(is_new) && corrections == self.corrections {
            return None;
        }
        self.last = Some(time);
        self.corrections = corrections;
        Some(located.samples(&self.plane, MAP))
    }
}

#[cfg(test)]
mod tests {
    use super::Fixes;
    use brant_map::Located;
    use strapdown::nalgebra::Matrix3;
    use strapdown::{Micros, PlanarPose, TangentPlane};

    #[test]
    fn the_navigation_gets_a_fix_every_second_and_after_each_correction() {
        let located = Located {
            pose: PlanarPose::default(),
            covariance: Matrix3::identity(),
        };
        let mut fixes = Fixes::new(TangentPlane::local());
        let scans = (0..25).map(|scan| (Micros(scan * 100_000), u32::from(scan >= 13)));
        let given: Vec<_> = scans
            .filter(|(time, corrections)| fixes.next(*time, &located, *corrections).is_some())
            .map(|(time, _)| time.0 / 100_000)
            .collect();
        assert_eq!(given, [0, 10, 13, 23]);
    }
}
