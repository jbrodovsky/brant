//! What is around a robot right now.

use strapdown::nalgebra::{Rotation2, Vector2};
use strapdown::uom::si::f64::Length;
use strapdown::uom::si::length::meter;
use strapdown::{NavError, PlanarPose};

use crate::error::check_positive;
use crate::geometry::{Place, Wall, goes_through};
use crate::{FloorPlan, Surroundings};

/// The room that a robot is in. The robot's sensors look at it, and it says when the robot touches something.
///
/// # Examples
///
/// ```
/// use strapdown::PlanarPose;
/// use strapdown::uom::si::f64::{Angle, Length};
/// use strapdown::uom::si::{angle, length};
/// use brant_world::{FloorPlan, Scene};
///
/// let metres = Length::new::<length::meter>;
/// let scene = Scene::new(FloorPlan::corridor()?);
/// let radius = metres(0.2);
///
/// // The corridor runs to the north, and is 2 m wide.
/// let mut pose = PlanarPose { north: metres(20.0), east: metres(1.0), heading: Angle::default() };
/// let to_the_right = scene.distance(&pose, Angle::new::<angle::degree>(90.0), metres(12.0)).unwrap();
/// assert!((to_the_right - metres(1.0)).get::<length::meter>().abs() < 1e-9);
/// assert!(!scene.is_touched_by(radius, &pose)?);
/// pose.east = metres(1.85);
/// assert!(scene.is_touched_by(radius, &pose)?);
/// # Ok::<(), brant_world::WorldError>(())
/// ```
#[derive(Clone, Debug, PartialEq)]
pub struct Scene {
    plan: FloorPlan,
    /// What else the lidar sees.
    seen: Vec<Wall>,
    /// What else the robot can touch.
    solid: Vec<Wall>,
}

impl Scene {
    /// This building.
    pub const fn new(plan: FloorPlan) -> Self {
        Self {
            plan,
            seen: Vec::new(),
            solid: Vec::new(),
        }
    }

    /// This building with what is in `surroundings`, whose origin is that of the plan, on the floor. Their hills and their water
    /// mean nothing here.
    ///
    /// The lidar only sees what is at its height, `lidar_height`. The robot touches all that is lower than its top, at `robot_height`. So
    /// it can hit something low that it has never seen, and it passes under a table.
    pub fn among(plan: FloorPlan, surroundings: &Surroundings, lidar_height: Length, robot_height: Length) -> Self {
        Self {
            plan,
            seen: surroundings.walls_between(lidar_height, lidar_height),
            solid: surroundings.walls_between(Length::default(), robot_height),
        }
    }

    /// The building.
    pub const fn plan(&self) -> &FloorPlan {
        &self.plan
    }

    /// How far it is from `pose` to the next thing in a direction, given from the forward axis towards the right. `None` if
    /// there is nothing within `reach`.
    pub fn distance(
        &self,
        pose: &PlanarPose,
        direction: strapdown::uom::si::f64::Angle,
        reach: Length,
    ) -> Option<Length> {
        let place = Place::new(pose);
        let direction = crate::geometry::towards(place.heading + direction.value);
        self.cast(place.position, direction, reach.get::<meter>())
            .map(Length::new::<meter>)
    }

    /// The same in metres, along a unit vector.
    pub(crate) fn cast(&self, origin: Vector2<f64>, direction: Vector2<f64>, reach: f64) -> Option<f64> {
        let walls = self.plan.walls().iter().chain(&self.seen);
        walls
            .filter_map(|wall| wall.distance_along(origin, direction))
            .reduce(f64::min)
            .filter(|nearest| *nearest <= reach)
    }

    /// How far it is from this pose to the nearest thing, in any direction. A plan always has walls, so there is one. It isn't a
    /// number if the position isn't one.
    pub fn clearance(&self, pose: &PlanarPose) -> Length {
        let position = Place::new(pose).position;
        let walls = self.plan.walls().iter().chain(&self.solid);
        let nearest = walls
            .map(|wall| (wall.nearest(position) - position).norm())
            .reduce(f64::min);
        Length::new::<meter>(nearest.unwrap_or(f64::NAN))
    }

    /// Whether a round robot touches something at `pose`. Its sensors and its motion don't change by that:
    /// whoever simulates it decides what a touch means.
    ///
    /// **It only looks at this moment.** So ask often enough that the robot can't jump through a wall, such as every 10 ms.
    ///
    /// # Errors
    ///
    /// Returns [`NavError::NonFinite`] or [`NavError::Invalid`] if a number of the pose isn't finite, or the radius isn't
    /// more than zero.
    pub fn is_touched_by(&self, radius: Length, pose: &PlanarPose) -> Result<bool, NavError> {
        check_positive(radius.get::<meter>(), "radius of the robot")?;
        if !Place::new(pose).is_finite() {
            return Err(NavError::NonFinite { what: "robot pose" });
        }
        Ok(self.clearance(pose) <= radius)
    }

    /// The same for a robot that is a box. It reaches `front` ahead of the pose, `rear` behind it, and `side` to each side.
    ///
    /// # Errors
    ///
    /// Returns [`NavError::NonFinite`] or [`NavError::Invalid`] if a number of the pose isn't finite, or a length isn't more
    /// than zero.
    pub fn is_touched_by_box(
        &self,
        front: Length,
        rear: Length,
        side: Length,
        pose: &PlanarPose,
    ) -> Result<bool, NavError> {
        for length in [front, rear, side] {
            check_positive(length.get::<meter>(), "size of the robot")?;
        }
        let place = Place::new(pose);
        if !place.is_finite() {
            return Err(NavError::NonFinite { what: "robot pose" });
        }
        let [front, rear, side] = [front, rear, side].map(|length| length.get::<meter>());
        let turned = Rotation2::new(-place.heading);
        let seen = |point: Vector2<f64>| turned * (point - place.position);
        let (low, high) = (Vector2::new(-rear, -side), Vector2::new(front, side));
        let mut walls = self.plan.walls().iter().chain(&self.solid);
        Ok(walls.any(|wall| goes_through(seen(wall.from), seen(wall.to), low, high)))
    }
}

#[cfg(test)]
mod tests {
    use super::goes_through;
    use strapdown::nalgebra::Vector2;

    #[test]
    fn a_wall_touches_a_box_if_any_part_of_it_is_inside() {
        let (low, high) = (Vector2::new(-0.2, -0.1), Vector2::new(0.4, 0.1));
        for (from, to, touches) in [
            // Right through, inside, along a side, and beside it.
            ([-1.0, 0.0], [1.0, 0.05], true),
            ([0.0, 0.0], [0.1, 0.05], true),
            ([-1.0, 0.1], [1.0, 0.1], true),
            ([-1.0, 0.11], [1.0, 0.11], false),
            // Past a corner, just too far and near enough.
            ([0.4, 0.2], [0.6, 0.0], false),
            ([0.4, 0.15], [0.5, 0.05], false),
            ([0.3, 0.15], [0.45, 0.0], true),
            // It ends in front of it.
            ([1.0, 0.0], [0.41, 0.0], false),
            ([1.0, 0.0], [0.39, 0.0], true),
        ] {
            let found = goes_through(from.into(), to.into(), low, high);
            assert_eq!(found, touches, "{from:?} {to:?}");
        }
    }
}
