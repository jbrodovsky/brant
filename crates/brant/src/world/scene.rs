//! What is around a robot right now.

use strapdown::nalgebra::{Rotation2, Vector2};
use strapdown::uom::si::f64::Length;
use strapdown::uom::si::length::meter;
use strapdown::{NavError, PlanarPose};

use crate::world::error::check_positive;
use crate::world::geometry::{Place, Wall, goes_through};
use crate::world::{FloorPlan, Surroundings};

/// The room that a robot is in. The robot's sensors look at it, and it says when the robot touches something.
///
/// # Examples
///
/// ```
/// use strapdown::PlanarPose;
/// use strapdown::uom::si::f64::{Angle, Length};
/// use strapdown::uom::si::{angle, length};
/// use brant::world::{FloorPlan, Scene};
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
/// # Ok::<(), brant::world::WorldError>(())
/// ```
#[derive(Clone, Debug, PartialEq)]
pub struct Scene {
    plan: FloorPlan,
    /// What else the lidar sees.
    seen: Vec<Wall>,
    /// What else the robot can touch.
    solid: Vec<Wall>,
    /// What of that has an inside.
    filled: Surroundings,
}

impl Scene {
    /// This building.
    pub fn new(plan: FloorPlan) -> Self {
        Self {
            plan,
            seen: Vec::new(),
            solid: Vec::new(),
            filled: Surroundings::default(),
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
            filled: surroundings.filled_between(Length::default(), robot_height),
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
        let direction = crate::world::geometry::towards(place.heading + direction.value);
        self.cast(place.position, direction, reach.get::<meter>())
            .map(Length::new::<meter>)
    }

    /// The same in metres, along a unit vector.
    pub(super) fn cast(&self, origin: Vector2<f64>, direction: Vector2<f64>, reach: f64) -> Option<f64> {
        let walls = self.plan.walls().iter().chain(&self.seen);
        walls
            .filter_map(|wall| wall.distance_along(origin, direction))
            .reduce(f64::min)
            .filter(|nearest| *nearest <= reach)
    }

    /// How far it is from this pose to the nearest thing, in any direction. A plan always has walls, so there is one. Zero
    /// inside of a pillar or a block. It isn't a number if the position isn't one.
    pub fn clearance(&self, pose: &PlanarPose) -> Length {
        let position = Place::new(pose).position;
        if self.filled.surround(position) {
            return Length::default();
        }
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
        Ok(self.filled.surround(place.position)
            || walls.any(|wall| goes_through(seen(wall.from), seen(wall.to), low, high)))
    }
}

#[cfg(test)]
mod tests {
    use super::{Scene, goes_through};
    use crate::world::{FloorPlan, Surroundings};
    use strapdown::PlanarPose;
    use strapdown::nalgebra::Vector2;
    use strapdown::uom::si::f64::{Angle, Length};
    use strapdown::uom::si::length::meter;

    /// The robot is far from the sides of what it is in.
    #[test]
    fn whatever_is_inside_of_something_solid_touches_it() {
        let metres = Length::new::<meter>;
        let around = Surroundings::from_toml(
            "[[block]]\ncorners_m = [[5, -2], [9, -2], [9, 4], [5, 4]]\n\
             [[block]]\ncorners_m = [[15, -2], [19, -2], [19, 4], [15, 4]]\nbottom_m = 0.8\n\
             [[pillar]]\nnorth_m = 25\neast_m = 1\nradius_m = 0.9\n",
        );
        let scene = Scene::among(
            FloorPlan::corridor().unwrap(),
            &around.unwrap(),
            metres(0.2),
            metres(0.3),
        );
        for (north, is_touched) in [(3.0, false), (7.0, true), (17.0, false), (25.0, true)] {
            let pose = PlanarPose {
                north: metres(north),
                east: metres(1.0),
                heading: Angle::default(),
            };
            assert_eq!(scene.is_touched_by(metres(0.1), &pose), Ok(is_touched), "{north}");
            let box_of_robot = scene.is_touched_by_box(metres(0.1), metres(0.1), metres(0.1), &pose);
            assert_eq!(box_of_robot, Ok(is_touched), "{north}");
            assert_eq!(scene.clearance(&pose) == Length::default(), is_touched, "{north}");
        }
    }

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
