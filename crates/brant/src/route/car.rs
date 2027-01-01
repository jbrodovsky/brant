//! Paths for cars, which can't turn on the spot.

mod body;
mod path;
mod search;

use std::sync::Arc;

use crate::map::OccupancyGrid;
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::angle::radian;
use strapdown::uom::si::f64::{Length, Time, Velocity};
use strapdown::uom::si::length::{centimeter, meter};
use strapdown::uom::si::time::second;
use strapdown::uom::si::velocity::meter_per_second;
use strapdown::{NavError, PlanarPose};

use self::body::{Body, Field};
use self::search::{Motion, Steering, Trip, find, smooth};
use crate::route::driver::Limits;
use crate::route::error::check_positive;
use crate::route::ground::Ground;
use crate::route::ways::Ways;
use crate::route::{GuideConfig, Layer, RobotShape, RouteError};

pub use path::{CarPath, Curve, Leg};

/// What a car can do, and how careful it is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CarConfig {
    /// What it looks like from above, around the middle of its rear axle.
    pub shape: RobotShape,
    /// The radius of the smallest circle that the middle of its rear axle can drive. Take some more than that, so that it can also
    /// steer back when it is off the path.
    pub turning_radius: Length,
    /// How fast it drives. Only how that compares with the speed limits of the layers matters.
    pub speed: Velocity,
    /// How long it takes to stop and change between forward and reverse. The longer, the longer a way it takes instead.
    pub change: Time,
    /// How much room it wants to each side. It goes through narrower places too, but takes a detour if that isn't much longer.
    pub margin: Length,
    /// It never gets closer to anything than this, unless it starts there.
    pub room: Length,
    /// After so many tries it gives up. A try always takes about the same time, so this sets how long an answer takes at most.
    pub most_tries: u32,
}

impl CarConfig {
    /// For a car of this shape with this smallest turning circle: 0.5 m/s, 2 s to change direction, 5 cm of room, 25 cm if it can
    /// have them, and at most 100 000 tries.
    pub fn new(shape: impl Into<RobotShape>, turning_radius: Length) -> Self {
        Self {
            shape: shape.into(),
            turning_radius,
            speed: Velocity::new::<meter_per_second>(0.5),
            change: Time::new::<second>(2.0),
            margin: Length::new::<centimeter>(25.0),
            room: Length::new::<centimeter>(5.0),
            most_tries: 100_000,
        }
    }

    fn limits(&self) -> Result<Limits, NavError> {
        GuideConfig {
            speed: self.speed,
            margin: self.margin,
            room: self.room,
            ..GuideConfig::new(self.shape)
        }
        .limits()
    }

    fn steering(&self) -> Result<Steering, NavError> {
        let steering = Steering {
            radius: self.turning_radius.get::<meter>(),
            change: self.change.get::<second>(),
        };
        check_positive(steering.radius, "turning radius")?;
        check_positive(steering.change, "time to change direction")?;
        Ok(steering)
    }
}

/// Finds paths for a car on a map, forward and in reverse.
///
/// The paths are lines and parts of circles, and never tighter than the car can turn. The same map gives the same path, bit for bit.
///
/// # Examples
///
/// ```
/// use brant::map::OccupancyGrid;
/// use brant::strapdown::PlanarPose;
/// use brant::strapdown::uom::si::{f64::Length, length::centimeter};
/// use brant::route::{CarConfig, CarPath, CarPlanner, RobotShape, RouteError};
///
/// /// A path for a car that is 50 cm long and 30 cm wide.
/// fn path(map: &OccupancyGrid, from: &PlanarPose, to: &PlanarPose) -> Result<CarPath, RouteError> {
///     let centimeters = Length::new::<centimeter>;
///     let shape = RobotShape::Box {
///         front: centimeters(41.0),
///         rear: centimeters(9.0),
///         side: centimeters(15.0),
///     };
///     CarPlanner::new(&CarConfig::new(shape, centimeters(90.0)))?.plan(map, from, to)
/// }
/// ```
#[derive(Clone, Debug)]
pub struct CarPlanner {
    limits: Limits,
    steering: Steering,
    most_tries: u32,
    layers: Vec<Arc<dyn Layer>>,
}

impl CarPlanner {
    /// Plans for this car.
    ///
    /// # Errors
    ///
    /// Returns [`NavError::NonFinite`] or [`NavError::Invalid`] if a number of the config isn't finite, or not more than zero.
    pub fn new(config: &CarConfig) -> Result<Self, NavError> {
        Ok(Self {
            limits: config.limits()?,
            steering: config.steering()?,
            most_tries: config.most_tries,
            layers: Vec::new(),
        })
    }

    /// Keeps to these [layers](Layer), such as [zones](crate::route::Zone) of the floor.
    #[must_use]
    pub fn with_layers(mut self, layers: Vec<Arc<dyn Layer>>) -> Self {
        self.layers = layers;
        self
    }

    /// The path from one pose to another. What nobody has seen on the map counts as taken.
    ///
    /// # Errors
    ///
    /// Returns
    ///
    /// - [`RouteError::Number`] if a pose isn't finite,
    /// - [`RouteError::StartTaken`] or [`RouteError::GoalTaken`] if the car doesn't fit there,
    /// - [`RouteError::NoWay`] if there is no path,
    /// - [`RouteError::TooHard`] if it has found none after [`CarConfig::most_tries`]. There may be one.
    pub fn plan(&self, map: &OccupancyGrid, from: &PlanarPose, to: &PlanarPose) -> Result<CarPath, RouteError> {
        let (start, goal) = (motion(from)?, motion(to)?);
        let ground = Ground::new(map, &self.layers);
        let ways = Ways::to(goal.place, &ground, &self.limits).ok_or(RouteError::GoalTaken)?;
        let cell = ground.frame().cell;
        let body = Body::new(&self.limits.outline, cell / 4.0);
        let mut field = Field::new(
            &ground,
            ways,
            body,
            self.limits.room,
            self.limits.margin.max(self.limits.room),
        );
        if field.room_at(goal.place, goal.course) < self.limits.room {
            return Err(RouteError::GoalTaken);
        }
        let room = field.room_at(start.place, start.course);
        // By so much, the room on the map may be too small.
        if room < -2.0 * cell {
            return Err(RouteError::StartTaken);
        }
        field.start_from(start.place, room, self.limits.outline.largest());
        let legs = self.legs(&ground, &mut field, start, goal)?;
        Ok(CarPath {
            legs: legs
                .iter()
                .map(|leg| smooth(leg, &field, self.steering.radius))
                .collect(),
        })
    }

    /// The search goes from the end with less room to the other one: it is easier to get out of a tight place than to find into it.
    fn legs(&self, ground: &Ground, field: &mut Field, start: Motion, goal: Motion) -> Result<Vec<Leg>, RouteError> {
        let [at_start, at_goal] = [start, goal].map(|motion| field.room_at(motion.place, motion.course));
        let ways_back = (at_goal < at_start)
            .then(|| Ways::to(start.place, ground, &self.limits))
            .flatten();
        let Some(ways) = ways_back else {
            let trip = Trip {
                start,
                goal,
                is_backwards: false,
            };
            return find(field, self.steering, trip, self.most_tries);
        };
        field.lead_to(ways);
        let trip = Trip {
            start: goal,
            goal: start,
            is_backwards: true,
        };
        let legs = find(field, self.steering, trip, self.most_tries)?;
        Ok(legs.iter().rev().map(Leg::turned_around).collect())
    }
}

fn motion(pose: &PlanarPose) -> Result<Motion, NavError> {
    let place = Vector2::new(pose.north.get::<meter>(), pose.east.get::<meter>());
    let heading = pose.heading.get::<radian>();
    if !(place.x.is_finite() && place.y.is_finite() && heading.is_finite()) {
        return Err(NavError::NonFinite {
            what: "pose of the car",
        });
    }
    Ok(Motion::forward(place, heading))
}
