//! What the simulated world of a flight, a drive or a trip has around its vehicle.

use std::path::Path;

use brant_world::{Body, Surroundings, Touched, WorldError};
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::angle::radian;
use strapdown::uom::si::f64::Length;
use strapdown::uom::si::length::meter;
use strapdown::{Micros, NavError, PlanarPose, TangentPlane, Vec3};
use strapdown_physics::{BodyState, Earth, Water};

use crate::scene::{Environment, WaterSurface};

/// Reads the file that a config names, if it names one.
pub(crate) fn read(file: Option<&Path>) -> Result<Surroundings, WorldError> {
    file.map_or_else(|| Ok(Surroundings::default()), Surroundings::load)
}

/// The surroundings of a vehicle that goes on a mission, and the room that it takes up in them.
#[derive(Debug)]
pub(crate) struct Around {
    pub(crate) surroundings: Surroundings,
    /// Has their origin, and their north.
    pub(crate) plane: TangentPlane,
    /// The height of their origin, as the vehicle counts its height.
    pub(crate) ground: Length,
    pub(crate) body: Body,
    /// What a boat floats on.
    pub(crate) water: Option<Water>,
}

impl Around {
    /// All that stays as it is, for the log.
    pub(crate) fn environment(&self) -> Environment {
        let level = self
            .water
            .as_ref()
            .map(|water| (water.level - self.ground).get::<meter>());
        Environment::new(self.surroundings.clone(), level, &self.body)
    }

    /// The surface of the water around a boat in this `state`, for the log. `None` if there are no waves.
    pub(crate) fn water_around(&self, state: &BodyState, time: Micros) -> Result<Option<WaterSurface>, NavError> {
        let Some(water) = self.water.as_ref().filter(|water| water.waves.is_some()) else {
            return Ok(None);
        };
        let earth = if self.plane.is_local() {
            Earth::local()
        } else {
            Earth::wgs84()
        };
        let height_at = |place: Vector2<f64>| {
            let point = Vec3::from_si(place.push(0.0));
            let height = water.surface_height(&self.plane.to_ecef(&point), time, &earth)?;
            Ok((height - self.ground).get::<meter>())
        };
        let boat = self.plane.to_local(&state.position).get::<meter>();
        WaterSurface::around(boat.xy(), height_at).map(Some)
    }

    /// What the vehicle touches if this is its true `state`, and its true `height`.
    pub(crate) fn touched_by(&self, state: &BodyState, height: Length) -> Option<Touched> {
        let position = self.plane.to_local(&state.position).si().map(Length::new::<meter>);
        let attitude = self.plane.axes().inverse() * state.attitude;
        let pose = PlanarPose {
            north: position.x,
            east: position.y,
            heading: attitude.roll_pitch_heading().heading,
        };
        debug_assert!(
            pose.heading.get::<radian>().is_finite(),
            "the simulator refuses such a state"
        );
        self.surroundings.touched_by(&self.body, &pose, height - self.ground)
    }
}
