//! What the simulated world of a flight, a drive or a trip has around its vehicle.

use std::path::Path;

use brant_world::{Body, Surroundings, Touched, WorldError};
use strapdown::uom::si::angle::radian;
use strapdown::uom::si::f64::Length;
use strapdown::uom::si::length::meter;
use strapdown::{PlanarPose, TangentPlane};
use strapdown_physics::BodyState;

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
}

impl Around {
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
