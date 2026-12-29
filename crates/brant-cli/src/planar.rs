//! What the navigation of a robot on a floor and of a boat on the water have in common.

use strapdown::uom::si::f64::Length;
use strapdown::uom::si::length::meter;
use strapdown::{PlanarPose, PlanarStart, StartState, TangentPlane};

/// The `start` of a vehicle, as one that navigates on this `plane` needs it. Its height above the plane is left out.
pub(crate) fn start_on(plane: &TangentPlane, start: &StartState) -> PlanarStart {
    let place = plane.to_local(&start.position);
    let attitude = plane.axes().inverse() * start.attitude;
    let [north, east, _] = place.get::<meter>().into();
    PlanarStart {
        time: start.time,
        pose: PlanarPose {
            north: Length::new::<meter>(north),
            east: Length::new::<meter>(east),
            heading: attitude.roll_pitch_heading().heading,
        },
        position_sigma: start.sigmas.position,
        heading_sigma: start.sigmas.heading,
    }
}
