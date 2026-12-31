//! The control loops of a vehicle that doesn't run.

use brant_flight::loops::each_loop_of;
use brant_flight::orientate::vehicle::path::LineOfSight;
use brant_flight::{ControlFault, PathFollower, otter};

use super::boat::Otter;
use super::mission_vehicle::MissionVehicle;
use super::vehicle::{Aerosonde, SimulatedVehicle, X500};
use crate::config::{ControllerKind, VehicleKind};
use crate::signals::LoopRecord;

/// Those of an aircraft with this controller.
pub(crate) fn of_an_aircraft(kind: VehicleKind, controller: ControllerKind) -> Result<Vec<LoopRecord>, ControlFault> {
    match kind {
        VehicleKind::Multirotor => loops_of::<X500>(&X500::attitude_law(controller)?),
        VehicleKind::FixedWing => loops_of::<Aerosonde>(&Aerosonde::attitude_law(controller)?),
    }
}

/// Those of a boat.
pub(crate) fn of_a_boat() -> Result<Vec<LoopRecord>, ControlFault> {
    loops_of::<Otter>(&otter::steering()?)
}

fn loops_of<V: MissionVehicle>(law: &V::Law) -> Result<Vec<LoopRecord>, ControlFault> {
    // The wires are the same with every law.
    let follower = PathFollower::new(LineOfSight::new(1.0)?);
    let mut loops = Vec::new();
    each_loop_of(&follower, law, &V::pilot()?, &mut |shown| loops.push(shown.into()));
    Ok(loops)
}
