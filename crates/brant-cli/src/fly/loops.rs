//! The control loops of a vehicle that doesn't run.

use brant_flight::boat::pilot::PropellerBoatPilot;
use brant_flight::loops::each_loop_of;
use brant_flight::orientate::vehicle::path::LineOfSight;
use brant_flight::{ControlFault, PathFollower, PropellerBoat, aerosonde, otter, x500};

use super::boat::Otter;
use super::mission_vehicle::MissionVehicle;
use super::parts::AnyAttitudeLaw;
use super::vehicle::{Aerosonde, SimulatedVehicle, X500};
use crate::config::{ControllerConfig, FlightVehicleConfig, VehicleKind};
use crate::signals::LoopRecord;

/// Those of an aircraft with this controller. The wires are the same with any gains, so these are the usual ones.
pub(crate) fn of_an_aircraft(kind: VehicleKind, controller: ControllerConfig) -> Result<Vec<LoopRecord>, ControlFault> {
    let is_geometric = matches!(controller, ControllerConfig::Geometric { .. });
    match kind {
        VehicleKind::Multirotor if is_geometric => of_the::<X500>(kind, &AnyAttitudeLaw::Geometric(x500::geometric()?)),
        VehicleKind::Multirotor => of_the::<X500>(kind, &AnyAttitudeLaw::Pid(x500::pid()?)),
        VehicleKind::FixedWing if is_geometric => {
            of_the::<Aerosonde>(kind, &AnyAttitudeLaw::Geometric(aerosonde::geometric()?))
        }
        VehicleKind::FixedWing => of_the::<Aerosonde>(kind, &AnyAttitudeLaw::Pid(aerosonde::pid()?)),
    }
}

fn of_the<V: SimulatedVehicle>(kind: VehicleKind, law: &AnyAttitudeLaw) -> Result<Vec<LoopRecord>, ControlFault> {
    let pilot = V::pilot(V::control(&FlightVehicleConfig::of(kind))?)?;
    loops_of::<V>(law, &pilot)
}

/// Those of a boat.
pub(crate) fn of_a_boat() -> Result<Vec<LoopRecord>, ControlFault> {
    let boat = PropellerBoat::new(&otter::properties())?;
    let pilot = PropellerBoatPilot::new(boat, otter::manoeuvres())?;
    loops_of::<Otter>(&otter::steering()?, &pilot)
}

fn loops_of<V: MissionVehicle>(law: &V::Law, pilot: &V::Pilot) -> Result<Vec<LoopRecord>, ControlFault> {
    // The wires are the same with every law.
    let follower = PathFollower::new(LineOfSight::new(1.0)?);
    let mut loops = Vec::new();
    each_loop_of(&follower, law, pilot, &mut |shown| loops.push(shown.into()));
    Ok(loops)
}
