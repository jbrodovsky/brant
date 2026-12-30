//! What a mission needs of a vehicle: one that flies as well as a boat.

use brant_flight::{ControlFault, FromPath, LostLimits, Manoeuvres, MotionLaw, PathLaws, Vehicle, lost_limits};
use brant_world::Body;
use strapdown::uom::si::f64::{Length, Velocity};
use strapdown::{Micros, NavError, Plant, SensorSource};
use strapdown_physics::{AirRelative, Airframe, BodyState, Incline, Simulator, Touchdown};

use super::flight_record::ActuatorSettings;
use super::parts::AnyAttitudeLaw;
use super::vehicle::{MissionStyle, SimulatedVehicle};

/// What a vehicle's autopilot sets its actuators to.
pub(super) type PilotActuators<V> = <<V as MissionVehicle>::Pilot as Vehicle>::Actuators;

/// A vehicle that can go on a mission in the simulator.
pub(super) trait MissionVehicle {
    /// The simulated vehicle, with everything around it.
    type World: World;
    /// How it goes through the parts of a mission.
    type Pilot: Manoeuvres<Command: FromPath> + Clone;
    /// What makes it move as its pilot says.
    type Law: MotionLaw<<Self::Pilot as Vehicle>::Motion> + Clone;

    /// What holds it before its mission.
    const HOLD: Hold;

    fn mission_style() -> MissionStyle;

    /// The room that it takes up around its center of mass.
    fn body() -> Body;

    fn pilot() -> Result<Self::Pilot, ControlFault>;

    /// What its actuators are set to while it is disarmed.
    fn actuators_off() -> PilotActuators<Self>;

    /// The path laws with settings for this vehicle at `speed`.
    fn path_laws(speed: Velocity) -> Result<PathLaws, ControlFault>;

    /// When it counts as lost.
    fn lost() -> LostLimits;

    /// The speed over the ground on a line at `speed`, straight against a wind or a current of `headwind`.
    fn ground_speed(speed: Velocity, headwind: Velocity) -> Velocity;

    /// What the simulator is told if the autopilot wants `actuators`.
    fn for_world(actuators: &PilotActuators<Self>) -> <Self::World as Plant>::Actuators;

    /// What the log says if the autopilot wants `actuators`.
    fn for_log(actuators: &PilotActuators<Self>) -> ActuatorSettings;
}

/// What holds a vehicle before its mission.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Hold {
    /// Nothing: it stands on the ground.
    Nothing,
    /// A launcher, which sets it off once it has been ready for a moment.
    Launcher,
    /// A mooring, which is let go as soon as it is armed.
    Mooring,
}

/// A simulated vehicle, with everything around it.
pub(super) trait World: Plant + SensorSource<Error = NavError> {
    fn time(&self) -> Micros;

    fn state(&self) -> &BodyState;

    /// The air around the vehicle.
    fn air(&self) -> Result<AirRelative, NavError>;

    /// Lets go of a vehicle that something holds.
    fn launch(&mut self) -> Result<(), NavError>;

    /// Says how high the ground below it is from now on.
    fn move_ground(&mut self, height: Length, incline: Incline) -> Result<(), NavError>;

    /// How it came down onto the ground, if it has since the last call.
    fn take_touchdown(&mut self) -> Option<Touchdown>;
}

impl<F: Airframe<A>, const A: usize> World for Simulator<F, A> {
    fn time(&self) -> Micros {
        self.time()
    }

    fn state(&self) -> &BodyState {
        self.state()
    }

    fn air(&self) -> Result<AirRelative, NavError> {
        self.air()
    }

    fn launch(&mut self) -> Result<(), NavError> {
        self.launch()
    }

    fn move_ground(&mut self, height: Length, incline: Incline) -> Result<(), NavError> {
        self.move_ground(height, incline)
    }

    fn take_touchdown(&mut self) -> Option<Touchdown> {
        self.take_touchdown()
    }
}

/// Whatever flies can go on a mission.
impl<V: SimulatedVehicle> MissionVehicle for V {
    type World = Simulator<V::Airframe, 4>;
    type Pilot = V::Pilot;
    type Law = AnyAttitudeLaw;

    const HOLD: Hold = if V::LAUNCH_SPEED.is_some() {
        Hold::Launcher
    } else {
        Hold::Nothing
    };

    fn mission_style() -> MissionStyle {
        <V as SimulatedVehicle>::mission_style()
    }

    fn body() -> Body {
        <V as SimulatedVehicle>::body()
    }

    fn pilot() -> Result<V::Pilot, ControlFault> {
        V::control().and_then(<V as SimulatedVehicle>::pilot)
    }

    fn actuators_off() -> PilotActuators<V> {
        <V as SimulatedVehicle>::actuators_off()
    }

    fn path_laws(speed: Velocity) -> Result<PathLaws, ControlFault> {
        <V as SimulatedVehicle>::path_laws(speed)
    }

    fn lost() -> LostLimits {
        lost_limits()
    }

    fn ground_speed(speed: Velocity, headwind: Velocity) -> Velocity {
        <V as SimulatedVehicle>::ground_speed(speed, headwind)
    }

    fn for_world(actuators: &PilotActuators<V>) -> <V::Airframe as Airframe<4>>::Actuators {
        V::for_airframe(actuators)
    }

    fn for_log(actuators: &PilotActuators<V>) -> ActuatorSettings {
        <V as SimulatedVehicle>::for_log(actuators)
    }
}
