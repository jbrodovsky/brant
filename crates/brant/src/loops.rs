//! The control loops of a vehicle, for a viewer that shows them while it runs.
//!
//! [`Commander::each_loop`](crate::Commander::each_loop) and [`Autopilot::each_loop`](crate::Autopilot::each_loop) go
//! through them from the outside in: from the path, over the motion of the vehicle, to its actuators.

use crate::blocks::Diagram;

use crate::{CourseLaw, MotionLaw, PathFollower, Vehicle};

/// One control loop of a vehicle.
#[derive(Clone, Copy)]
pub struct ControlLoop<'a> {
    /// What it does, such as `attitude`. A loop inside of another one has the name of that in front: `motion.energy`.
    pub name: &'static str,
    /// How it is wired and what is on its wires, or `None` if it isn't written as a
    /// [`diagram!`](crate::blocks::diagram).
    ///
    /// The values are only there with the feature `signals`. [`Diagram::each_signal`] says more.
    pub diagram: Option<&'a dyn Diagram>,
}

impl<'a> ControlLoop<'a> {
    /// A loop that is a diagram.
    pub const fn drawn(name: &'static str, diagram: &'a dyn Diagram) -> Self {
        Self {
            name,
            diagram: Some(diagram),
        }
    }

    /// A loop that is written as usual code, so nobody can see into it.
    pub const fn undrawn(name: &'static str) -> Self {
        Self { name, diagram: None }
    }
}

impl core::fmt::Debug for ControlLoop<'_> {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let diagram = self.diagram.map(|diagram| diagram.drawing().name);
        formatter
            .debug_struct("ControlLoop")
            .field("name", &self.name)
            .field("diagram", &diagram)
            .finish()
    }
}

/// Shows `see` the loops of an autopilot of these parts, in the order in which each feeds the next one.
///
/// This is for whoever wants to know how they are wired without making the autopilot. One that is there already shows them with
/// [`Autopilot::each_loop`](crate::Autopilot::each_loop).
pub fn each_loop_of<L, A, V>(
    follower: &PathFollower<L>,
    motion_law: &A,
    vehicle: &V,
    see: &mut dyn FnMut(ControlLoop<'_>),
) where
    L: CourseLaw,
    A: MotionLaw<V::Motion>,
    V: Vehicle,
{
    see(ControlLoop::drawn("path", follower));
    vehicle.each_loop(see);
    motion_law.each_loop(see);
    // No vehicle has a diagram for this.
    see(ControlLoop::undrawn("allocation"));
}
