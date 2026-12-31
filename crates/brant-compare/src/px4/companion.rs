//! A computer on board, beside PX4.

use mavlink::dialects::common::MavMessage;
use strapdown::nalgebra::Vector3;
use strapdown::{Geodetic, Micros, SensorEvent};
use strapdown_physics::BodyState;

use super::Setting;
use crate::CompareError;

/// A program on a computer that the vehicle carries beside PX4, connected by MAVLink.
///
/// It can give PX4 what its own sensors can't, such as a position from a camera. It is no part of a comparison, where both
/// autopilots get the same.
pub trait Companion {
    /// What has to be set in PX4 for this program, beside the [settings](super::settings) of every flight.
    fn settings(&self) -> Vec<Setting> {
        Vec::new()
    }

    /// What PX4 gets of this `event` of a sensor. By default, that is all of it.
    ///
    /// `None` is for a sensor that is connected to this computer alone. Another event is for one whose data go through this computer, or for
    /// a fault that is simulated here. [`Aboard::events`] has the event as it was in any case.
    fn pass_on(&mut self, event: &SensorEvent) -> Option<SensorEvent> {
        Some(*event)
    }

    /// Goes on for one sample of the IMU, and returns what to send to PX4 now.
    ///
    /// # Errors
    ///
    /// Returns [`CompareError::Companion`] if the program can't go on. That ends the flight.
    fn step(&mut self, aboard: &Aboard<'_>) -> Result<Vec<MavMessage>, CompareError>;
}

/// What there is on board at one time.
#[derive(Clone, Copy, Debug)]
pub struct Aboard<'a> {
    /// The time in the simulation, which is also PX4's.
    pub time: Micros,
    /// What the sensors of the vehicle have measured since the last step, in the order in which it came. What the vehicle has lost isn't
    /// there.
    pub events: &'a [SensorEvent],
    /// What is true, for the simulation of a sensor that only this computer has. The program itself can't know it.
    pub truth: &'a BodyState,
    /// What PX4 has said since the last step of where it is, in the order of time.
    pub believed: &'a [Believed],
}

/// Where PX4 believed that it was at one time.
#[derive(Clone, Copy, Debug)]
pub struct Believed {
    /// The time.
    pub time: Micros,
    /// The position.
    pub position: Geodetic,
    /// Its standard deviations to the north, to the east and down, in metres.
    pub position_deviation: Vector3<f64>,
    /// How fast it was to the north, to the east and down, in m/s.
    pub velocity: Vector3<f64>,
    /// Its standard deviations, in m/s.
    pub velocity_deviation: Vector3<f64>,
}

/// No such computer.
#[derive(Clone, Copy, Debug)]
pub(super) struct Alone;

impl Companion for Alone {
    fn step(&mut self, _: &Aboard<'_>) -> Result<Vec<MavMessage>, CompareError> {
        Ok(Vec::new())
    }
}

#[cfg(test)]
mod tests {
    use strapdown::{ImuIncrement, SensorSample, Vec3};

    use super::*;

    #[test]
    fn without_a_companion_px4_gets_every_event_as_it_was() {
        let event = SensorEvent {
            measured_at: Micros(4_000),
            available_at: Micros(5_000),
            sample: SensorSample::Imu(ImuIncrement {
                angle: Vec3::zeros(),
                velocity: Vec3::zeros(),
                interval: Micros(4_000),
            }),
        };
        assert_eq!(Alone.pass_on(&event), Some(event));
        assert_eq!(Alone.settings(), Vec::new());
    }
}
