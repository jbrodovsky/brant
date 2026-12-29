//! Many vehicles in one process. Each is a plain value with a world of its own, so no two of them share anything.

use std::any::Any;
use std::error::Error;
use std::num::NonZeroUsize;
use std::thread;

use brant_flight::orientate::vehicle::path::LineOfSight;
use brant_flight::regulate::geometric::AttitudeController;
use brant_flight::{
    Commander, CommanderConfig, CommanderStatus, Disarmed, Fences, Mission, Multirotor, MultirotorPilot,
    NavigationFrame, OutsideLimits, PathFollower, PathPoint, Refusal, Request, lost_limits, x500,
};
use strapdown::uom::si::f64::AngularVelocity;
use strapdown::{
    Alignment, AlignmentConfig, BiasSigmas, HealthLimits, Micros, NavError, Plant, SensorSource, StartState,
};

use crate::setup::{meters, meters_per_second, start_sigmas};
use crate::x500::{Navigation, SAMPLE, World, navigation_config, navigation_from, position, standing_beside};

/// Why a vehicle couldn't be flown. It can go from one thread to another.
pub type FleetError = Box<dyn Error + Send + Sync>;

type MakeNavigation = fn(&StartState) -> Result<Navigation, NavError>;

/// The autopilot of an x500, from arming to disarming.
type Pilot = Commander<Navigation, LineOfSight<f64>, AttitudeController<f64>, MultirotorPilot, MakeNavigation>;

// --8<-- [start:vehicle]
/// A simulated x500 with its autopilot.
#[derive(Debug)]
pub struct Vehicle {
    world: World,
    commander: Pilot,
    status: Option<CommanderStatus>,
}
// --8<-- [end:vehicle]

impl Vehicle {
    /// One that stands so many metres to the north and to the east of the [`place`](crate::setup::place), without a mission.
    ///
    /// # Errors
    ///
    /// Returns an error if there is no such place.
    pub fn new(seed: u64, north: f64, east: f64) -> Result<Self, FleetError> {
        Ok(Self {
            world: standing_beside(seed, north, east)?,
            commander: commander()?,
            status: None,
        })
    }

    /// Gives it a mission and fences for its next flight.
    ///
    /// # Errors
    ///
    /// Returns a [`Refusal`] if it is armed.
    pub const fn give(&mut self, mission: Mission, fences: Fences) -> Result<(), Refusal> {
        match self.commander.load(mission) {
            Ok(()) => self.commander.set_fences(fences),
            refused => refused,
        }
    }

    /// Asks it to do something.
    ///
    /// # Errors
    ///
    /// Returns a [`Refusal`] with the reason if it won't.
    pub fn request(&mut self, request: Request) -> Result<(), Refusal> {
        self.commander.request(request)
    }

    /// What it is doing. `None` before the first step.
    pub const fn status(&self) -> Option<&CommanderStatus> {
        self.status.as_ref()
    }

    /// Whether it is armed.
    pub const fn is_armed(&self) -> bool {
        matches!(self.status, Some(CommanderStatus::Armed(_)))
    }

    /// Whether it can be armed.
    pub const fn is_ready(&self) -> bool {
        matches!(
            self.status,
            Some(CommanderStatus::Disarmed(Disarmed { ready: Ok(()), .. }))
        )
    }

    /// The time of its world.
    pub const fn time(&self) -> Micros {
        self.world.time()
    }

    /// Where it is.
    ///
    /// # Errors
    ///
    /// None in practice: it stays near the ground.
    pub fn place(&self) -> Result<PathPoint, NavError> {
        position(&self.world)
    }

    // --8<-- [start:step]
    /// Goes on by one sample of the IMU.
    ///
    /// # Errors
    ///
    /// Returns an error if the simulation can't go on.
    pub fn step(&mut self) -> Result<(), FleetError> {
        let mut events = Vec::new();
        while let Some(event) = self.world.next()? {
            events.push(event);
        }
        let now = self.world.time();
        let output = self.commander.step(now, &events, &mut |_report| {});
        self.world.command(&output.actuators)?;
        self.world.advance(Micros(now.0.saturating_add(SAMPLE.0)))?;
        self.status = Some(output.status);
        Ok(())
    }
    // --8<-- [end:step]
}

// --8<-- [start:advance]
/// Lets all vehicles go on by so many steps, on so many threads. How many threads there are changes nothing but the time that it takes.
///
/// # Errors
///
/// Returns the error of the first vehicle that can't go on, or what a thread said that panicked.
pub fn advance(vehicles: &mut [Vehicle], steps: usize, threads: NonZeroUsize) -> Result<(), FleetError> {
    let share = vehicles.len().div_ceil(threads.get()).max(1);
    let go_on = |vehicles: &mut [Vehicle]| {
        vehicles
            .iter_mut()
            .try_for_each(|vehicle| (0..steps).try_for_each(|_| vehicle.step()))
    };
    thread::scope(|scope| {
        let running: Vec<_> = vehicles
            .chunks_mut(share)
            .map(|share| scope.spawn(move || go_on(share)))
            .collect();
        running
            .into_iter()
            .try_for_each(|thread| thread.join().map_err(panicked)?)
    })
}
// --8<-- [end:advance]

/// The error of a thread that panicked, with its message.
fn panicked(payload: Box<dyn Any + Send>) -> FleetError {
    let message = payload.downcast::<String>().map_or_else(
        |other| other.downcast::<&str>().map_or("no message", |text| *text).to_owned(),
        |text| *text,
    );
    format!("a thread has panicked: {message}").into()
}

fn commander() -> Result<Pilot, FleetError> {
    let (ins, sigmas) = (navigation_config(), start_sigmas());
    let biases = BiasSigmas {
        accel: sigmas.accel_bias,
        gyro: sigmas.gyro_bias,
        baro: meters(100.0),
        mag: sigmas.mag_bias,
    };
    let config = CommanderConfig {
        frame: NavigationFrame::Geodetic,
        actuators_off: [AngularVelocity::default(); 4],
        samples_per_command: 5,
        health_limits: HealthLimits::default(),
        lost_limits: lost_limits(),
        outside: OutsideLimits::default(),
        return_height: meters(10.0),
    };
    Ok(Commander::new(
        Alignment::new(ins, AlignmentConfig::new(&ins.noise, biases))?,
        navigation_from as MakeNavigation,
        PathFollower::new(x500::path_laws(meters_per_second(5.0))?.line_of_sight),
        x500::geometric()?,
        MultirotorPilot::new(
            Multirotor::new(&x500::properties(), &x500::response())?,
            x500::manoeuvres(),
        )?,
        config,
    )?)
}

#[cfg(test)]
mod tests {
    use std::panic::panic_any;
    use std::thread;

    use super::panicked;

    #[test]
    fn the_error_of_a_thread_says_why_it_panicked() {
        let number = 7;
        let with_text = thread::spawn(|| panic!("no wind")).join().unwrap_err();
        assert_eq!(panicked(with_text).to_string(), "a thread has panicked: no wind");
        let with_number = thread::spawn(move || panic!("vehicle {number}")).join().unwrap_err();
        assert_eq!(panicked(with_number).to_string(), "a thread has panicked: vehicle 7");
        let without = thread::spawn(|| panic_any(5_u8)).join().unwrap_err();
        assert_eq!(panicked(without).to_string(), "a thread has panicked: no message");
    }
}
