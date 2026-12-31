//! Flights with PX4, which runs as a program of its own.
//!
//! PX4 can fly a vehicle in another program's simulation: it takes the measurements as MAVLink messages over TCP, and
//! answers each sample of the IMU with what its motors should do. Its clock is that of the simulation. Here, that is the
//! simulator of `brant fly`, with the same vehicle, wind, sensor errors and seed.
//!
//! A second connection, over UDP, stands for the ground station. It brings the mission, arms the vehicle, and listens to
//! where PX4 believes that it is.
//!
//! **Nothing of PX4 is in this crate.** Whoever wants to compare builds PX4 from its own source; the README says how.

mod cadence;
mod companion;
mod frames;
mod ground_link;
mod process;
mod settings;
mod simulator_link;

use std::path::{Path, PathBuf};
use std::time::Duration;

use brant_cli::config::{FlightConfig, FlightSource, MissionConfig};
use brant_cli::fly::{self, ImuFailures};
use strapdown::nalgebra::Vector3;
use strapdown::{Geodetic, Micros, NavError, Plant, SensorEvent, SensorSample, SensorSource};
use strapdown_physics::{Multirotor, Simulator};

pub use companion::{Aboard, Believed, Companion};
pub use settings::{Setting, settings};

use crate::CompareError;
use crate::degradation::Degradation;
use crate::flight::{Contact, Contender, EstimateError, Flight, Frame, TruePoint};
use companion::Alone;
use ground_link::{GroundLink, Stage};
use process::Process;
use simulator_link::SimulatorLink;

/// The time from one sample of the IMU to the next. `brant fly` has the same.
const SAMPLE: Micros = Micros(4_000);
/// How long PX4 may take until it is armed.
const LONGEST_WAIT: Micros = Micros(180_000_000);
/// A mission may take this long, in all.
const LONGEST_FLIGHT: Micros = Micros(900_000_000);
/// The vehicle has flown once it was so high, in metres. A contact with the ground counts after that.
const HAS_FLOWN: f64 = 2.0;
/// A vehicle that has touched the ground and tilts by more than this, in radians, lies on its side. PX4 limits its tilt to 45°.
const TIPPED_OVER: f64 = 60.0 * std::f64::consts::PI / 180.0;

/// Where PX4 is, and which of its programs this is.
#[derive(Clone, Debug)]
pub struct Px4 {
    /// The folder of its build, `build/px4_sitl_default`.
    pub build: PathBuf,
    /// Several can run at once if each has another number, from 0 to 9. It decides about the ports.
    pub instance: u8,
}

impl Px4 {
    /// Flies `mission` in the world of `config` with this `seed`. What PX4 writes goes into `folder`.
    /// The sensors are lost as `degradation` says; what is worse from the start is already in the config.
    ///
    /// # Errors
    ///
    /// Returns a [`CompareError`] if the config or the mission can't be used, or if PX4 doesn't start, doesn't connect or
    /// stops. A flight that ends badly is no error.
    pub fn fly(
        &self,
        config: &FlightConfig,
        mission: &MissionConfig,
        degradation: &Degradation,
        seed: u64,
        folder: &Path,
    ) -> Result<Flight, CompareError> {
        self.fly_with(&mut Alone, config, mission, degradation, seed, folder)
    }

    /// As [`fly`](Self::fly), with a `companion` on board.
    ///
    /// # Errors
    ///
    /// The same as [`fly`](Self::fly), and those of the companion.
    pub fn fly_with(
        &self,
        companion: &mut dyn Companion,
        config: &FlightConfig,
        mission: &MissionConfig,
        degradation: &Degradation,
        seed: u64,
        folder: &Path,
    ) -> Result<Flight, CompareError> {
        let mut config = config.clone();
        if let FlightSource::Simulator { seed: config_seed, .. } = &mut config.source {
            *config_seed = seed;
        }
        let world = fly::multirotor_on_the_ground(&config)?;
        let frame = Frame::new(Geodetic::from_ecef(&world.state().position)?);
        let listener = SimulatorLink::listen(self.instance)?;
        let ground = GroundLink::open(self.instance, mission)?;
        let mut settings = settings(&config);
        settings.extend(companion.settings());
        let mut process = Process::start(self, &settings, folder)?;
        let simulator = listener.accept(&mut process)?;
        Px4Flight {
            companion,
            world,
            frame,
            process,
            simulator,
            ground,
            degradation: *degradation,
            lift_off: None,
            imu_failures: ImuFailures::new(&config)?,
            config,
            has_flown: false,
            flight: Flight {
                contender: Contender::Px4,
                seed,
                truth: Vec::new(),
                estimates: Vec::new(),
                contact: None,
                problems: Vec::new(),
                warnings: Vec::new(),
            },
        }
        .fly()
    }
}

/// A flight that is under way.
struct Px4Flight<'a> {
    companion: &'a mut dyn Companion,
    world: Simulator<Multirotor, 4>,
    frame: Frame,
    process: Process,
    simulator: SimulatorLink,
    ground: GroundLink,
    degradation: Degradation,
    /// What it flies in, for the failures that begin some time after the lift-off.
    config: FlightConfig,
    /// When it left the ground.
    lift_off: Option<Micros>,
    imu_failures: ImuFailures,
    has_flown: bool,
    flight: Flight,
}

impl Px4Flight<'_> {
    fn fly(mut self) -> Result<Flight, CompareError> {
        let mut armed_at = None;
        loop {
            self.step()?;
            let now = self.world.time();
            if self.has_tipped_over() {
                self.flight.problems.push("it tipped over on the ground".to_owned());
                break;
            }
            match self.ground.stage() {
                Stage::OnTheGround if now >= LONGEST_WAIT => {
                    self.flight
                        .problems
                        .push("it wasn't ready to fly after 180 s".to_owned());
                    break;
                }
                Stage::OnTheGround => {}
                Stage::Armed => {
                    let armed_at = *armed_at.get_or_insert(now);
                    if now.since(armed_at) >= Some(LONGEST_FLIGHT) {
                        self.flight.problems.push("it was still flying after 900 s".to_owned());
                        break;
                    }
                }
                Stage::Disarmed => break,
            }
        }
        let (problems, warnings) = self.ground.take_faults();
        self.flight.problems.extend(problems);
        self.flight.warnings.extend(warnings);
        // What was before it was armed is no part of the flight, and Brant's log doesn't have it either.
        let armed_at = armed_at.unwrap_or_default();
        self.flight.truth.retain(|point| point.time >= armed_at);
        self.flight.estimates.retain(|error| error.time >= armed_at);
        Ok(self.flight)
    }

    /// Simulates until the next sample of the IMU, and lets PX4 answer it.
    fn step(&mut self) -> Result<(), CompareError> {
        let now = Micros(self.world.time().0.saturating_add(SAMPLE.0));
        self.world.advance(now)?;
        let point = self.frame.true_point(now, self.world.state())?;
        self.flight.truth.push(point);
        self.note_contact(&point);
        if self.lift_off.is_none() && point.has_lifted_off() {
            self.lift_off = Some(now);
            self.degradation.lose(&mut self.config, now);
            self.imu_failures = ImuFailures::new(&self.config)?;
        }
        let mut events = Vec::new();
        for event in events_up_to_sample(&mut self.world)? {
            let is_lost = |lift_off| self.degradation.withholds(&event, lift_off);
            if !self.lift_off.is_some_and(is_lost)
                && let Some(event) = self.imu_failures.change(event)
            {
                if let Some(passed) = self.companion.pass_on(&event) {
                    self.simulator.send(&passed)?;
                }
                events.push(event);
            }
        }
        self.simulator.send_imus(now)?;
        let rotors = self.simulator.rotors(now, &mut self.process)?;
        self.world.command(&rotors)?;
        let believed = self.ground.exchange(now)?;
        for believed in &believed {
            self.add_estimate(believed)?;
        }
        let messages = self.companion.step(&Aboard {
            time: now,
            events: &events,
            truth: self.world.state(),
            believed: &believed,
        })?;
        for message in &messages {
            self.ground.say(message)?;
        }
        Ok(())
    }

    fn note_contact(&mut self, point: &TruePoint) {
        self.has_flown |= point.place.z > HAS_FLOWN;
        let Some(touchdown) = self.world.take_touchdown() else {
            return;
        };
        if self.has_flown && self.flight.contact.is_none() {
            let velocity = self.frame.velocity(&touchdown.state.velocity);
            self.flight.contact = Some(Contact {
                time: touchdown.time,
                sink_rate: velocity.z,
            });
        }
    }

    /// Whether it lies on its side after a landing. The flight ends there. PX4 may go on with its mission, and in the simulation,
    /// where propellers don't break, it would slide over the ground.
    fn has_tipped_over(&self) -> bool {
        self.flight.contact.is_some() && self.frame.tilt(self.world.state()) > TIPPED_OVER
    }

    /// Compares what PX4 believed with what was true then.
    fn add_estimate(&mut self, believed: &Believed) -> Result<(), CompareError> {
        let truth = &self.flight.truth;
        let index = truth.partition_point(|point| point.time < believed.time);
        let Some(true_point) = truth.get(index).filter(|point| point.time == believed.time) else {
            return Ok(());
        };
        let place = self.frame.place(&believed.position.to_ecef())?;
        let off = place - true_point.place;
        self.flight.estimates.push(EstimateError {
            time: believed.time,
            position: Vector3::new(off.x, off.y, -off.z),
            position_deviation: believed.position_deviation,
            velocity: believed.velocity - true_point.velocity,
            velocity_deviation: believed.velocity_deviation,
        });
        Ok(())
    }
}

/// The events that are available, up to the next sample of the IMU.
fn events_up_to_sample(world: &mut Simulator<Multirotor, 4>) -> Result<Vec<SensorEvent>, NavError> {
    let mut events = Vec::new();
    while let Some(event) = world.next()? {
        events.push(event);
        if matches!(event.sample, SensorSample::Imu(_)) {
            break;
        }
    }
    Ok(events)
}

/// How long a program that should answer at once may take.
const PATIENCE: Duration = Duration::from_secs(10);
