//! An x500 that holds its attitude with a block diagram of one's own, in the place of the one in the autopilot.

use std::cell::RefCell;
use std::fs;
use std::io::{Write, stdout};

use brant_blocks::control::Inhibited;
use brant_blocks::{Atomic, Block, diagram};
use brant_examples::figure::{Color, Corner, Figure};
use brant_examples::setup::meters_per_second;
use brant_examples::x500::{SAMPLE, hovering, navigation, plane, point, position};
use brant_examples::{ExampleResult, wants_figure};
use brant_flight::orientate::vehicle::path::LineOfSight;
use brant_flight::regulate::geometric::{AttitudeReference, AttitudeState, attitude_error};
use brant_flight::regulate::limits::Saturation;
use brant_flight::regulate::pid::{Gains, Pid};
use brant_flight::regulate::{ControlError, Controller};
use brant_flight::{
    AttitudeLaw, Autopilot, AutopilotConfig, FixedWing, Leg, Multirotor, OutsideLimits, PathFollower, PidAttitude,
    torque_limits, x500,
};
use strapdown::nalgebra::Vector3;
use strapdown::uom::si::length;
use strapdown::{Body, Micros, Plant, SensorSource, TorqueVector, Vec3};

const DURATION: Micros = Micros(20_000_000);
const SEED: u64 = 1;

diagram! {
    /// From a wanted attitude to a torque: one PID for the rate about each body axis.
    #[derive(Debug, Clone)]
    pub struct AttitudeLoops {
        input wanted: AttitudeReference<f64>;
        input now: AttitudeState<f64>;
        /// The torque in N m that the rotors couldn't give in the step before.
        input missing: Vector3<f64>;
        /// In N m.
        output torque: Vector3<f64>;

        /// In s.
        constant time_constant: f64 = 0.5 / 3.0;

        function rate: rate_back(wanted: AttitudeReference<f64>, now: AttitudeState<f64>, time: f64) -> Vector3<f64>;
        function roll_limit: beyond(missing: f64) -> Saturation;
        function pitch_limit: beyond(missing: f64) -> Saturation;
        function yaw_limit: beyond(missing: f64) -> Saturation;
        block roll: Inhibited<Pid<f64>>;
        block pitch: Inhibited<Pid<f64>>;
        block yaw: Inhibited<Pid<f64>>;
        function axes: Vector3::new(roll: f64, pitch: f64, yaw: f64) -> Vector3<f64>;

        wire wanted -> rate.wanted;
        wire now -> rate.now;
        wire time_constant -> rate.time;

        wire rate.x -> roll.setpoint;
        wire rate.y -> pitch.setpoint;
        wire rate.z -> yaw.setpoint;
        wire now.angular_velocity.x -> roll.measurement;
        wire now.angular_velocity.y -> pitch.measurement;
        wire now.angular_velocity.z -> yaw.measurement;
        wire missing.x -> roll_limit -> roll.saturation;
        wire missing.y -> pitch_limit -> pitch.saturation;
        wire missing.z -> yaw_limit -> yaw.saturation;

        wire roll -> axes.roll;
        wire pitch -> axes.pitch;
        wire yaw -> axes.yaw;
        wire axes -> torque;
    }
}

/// How fast the vehicle should turn, in rad/s along its own axes, to be in the wanted attitude after about this time.
fn rate_back(wanted: AttitudeReference<f64>, now: AttitudeState<f64>, time: f64) -> Vector3<f64> {
    let error = attitude_error(&wanted.attitude, &now.attitude);
    let turning = now.attitude.inverse() * (wanted.attitude * wanted.angular_velocity);
    turning - error / time
}

fn beyond(missing: f64) -> Saturation {
    Saturation::from_commands(missing, 0.0)
}

// --8<-- [start:law]
/// The diagram as an attitude law of the autopilot.
struct DiagramLaw<'a> {
    loops: Atomic<AttitudeLoops>,
    missing: Vector3<f64>,
    log: &'a RefCell<Vec<AttitudeLoopsSignals>>,
}

impl Controller for DiagramLaw<'_> {
    type Scalar = f64;
    type Setpoint = AttitudeReference<f64>;
    type Measurement = AttitudeState<f64>;
    type Output = Vector3<f64>;

    fn update(
        &mut self,
        wanted: &AttitudeReference<f64>,
        now: &AttitudeState<f64>,
        time_step: f64,
    ) -> Result<Vector3<f64>, ControlError> {
        let input = AttitudeLoopsInput {
            wanted: *wanted,
            now: *now,
            missing: self.missing,
        };
        let step = self.loops.step_with(|loops| loops.step_with_signals(input, time_step));
        let (torque, signals) = step.map_err(|error| match error {
            AttitudeLoopsError::Roll(error) | AttitudeLoopsError::Pitch(error) | AttitudeLoopsError::Yaw(error) => {
                error
            }
            AttitudeLoopsError::TimeStep => ControlError::InvalidParameter,
        })?;
        self.log.borrow_mut().push(signals);
        Ok(torque)
    }

    fn reset(&mut self) {
        self.loops.reset();
        self.missing = Vector3::zeros();
    }
}

impl AttitudeLaw for DiagramLaw<'_> {
    fn hold_integrals(&mut self, missing: &Vec3<Body, TorqueVector>) {
        self.missing = *missing.si();
    }
}
// --8<-- [end:law]

/// The diagram with the gains of [`x500::pid`].
fn loops() -> Result<AttitudeLoops, Box<dyn std::error::Error>> {
    let gains = Gains::parallel(0.5, 0.5, 0.0)?;
    let [roll, pitch, yaw] = torque_limits(x500::spare_torque())?.map(|limits| Inhibited(Pid::new(gains, limits)));
    Ok(AttitudeLoops::new(AttitudeLoopsBlocks { roll, pitch, yaw }))
}

/// Flies north from 20 m beside the line. Returns the rotor speeds of each step, and the way in metres.
fn fly(law: impl AttitudeLaw) -> Result<Flight, Box<dyn std::error::Error>> {
    let mut world = hovering(SEED)?;
    let config = AutopilotConfig {
        plane: plane()?,
        start_actuators: [x500::hover_speed(); 4],
        samples_per_command: 5,
        outside: OutsideLimits::default(),
    };
    let speed = meters_per_second(5.0);
    // --8<-- [start:swap]
    let mut autopilot = Autopilot::new(
        navigation(&world)?,
        PathFollower::new(x500::path_laws(speed)?.line_of_sight),
        law,
        Multirotor::new(&x500::properties(), &x500::response())?,
        config,
    )?;
    // --8<-- [end:swap]
    let line = Leg::Line {
        from: point(0.0, 20.0, 150.0),
        to: point(400.0, 20.0, 150.0),
    };
    autopilot.follow(line, speed)?;
    let mut flight = Flight::default();
    while world.time() < DURATION {
        let mut events = Vec::new();
        while let Some(event) = world.next()? {
            events.push(event);
        }
        let output = autopilot.step(world.time(), &events, &mut |_report| {});
        flight.rotors.push(output.actuators.map(|speed| speed.value.to_bits()));
        world.command(&output.actuators)?;
        world.advance(Micros(world.time().0.saturating_add(SAMPLE.0)))?;
    }
    flight.beside = position(&world)?.east.get::<length::meter>() - 20.0;
    Ok(flight)
}

/// What came of a flight.
#[derive(Default)]
struct Flight {
    /// The bits of the rotor speeds.
    rotors: Vec<[u64; 4]>,
    /// The distance from the line at the end, in metres.
    beside: f64,
}

fn main() -> ExampleResult {
    let log = RefCell::new(Vec::new());
    let diagram = fly(DiagramLaw {
        loops: Atomic(loops()?),
        missing: Vector3::zeros(),
        log: &log,
    })?;
    let built_in = fly(x500::pid()?)?;
    let steps = diagram.rotors.len();
    let same = diagram
        .rotors
        .iter()
        .zip(&built_in.rotors)
        .filter(|(one, other)| one == other);
    let same = same.count();

    let mut out = stdout().lock();
    writeln!(out, "steps with the same bits for all four rotors: {same} of {steps}")?;
    writeln!(out, "distance from the line after 20 s: {:.2} m", diagram.beside.abs())?;
    if same != steps || steps != built_in.rotors.len() {
        return Err("the diagram and the built-in controller differ".into());
    }

    if wants_figure() {
        let log = log.borrow();
        let time = |step: usize| Micros(SAMPLE.0.saturating_mul(u64::try_from(step).unwrap_or_default()));
        let roll = |of: fn(&AttitudeLoopsSignals) -> f64| {
            let first = log.iter().take(1_250).enumerate();
            first
                .map(|(step, signals)| (time(step).as_seconds(), of(signals)))
                .collect::<Vec<_>>()
        };
        let figure = Figure::new("time (s)", "roll rate (rad/s)")
            .legend(Corner::UpperRight)
            .line("rate.x", Color::Orange, roll(|signals| signals.rate.x))
            .line(
                "now.angular_velocity.x",
                Color::Blue,
                roll(|signals| signals.now.angular_velocity.x),
            );
        let path = figure.save("attitude_diagram")?;
        writeln!(out, "wrote {}", path.display())?;
        fs::write(path.with_file_name("pid_attitude.mmd"), PidAttitude::DIAGRAM)?;
        fs::write(path.with_file_name("multirotor.mmd"), Multirotor::DIAGRAM)?;
        fs::write(path.with_file_name("fixed_wing.mmd"), FixedWing::DIAGRAM)?;
        fs::write(
            path.with_file_name("path_follower.mmd"),
            PathFollower::<LineOfSight<f64>>::DIAGRAM,
        )?;
    }
    Ok(())
}
