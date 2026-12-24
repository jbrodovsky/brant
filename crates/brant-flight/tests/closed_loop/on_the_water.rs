//! The boat that the docs of [`HeadingSpeed`] have as their example. It goes through the same
//! [`Autopilot::step`] as the aircraft, but needs a heading and a speed instead of an attitude and a thrust. The docs and
//! these tests share its file, so what people copy from there has sailed.
//!
//! No airframe of `strapdown-physics` floats. So it has a small simulation of its own here, and the autopilot gets the
//! true state.

use std::cell::Cell;
use std::f64::consts::{PI, TAU};
use std::rc::Rc;

use brant_flight::orientate::vehicle::path::LineOfSight;
use brant_flight::regulate::OutputLimits;
use brant_flight::regulate::pid::{Gains, Pid};
use brant_flight::{
    Autopilot, AutopilotConfig, CourseLaw, HeadingSpeed, Leg, Output, OutsideLimits, PathFollower, PathLaws,
    PidSteering, Turn, aerosonde,
};
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::f64::{Angle, AngularVelocity, Force, Time};
use strapdown::uom::si::{angle, angular_velocity, force, length, time, velocity};
use strapdown::{
    ImuIncrement, Micros, NavSolution, RollPitchHeading, Rot, SensorEvent, SensorSample, Vec3, earth_rate,
};
use strapdown_physics::BodyState;

use crate::boat::{Boat, Propellers};
use crate::flight::{SAMPLE, assert_healthy, cross_track, point, rms};
use crate::own_estimators::{Truth, solution_of};
use crate::sensing::{meters, meters_per_second, plane};

/// In kg, with the water that it pushes along.
const MASS: f64 = 60.0;
/// About the vertical axis, in kg m^2, also with the water.
const INERTIA: f64 = 20.0;
/// In N for each m/s of water from ahead, and from the side.
const DRAG: [f64; 2] = [20.0, 200.0];
/// In N m for each rad/s.
const TURN_DRAG: f64 = 20.0;
/// From the middle to each propeller, in metres.
const ARM: f64 = 0.5;
/// Of each propeller, in N.
const MAX_PUSH: f64 = 60.0;

/// Over the ground, in m/s.
const SPEED: f64 = 2.0;
/// In metres.
const CROSS_TRACK_LIMIT: f64 = 0.25;

/// The boat on the water, seen from above. All vectors are to the north and to the east, in SI units.
struct World {
    time: Micros,
    position: Vector2<f64>,
    velocity: Vector2<f64>,
    heading: f64,
    heading_rate: f64,
    current: Vector2<f64>,
}

impl World {
    /// At rest on the water, with its nose to the north.
    fn drifting(current: [f64; 2]) -> Self {
        let current = Vector2::from(current);
        Self {
            time: Micros(0),
            position: Vector2::zeros(),
            velocity: current,
            heading: 0.0,
            heading_rate: 0.0,
            current,
        }
    }

    fn ahead(&self) -> Vector2<f64> {
        Vector2::new(self.heading.cos(), self.heading.sin())
    }

    /// Lets the propellers push until the next sample of the IMU.
    fn advance(&mut self, propellers: &Propellers) {
        let [left, right] = [propellers.left, propellers.right].map(|push| push.get::<force::newton>());
        assert!(left.abs().max(right.abs()) <= MAX_PUSH, "{propellers:?}");
        let elapsed = SAMPLE.as_seconds();
        let ahead = self.ahead();
        let to_the_right = Vector2::new(-ahead.y, ahead.x);
        let through_the_water = self.velocity - self.current;
        let push = left + right - DRAG[0] * through_the_water.dot(&ahead);
        let side_push = -DRAG[1] * through_the_water.dot(&to_the_right);

        self.velocity += (ahead * push + to_the_right * side_push) * (elapsed / MASS);
        self.position += self.velocity * elapsed;
        self.heading_rate += ((left - right) * ARM - TURN_DRAG * self.heading_rate) / INERTIA * elapsed;
        self.heading += self.heading_rate * elapsed;
        self.time = Micros(self.time.0.saturating_add(SAMPLE.0));
    }

    fn state(&self) -> BodyState {
        let plane = plane();
        let attitude = Rot::from_roll_pitch_heading(RollPitchHeading {
            heading: Angle::new::<angle::radian>(self.heading),
            ..RollPitchHeading::default()
        });
        let attitude = plane.axes() * attitude;
        let position = Vec3::north_east_down::<length::meter>(self.position.x, self.position.y, 0.0);
        let velocity = Vec3::north_east_down::<velocity::meter_per_second>(self.velocity.x, self.velocity.y, 0.0);
        let turning = Vec3::forward_right_down::<angular_velocity::radian_per_second>(0.0, 0.0, self.heading_rate);
        BodyState {
            position: plane.to_ecef(&position),
            velocity: plane.axes() * velocity,
            attitude,
            rate: turning + attitude.inverse() * earth_rate(),
        }
    }

    fn solution(&self) -> NavSolution {
        solution_of(self.time, &self.state())
    }

    /// What the IMU says of the last step. Nothing here uses its accelerometer.
    fn imu_sample(&self) -> SensorEvent {
        SensorEvent {
            measured_at: self.time,
            available_at: self.time,
            sample: SensorSample::Imu(ImuIncrement {
                angle: self.state().rate * SAMPLE.as_time(),
                velocity: Vec3::zeros(),
                interval: SAMPLE,
            }),
        }
    }
}

/// The boat on its way, with its autopilot.
struct Trip<L> {
    world: World,
    truth: Rc<Cell<NavSolution>>,
    autopilot: Autopilot<Truth, L, PidSteering, Boat>,
    actuators: Propellers,
}

impl<L: CourseLaw> Trip<L> {
    fn new(law: L, current: [f64; 2]) -> Self {
        let world = World::drifting(current);
        let truth = Rc::new(Cell::new(world.solution()));
        let stopped = Propellers {
            left: Force::default(),
            right: Force::default(),
        };
        let config = AutopilotConfig {
            plane: plane(),
            start_actuators: stopped,
            samples_per_command: 5,
            outside: OutsideLimits::default(),
        };
        let boat = Boat {
            arm: meters(ARM),
            max_push: Force::new::<force::newton>(MAX_PUSH),
        };
        let estimator = Truth(Rc::clone(&truth));
        let autopilot = Autopilot::new(estimator, PathFollower::new(law), steering(), boat, config).unwrap();
        Self {
            world,
            truth,
            autopilot,
            actuators: stopped,
        }
    }

    /// Until the next sample of the IMU, and the step that follows.
    fn step(&mut self) -> Output<Propellers> {
        self.world.advance(&self.actuators);
        self.truth.set(self.world.solution());
        let sample = self.world.imu_sample();
        let output = self.autopilot.step(self.world.time, &[sample], &mut |_| {});
        assert_healthy(&output.status);
        self.actuators = output.actuators;
        output
    }

    fn run(&mut self, seconds: u32) {
        let end = Micros(self.world.time.0.saturating_add(u64::from(seconds) * 1_000_000));
        while self.world.time < end {
            self.step();
        }
    }

    /// Goes along `leg` to its end, and gives how far the boat was from it after each step, in metres.
    fn follow(&mut self, leg: &Leg) -> Vec<f64> {
        self.autopilot.follow(*leg, meters_per_second(SPEED)).unwrap();
        let mut from_leg = Vec::new();
        loop {
            let output = self.step();
            from_leg.push(cross_track(leg, &self.world.position.push(0.0)));
            let remaining = output.status.setpoint.and_then(|setpoint| setpoint.remaining);
            if remaining.is_some_and(|way| way <= meters(0.0)) {
                return from_leg;
            }
            assert!(from_leg.len() < 100_000, "it doesn't end within 400 s");
        }
    }
}

/// Fits the boat: its turn follows within about 0.3 s, and its heading within 1.5 s.
fn steering() -> PidSteering {
    let controller = |proportional, integral, limit| {
        let gains = Gains::parallel(proportional, integral, 0.0).unwrap();
        Pid::new(gains, OutputLimits::symmetric(limit).unwrap())
    };
    PidSteering::new(
        Time::new::<time::second>(1.5),
        AngularVelocity::new::<angular_velocity::degree_per_second>(40.0),
        controller(60.0, 40.0, 2.0 * MAX_PUSH * ARM),
        controller(60.0, 20.0, 2.0 * MAX_PUSH),
    )
    .unwrap()
}

/// The path laws of the Aerosonde aim as many seconds ahead as is right for the boat too.
fn path_laws() -> PathLaws {
    aerosonde::path_laws(meters_per_second(SPEED)).unwrap()
}

/// A boat that is only told to hold a heading and a speed. It never follows a path.
fn holding(current: [f64; 2]) -> Trip<LineOfSight<f64>> {
    Trip::new(path_laws().line_of_sight, current)
}

fn command(heading: f64, speed: f64) -> HeadingSpeed {
    HeadingSpeed {
        heading: Angle::new::<angle::degree>(heading),
        rate: AngularVelocity::default(),
        speed: meters_per_second(speed),
    }
}

#[track_caller]
fn check_heading_and_speed(world: &World, heading: f64, speed: f64) {
    let off = (world.heading - heading.to_radians() + PI).rem_euclid(TAU) - PI;
    let ahead = world.velocity.dot(&world.ahead());
    assert!(off.to_degrees().abs() < 0.5, "{} degrees off", off.to_degrees());
    assert!((ahead - speed).abs() < 0.02, "{ahead} m/s and not {speed}");
}

/// Also backwards, and also more than half a turn away.
#[test]
fn a_boat_holds_a_heading_and_a_speed() {
    for current in [[0.0, 0.0], [0.3, 0.5]] {
        let mut trip = holding(current);
        for (heading, speed) in [(90.0, 2.0), (-100.0, 1.0), (30.0, -0.5), (30.0, 0.0)] {
            trip.autopilot.command(command(heading, speed));
            trip.run(40);
            check_heading_and_speed(&trip.world, heading, speed);
        }
    }
}

/// Its propellers can push it to 6 m/s. An integral that ran on in the meantime would push it on for long after that.
#[test]
fn a_speed_that_it_cannot_reach_does_not_wind_up_the_steering() {
    let mut trip = holding([0.0, 0.0]);
    trip.autopilot.command(command(0.0, 20.0));
    trip.run(60);
    let fastest = trip.world.velocity.x;
    assert!((fastest - 2.0 * MAX_PUSH / DRAG[0]).abs() < 0.1, "{fastest} m/s");
    trip.autopilot.command(command(0.0, 2.0));
    trip.run(20);
    check_heading_and_speed(&trip.world, 0.0, 2.0);
}

/// Nothing says how the boat moves while no sample comes. It keeps its thrust, and both propellers push alike.
#[test]
fn a_boat_whose_imu_falls_silent_keeps_its_thrust_and_is_not_turned() {
    let mut trip = holding([0.0, 0.0]);
    trip.autopilot.command(command(120.0, 2.0));
    trip.run(1);
    let Propellers { left, right } = trip.actuators;
    assert!(left > right, "it isn't turning: {:?}", trip.actuators);
    let later = Micros(trip.world.time.0.saturating_add(SAMPLE.0));
    let output = trip.autopilot.step(later, &[], &mut |_| {});
    assert!(output.status.state.is_some());
    let coasting = output.actuators;
    let off = |a: Force, b: Force| (a - b).abs().get::<force::newton>();
    assert!(off(coasting.left, coasting.right) < 1e-9, "{coasting:?}");
    assert!(coasting.left > Force::default(), "{coasting:?}");
}

/// Goes along a line to the north, from 5 m to its left, and at its end once round an orbit to the right.
fn check_path(name: &str, law: impl CourseLaw, current: [f64; 2]) {
    let mut trip = Trip::new(law, current);
    trip.world.position.y = -5.0;
    let line = Leg::Line {
        from: point(0.0, 0.0, 200.0),
        to: point(150.0, 0.0, 200.0),
    };
    let orbit = Leg::Orbit {
        center: point(150.0, 25.0, 200.0),
        radius: meters(25.0),
        direction: Turn::Right,
        turns: Some(1.0),
    };
    for (leg_name, leg, settled) in [("line", line, 5_000), ("orbit", orbit, 0)] {
        let from_leg = trip.follow(&leg);
        let from_leg = rms(from_leg[settled..].iter().copied());
        println!("{name}, {leg_name}, current {current:?}: {from_leg:.2} m from the leg");
        assert!(
            from_leg < CROSS_TRACK_LIMIT,
            "{name}, {leg_name}, current {current:?}: {from_leg} m"
        );
    }
}

/// The current has a quarter of its speed, and comes from the side on the line.
#[test]
fn a_boat_stays_on_its_legs_with_each_path_law() {
    for current in [[0.0, 0.0], [0.0, 0.25 * SPEED]] {
        let PathLaws {
            line_of_sight,
            integral_line_of_sight,
            vector_field,
            pure_pursuit,
        } = path_laws();
        check_path("LineOfSight", line_of_sight, current);
        check_path("IntegralLineOfSight", integral_line_of_sight, current);
        check_path("VectorField", vector_field, current);
        check_path("PurePursuit", pure_pursuit, current);
    }
}
