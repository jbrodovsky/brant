//! Whole missions of a simulated Otter, a boat with two propellers, with the commander, the navigation and the sensors of an aircraft.

use brant_flight::orientate::vehicle::path::IntegralLineOfSight;
use brant_flight::strapdown::uom::si::{angle, length, velocity};
use brant_flight::{
    Armed, Commander, CommanderConfig, CommanderStatus, Failsafe, Manoeuvre, Mission, MissionItem, Mode,
    NavigationFrame, OutsideLimits, PathFollower, PidSteering, PropellerBoat, PropellerBoatPilot, PropellerSpeeds,
    Request, otter,
};
use strapdown::estimate::gaussian::Ekf;
use strapdown::nalgebra::{SVector, Vector2};
use strapdown::uom::si::f64::Angle;
use strapdown::{
    Alignment, AlignmentConfig, BiasSigmas, Ins, LatitudeLongitude, LinearVelocity, Micros, NavError, Ned, Plant,
    SensorEvent, SensorSample, SensorSource, StartState, Vec3,
};
use strapdown_physics::{
    Boat, BoatActuators, Earth, Environment, FlightDynamics, Seed, SensorSuite, Simulator, SimulatorConfig, Water,
    Waves, Wind,
};

use crate::flight::SAMPLE;
use crate::sensing::{
    InsWith, State, ekf, health_limits, ins_config, magnetic_field, meters, origin, plane, seconds, sensor_errors,
    start_sigmas,
};

type BoatCommander = Commander<
    InsWith<Ekf<State>>,
    IntegralLineOfSight<f64>,
    PidSteering,
    PropellerBoatPilot,
    fn(&StartState) -> Result<InsWith<Ekf<State>>, NavError>,
>;

/// What is true at one moment, and what the commander says about it.
struct Moment {
    time: f64,
    armed: Armed,
    /// North and east of the start, in metres.
    place: Vector2<f64>,
    /// Over the ground, in m/s.
    speed: f64,
    /// Where the nose points, in degrees.
    heading: f64,
    propellers: PropellerSpeeds,
}

/// A trip, and how it goes on.
struct Trip {
    boat: Simulator<Boat, 2>,
    commander: BoatCommander,
    /// Says which events never come.
    is_lost: fn(&SensorEvent) -> bool,
    moments: Vec<Moment>,
}

/// A lake that flows with this many m/s to the north and to the east, with waves of this height in metres.
fn water(current: [f64; 2], waves: f64, seed: u64) -> Water {
    let current: Vec3<Ned, LinearVelocity> =
        Vec3::north_east_down::<velocity::meter_per_second>(current[0], current[1], 0.0);
    let waves = (waves > 0.0).then(|| {
        let towards = Angle::new::<angle::degree>(60.0);
        Waves::new(origin(), towards, meters(waves), seconds(3.0), Seed::single(seed)).unwrap()
    });
    Water {
        current,
        waves,
        ..Water::fresh(origin().height())
    }
}

fn make_ekf(start: &StartState) -> Result<InsWith<Ekf<State>>, NavError> {
    Ins::new(ekf(start.mean(), &start.covariance()?), start.time, ins_config())
}

impl Trip {
    /// The boat waits for its mission with its nose to the north.
    fn new(items: &[MissionItem], water: Water, seed: u64) -> Self {
        let calm = Environment {
            earth: Earth::wgs84(),
            wind: Wind::Calm,
            magnetic_field: magnetic_field(),
        };
        let below = LatitudeLongitude {
            latitude: origin().latitude(),
            longitude: origin().longitude(),
        };
        let stopped = SVector::zeros();
        let otter = Boat::otter().unwrap();
        let dynamics = FlightDynamics::afloat(otter, calm, water, below, Angle::default(), stopped, Micros(0))
            .unwrap()
            .moored();
        let sensors = SensorSuite::new(sensor_errors(), Seed::single(seed)).unwrap();
        let boat = Simulator::new(dynamics, sensors, BoatActuators::default(), SimulatorConfig::default()).unwrap();
        let mut commander = commander();
        commander.load(Mission::new(items).unwrap()).unwrap();
        Self {
            boat,
            commander,
            is_lost: |_| false,
            moments: Vec::new(),
        }
    }

    /// Waits until the boat can be armed, arms it, and lets it loose.
    fn cast_off(&mut self) {
        for _ in 0..15_000 {
            let status = self.step();
            if self.commander.request(Request::Arm).is_ok() {
                self.boat.launch().unwrap();
                return;
            }
            let CommanderStatus::Disarmed(disarmed) = status else {
                panic!("it is armed")
            };
            assert!(self.boat.time() < Micros(59_000_000), "{:?}", disarmed.ready);
        }
        panic!("it was never ready");
    }

    /// Until the next sample, and the step that follows.
    fn step(&mut self) -> CommanderStatus {
        let now = Micros(self.boat.time().0.saturating_add(SAMPLE.0));
        self.boat.advance(now).unwrap();
        let mut events = Vec::new();
        while let Some(event) = self.boat.next().unwrap() {
            if !(self.is_lost)(&event) {
                events.push(event);
            }
        }
        let output = self.commander.step(now, &events, &mut |_| {});
        let PropellerSpeeds { left, right } = output.actuators;
        self.boat.command(&BoatActuators { left, right }).unwrap();
        if let CommanderStatus::Armed(armed) = output.status {
            let state = self.boat.state();
            let to_plane = plane().axes().inverse();
            let place = plane().to_local(&state.position).get::<length::meter>().xy();
            let velocity = (to_plane * state.velocity).get::<velocity::meter_per_second>().xy();
            let heading = (to_plane * state.attitude).roll_pitch_heading().heading;
            self.moments.push(Moment {
                time: now.as_seconds(),
                armed,
                place,
                speed: velocity.norm(),
                heading: heading.get::<angle::degree>(),
                propellers: output.actuators,
            });
        }
        output.status
    }

    /// Until this is so, or until it is disarmed.
    fn until(&mut self, is_so: impl Fn(&Moment) -> bool) {
        for _ in 0..300_000 {
            if matches!(self.step(), CommanderStatus::Disarmed(_)) || self.moments.last().is_some_and(&is_so) {
                return;
            }
        }
        panic!("it goes on and on");
    }

    fn finish(&mut self) {
        self.until(|_| false);
    }

    fn last(&self) -> &Moment {
        self.moments.last().unwrap()
    }

    fn modes(&self) -> Vec<Mode> {
        let mut modes: Vec<_> = self.moments.iter().map(|moment| moment.armed.stage.mode).collect();
        modes.dedup();
        modes
    }

    /// How close it came to a place, in metres.
    fn nearest(&self, north: f64, east: f64) -> f64 {
        let place = Vector2::new(north, east);
        let ways = self.moments.iter().map(|moment| (moment.place - place).norm());
        ways.fold(f64::INFINITY, f64::min)
    }

    /// While it held a place in its mission, without the first seconds.
    fn holds(&self, first: f64) -> Vec<&Moment> {
        let is_hold = |moment: &&Moment| matches!(moment.armed.stage.manoeuvre, Manoeuvre::Loiter { .. });
        let hold: Vec<_> = self.moments.iter().filter(is_hold).collect();
        let begin = hold.first().unwrap().time;
        hold.into_iter().filter(|moment| moment.time > begin + first).collect()
    }
}

fn commander() -> BoatCommander {
    let sigmas = start_sigmas();
    let biases = BiasSigmas {
        accel: sigmas.accel_bias,
        gyro: sigmas.gyro_bias,
        baro: sigmas.baro_bias,
        mag: sigmas.mag_bias,
    };
    let ins = ins_config();
    let config = CommanderConfig {
        frame: NavigationFrame::Geodetic,
        actuators_off: PropellerSpeeds::default(),
        samples_per_command: 5,
        health_limits: health_limits(),
        lost_limits: otter::lost(),
        return_height: meters(40.0),
        outside: OutsideLimits::default(),
    };
    let laws = otter::path_laws(otter::manoeuvres().line_speed).unwrap();
    let boat = PropellerBoat::new(&otter::properties()).unwrap();
    Commander::new(
        Alignment::new(ins, AlignmentConfig::new(&ins.noise, biases)).unwrap(),
        make_ekf as fn(&StartState) -> _,
        PathFollower::new(laws.integral_line_of_sight),
        otter::steering().unwrap(),
        PropellerBoatPilot::new(boat, otter::manoeuvres()).unwrap(),
        config,
    )
    .unwrap()
}

fn waypoint(north: f64, east: f64, height: f64) -> MissionItem {
    MissionItem::Waypoint {
        north: meters(north),
        east: meters(east),
        height: meters(height),
    }
}

/// One that an aircraft could fly as well, with its heights.
fn mission() -> [MissionItem; 6] {
    [
        MissionItem::TakeOff { height: meters(30.0) },
        waypoint(80.0, 0.0, 30.0),
        waypoint(80.0, 60.0, 60.0),
        MissionItem::Loiter {
            duration: seconds(90.0),
            radius: meters(50.0),
        },
        MissionItem::Return,
        MissionItem::Land,
    ]
}

/// In still water, against a current from each side, and in waves of 30 cm.
#[test]
fn a_boat_goes_to_a_place_stays_there_and_comes_back() {
    for (current, waves) in [
        ([0.0, 0.0], 0.0),
        ([0.5, 0.0], 0.0),
        ([-0.3, 0.4], 0.0),
        ([0.0, -0.5], 0.3),
    ] {
        let case = format!("a current of {current:?} m/s and waves of {waves} m");
        let mut trip = Trip::new(&mission(), water(current, waves, 1), 1);
        trip.cast_off();
        trip.finish();
        assert_eq!(
            trip.modes(),
            [Mode::TakeOff, Mode::Mission, Mode::Return, Mode::Land],
            "{case}"
        );
        assert!(
            trip.moments.iter().all(|moment| moment.armed.failsafe.is_none()),
            "{case}"
        );
        let corners = [trip.nearest(80.0, 0.0), trip.nearest(80.0, 60.0)];
        let held = trip.holds(30.0);
        let ways = held.iter().map(|now| (now.place - Vector2::new(80.0, 60.0)).norm());
        let farthest = ways.fold(0.0, f64::max);
        let fastest = held.iter().map(|now| now.speed).fold(0.0, f64::max);
        let end = trip.last().place.norm();
        println!(
            "{case}: {corners:.1?} m from the corners, {farthest:.1} m from its place at {fastest:.2} m/s, {end:.1} m \
             from the start after {:.0} s",
            trip.last().time
        );
        assert!(corners.iter().all(|way| *way < 4.0), "{case}");
        assert!(farthest < 8.0, "{case}");
        assert!(end < 8.0, "{case}");
    }
}

/// It can't push sideways, so that is the only way to stay without effort. It comes to its place with its nose to the east. A current
/// from behind doesn't turn it, and one from the side does.
#[test]
fn a_boat_that_holds_its_place_lies_along_the_current() {
    for (current, lies) in [([0.0, 0.5], 90.0), ([0.5, 0.0], 180.0), ([-0.5, 0.0], 0.0)] {
        let mut trip = Trip::new(&mission(), water(current, 0.0, 1), 2);
        trip.cast_off();
        trip.until(|now| now.armed.stage.mode == Mode::Return);
        for moment in trip.holds(60.0) {
            let off = (moment.heading - lies + 180.0).rem_euclid(360.0) - 180.0;
            assert!(
                off.abs() < 25.0,
                "{} degrees in a current of {current:?}",
                moment.heading
            );
        }
    }
}

fn is_gnss(event: &SensorEvent) -> bool {
    matches!(event.sample, SensorSample::Gnss(_))
}

/// An aircraft comes down then. The boat stops its propellers and drifts, until it knows its place again.
#[test]
fn a_lost_boat_stops_its_propellers_and_goes_on_when_it_knows_its_place_again() {
    let far = [mission()[0], waypoint(400.0, 0.0, 30.0), MissionItem::Land];
    let mut trip = Trip::new(&far, water([0.0, 0.3], 0.0, 1), 1);
    trip.cast_off();
    trip.until(|now| now.place.x > 20.0);
    trip.is_lost = is_gnss;
    trip.until(|now| now.armed.failsafe.is_some());
    assert!(matches!(trip.last().armed.failsafe, Some(Failsafe::NavigationLost(_))));
    let stopped = trip.last().time;
    trip.until(|now| now.time > stopped + 5.0);
    assert_eq!(trip.last().propellers, PropellerSpeeds::default());

    trip.is_lost = |_| false;
    trip.until(|now| now.armed.stage.mode == Mode::Mission);
    trip.finish();
    let end = (trip.last().place - Vector2::new(400.0, 0.0)).norm();
    assert!(end < 8.0, "{end} m");
}

#[test]
fn a_boat_that_stays_lost_is_disarmed_where_it_drifts() {
    let mut trip = Trip::new(&mission(), water([0.0, 0.3], 0.0, 1), 1);
    trip.cast_off();
    trip.until(|now| now.place.x > 20.0);
    trip.is_lost = is_gnss;
    trip.until(|now| now.armed.failsafe.is_some());
    let stopped = trip.last().time;
    trip.finish();
    let waited = trip.last().time - stopped;
    assert!((waited - 120.0).abs() < 0.1, "{waited} s");
}
