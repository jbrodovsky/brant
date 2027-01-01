//! Trips on which a person at a ground station steers the vehicle with a joystick, over MAVLink and in real sockets.

use std::path::Path;

use brant::mavlink::mavlink::dialects::common::{MavCmd, MavFrame};
use strapdown::uom::si::velocity::meter_per_second;

use super::*;
use crate::config::{FlightConfig, FlightSource, SailConfig};
use crate::fly::made_up::scratch;
use crate::fly::mission_setup;
use crate::fly::vehicle::X500;
use crate::person::{Person, stay};

/// Where the vehicle truly was, on the plane of its start, and how fast it went.
#[derive(Clone, Copy, Debug, Default)]
struct Seen {
    north: f64,
    east: f64,
    up: f64,
    speed: f64,
}

impl Seen {
    fn from(&self, other: &Self) -> f64 {
        (self.north - other.north).hypot(self.east - other.east)
    }
}

/// A person flies this vehicle.
struct Trip<V: MissionVehicle> {
    flight: MissionFlight<V>,
    person: Person,
    status: CommanderStatus,
}

impl<V: MissionVehicle> Trip<V> {
    fn new(setup: Setup<'_, V>, orders: Orders<'_>, person: Person) -> Self {
        let mut flight = MissionFlight::<V>::prepare(setup, orders).unwrap();
        let status = flight.step().unwrap();
        Self { flight, person, status }
    }

    /// Goes on for this time. The person does something ten times a second.
    fn go_on(&mut self, seconds: f64, does: impl Fn(&Person)) -> Seen {
        let end = self
            .flight
            .world
            .time()
            .0
            .saturating_add(Micros::from_seconds(seconds).unwrap().0);
        while self.flight.world.time().0 < end {
            if self.flight.world.time().0.is_multiple_of(100_000) {
                does(&self.person);
            }
            self.status = self.flight.step().unwrap();
            self.person.answer();
        }
        self.seen()
    }

    fn seen(&self) -> Seen {
        let state = self.flight.world.state();
        let place = *self.flight.plane.to_local(&state.position).si();
        Seen {
            north: place.x,
            east: place.y,
            up: -place.z,
            speed: state.velocity.norm().get::<meter_per_second>(),
        }
    }

    /// Has it armed, and waits until it holds.
    fn arm_and_hold(&mut self) {
        for _ in 0..1_200 {
            if self.mode().is_some() {
                break;
            }
            let is_accepted = self.person.is_accepted;
            self.go_on(0.1, |person| {
                if is_accepted {
                    person.command(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, 1.0);
                }
            });
        }
        assert!(self.mode().is_some(), "{:?}", self.person.texts);
        self.flight.begin_log().unwrap();
        for _ in 0..300 {
            if self.mode() == Some(Mode::Hold) {
                return;
            }
            let is_there = self.mode() == Some(Mode::Mission);
            self.go_on(0.1, |person| {
                if is_there {
                    person.command(MavCmd::MAV_CMD_DO_PAUSE_CONTINUE, 0.0);
                }
            });
        }
        panic!("{:?} {:?}", self.status, self.person.texts);
    }

    fn mode(&self) -> Option<Mode> {
        match &self.status {
            CommanderStatus::Armed(armed) => Some(armed.stage.mode),
            CommanderStatus::Disarmed(_) => None,
        }
    }

    /// The vehicle comes back to its start and is disarmed there.
    fn come_back(&mut self) {
        self.go_on(0.1, |person| person.command(MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH, 0.0));
        for _ in 0..3_000 {
            if self.mode().is_none() {
                return;
            }
            self.go_on(0.1, |_| {});
        }
        panic!("{:?} {:?}", self.status, self.person.texts);
    }
}

#[test]
fn a_joystick_flies_a_multirotor_and_a_lost_link_stops_it() {
    let example = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/qgroundcontrol.toml");
    let mut config = FlightConfig::read(&example).unwrap();
    config.output.folder = scratch("by_hand");
    let items = stay(MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT);
    let (person, mavlink) = Person::new(items, config.mavlink.as_ref().unwrap());
    let source = crate::fly::world::simulator_source(&config.source).unwrap();
    let setup = mission_setup::<X500>(&config, &source, Sources::All).unwrap();
    let mut trip = Trip::new(setup, Orders::GroundStation(&mavlink, VehicleKind::Multirotor), person);
    trip.arm_and_hold();
    let start = trip.go_on(5.0, |person| person.hold_sticks([0, 0, 500, 0]));

    let forward = trip.go_on(8.0, |person| person.hold_sticks([1_000, 0, 500, 0]));
    assert!(forward.speed > 3.0, "{forward:?}");
    assert!((forward.up - start.up).abs() < 2.0, "{start:?} {forward:?}");
    let climbing = trip.go_on(5.0, |person| person.hold_sticks([0, 0, 1_000, 0]));
    assert!(climbing.up > start.up + 5.0, "{start:?} {climbing:?}");

    // Now the link is lost while the stick is all the way over.
    let before = trip.go_on(4.0, |person| person.hold_sticks([1_000, 0, 500, 0]));
    assert!(before.speed > 3.0, "{before:?}");
    let stopped = trip.go_on(8.0, |_| {});
    let later = trip.go_on(10.0, |_| {});
    assert_eq!(trip.mode(), Some(Mode::Hold));
    assert!(later.speed < 1.0 && later.from(&stopped) < 2.0, "{stopped:?} {later:?}");
    trip.come_back();
    assert!(trip.seen().from(&Seen::default()) < 3.0, "{:?}", trip.seen());
}

/// In the room of `examples/room.toml`, there is no GNSS, and the mission is in metres from its origin.
#[test]
fn a_joystick_flies_a_multirotor_through_a_room() {
    let example = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/room.toml");
    let mut config = FlightConfig::read(&example).unwrap();
    config.output.folder = scratch("by_hand_in_a_room");
    let FlightSource::Simulator { surroundings, .. } = &mut config.source else {
        panic!("not simulated");
    };
    *surroundings = Some(example.with_file_name("hall.toml"));
    let (person, mavlink) = Person::new(stay(MavFrame::MAV_FRAME_LOCAL_NED), &MavlinkConfig::default());
    config.mission = None;
    config.mavlink = Some(mavlink);
    crate::fly::room::check(&config, &config.local_frame.unwrap()).unwrap();
    let setup = crate::fly::room::setup(&config, &config.local_frame.unwrap()).unwrap();
    let orders = crate::fly::room::orders_of(&config).unwrap();
    let mut trip = Trip::new(setup, orders, person);
    trip.arm_and_hold();
    let start = trip.go_on(3.0, |_| {});
    let forward = trip.go_on(1.5, |person| person.hold_sticks([300, 0, 500, 0]));
    assert!(forward.from(&start) > 0.5, "{start:?} {forward:?}");
    let stopped = trip.go_on(4.0, |_| {});
    let later = trip.go_on(4.0, |_| {});
    assert!(later.from(&stopped) < 0.3 && later.up > 0.5, "{stopped:?} {later:?}");
    trip.come_back();
    assert!(trip.seen().from(&Seen::default()) < 0.5, "{:?}", trip.seen());
}

/// Lets a person sail the boat of this example for a while, and come back.
fn sail(example: &str, folder: &str, frame: MavFrame) {
    let example = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples")
        .join(example);
    let mut config = SailConfig::read(&example).unwrap();
    config.output.folder = scratch(folder);
    let (person, mavlink) = Person::new(stay(frame), &MavlinkConfig::default());
    config.mission = None;
    config.mavlink = Some(mavlink);
    crate::fly::boat::check(&config).unwrap();
    let setup = crate::fly::boat::setup(&config, crate::fly::sources::Sources::All).unwrap();
    let mut trip = Trip::new(setup, crate::fly::boat::orders_of(&config).unwrap(), person);
    trip.arm_and_hold();
    let start = trip.go_on(5.0, |_| {});
    let ahead = trip.go_on(15.0, |person| person.hold_sticks([1_000, 0, 500, 0]));
    assert!(ahead.from(&start) > 5.0, "{start:?} {ahead:?}");
    let turned = trip.go_on(10.0, |person| person.hold_sticks([700, 0, 500, 1_000]));
    assert!(turned.from(&ahead) > 2.0, "{ahead:?} {turned:?}");
    // The current carries it, but it goes back to its place.
    let stopped = trip.go_on(30.0, |_| {});
    let later = trip.go_on(30.0, |_| {});
    assert_eq!(trip.mode(), Some(Mode::Hold));
    assert!(later.from(&stopped) < 8.0, "{stopped:?} {later:?}");
    trip.come_back();
    assert!(trip.seen().from(&Seen::default()) < 5.0, "{:?}", trip.seen());
}

#[test]
fn a_joystick_sails_a_boat_on_a_lake() {
    sail(
        "sail.toml",
        "by_hand_on_a_lake",
        MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT,
    );
}

#[test]
fn a_joystick_sails_a_boat_in_a_harbour() {
    sail("harbour.toml", "by_hand_in_a_harbour", MavFrame::MAV_FRAME_LOCAL_NED);
}
