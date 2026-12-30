//! Trips on which a person at a ground station steers the vehicle with a joystick, over MAVLink and in real sockets.

use std::net::{SocketAddr, UdpSocket};
use std::path::Path;

use brant_mavlink::mavlink::dialects::common::{
    COMMAND_LONG_DATA, MANUAL_CONTROL_DATA, MISSION_COUNT_DATA, MISSION_ITEM_INT_DATA, MavCmd, MavFrame, MavMessage,
    MavMissionResult, MavMissionType,
};
use brant_mavlink::mavlink::{MAVLinkV2MessageRaw, MavHeader, MavlinkVersion, Message as _};
use num_traits::AsPrimitive;
use strapdown::uom::si::velocity::meter_per_second;

use super::*;
use crate::config::FlightConfig;
use crate::fly::made_up::scratch;
use crate::fly::mission_setup;
use crate::fly::vehicle::X500;

/// A ground station with a joystick.
struct Person {
    socket: UdpSocket,
    vehicle: SocketAddr,
    items: Vec<MISSION_ITEM_INT_DATA>,
    has_planned: bool,
    is_accepted: bool,
    texts: Vec<String>,
}

impl Person {
    /// One who plans these `items`, and the settings of the vehicle that they talk to.
    fn new(items: Vec<MISSION_ITEM_INT_DATA>, config: &MavlinkConfig) -> (Self, MavlinkConfig) {
        let socket = UdpSocket::bind("127.0.0.1:0").unwrap();
        socket.set_nonblocking(true).unwrap();
        let vehicle = UdpSocket::bind("127.0.0.1:0").unwrap().local_addr().unwrap();
        let config = MavlinkConfig {
            address: socket.local_addr().unwrap().to_string(),
            listen: vehicle.to_string(),
            speed: 1e6,
            ..config.clone()
        };
        let person = Self {
            socket,
            vehicle,
            items,
            has_planned: false,
            is_accepted: false,
            texts: Vec::new(),
        };
        (person, config)
    }

    fn send(&self, message: &MavMessage) {
        let mut frame = MAVLinkV2MessageRaw::new();
        let header = MavHeader {
            system_id: 255,
            component_id: 190,
            sequence: 0,
        };
        frame.serialize_message(header, message);
        self.socket.send_to(frame.raw_bytes(), self.vehicle).unwrap();
    }

    fn command(&self, command: MavCmd, first: f32) {
        self.send(&MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
            command,
            param1: first,
            target_system: 1,
            target_component: 1,
            ..COMMAND_LONG_DATA::default()
        }));
    }

    /// Holds the joystick like this: forward, right, thrust and yaw, from -1000 to 1000. In the middle, the thrust is 500.
    fn hold_sticks(&self, [x, y, z, r]: [i16; 4]) {
        self.send(&MavMessage::MANUAL_CONTROL(MANUAL_CONTROL_DATA {
            x,
            y,
            z,
            r,
            target: 1,
            ..MANUAL_CONTROL_DATA::default()
        }));
    }

    /// Hears what the vehicle has said, and sends the mission once it says where it is.
    fn answer(&mut self) {
        let mut frame = MAVLinkV2MessageRaw::new();
        while self.socket.recv(frame.as_mut_slice()).is_ok() {
            match MavMessage::parse(MavlinkVersion::V2, frame.message_id(), frame.payload()).unwrap() {
                MavMessage::STATUSTEXT(text) => self.texts.push(text.text.to_str().unwrap().to_owned()),
                MavMessage::GLOBAL_POSITION_INT(_) | MavMessage::LOCAL_POSITION_NED(_) if !self.has_planned => {
                    self.has_planned = true;
                    self.send(&MavMessage::MISSION_COUNT(MISSION_COUNT_DATA {
                        count: self.items.len().as_(),
                        target_system: 1,
                        target_component: 1,
                        ..MISSION_COUNT_DATA::default()
                    }));
                }
                MavMessage::MISSION_REQUEST_INT(request) => {
                    self.send(&MavMessage::MISSION_ITEM_INT(
                        self.items[usize::from(request.seq)].clone(),
                    ));
                }
                MavMessage::MISSION_ACK(answer) => {
                    self.is_accepted = answer.mavtype == MavMissionResult::MAV_MISSION_ACCEPTED;
                }
                _ => {}
            }
        }
    }
}

/// A mission that waits where the vehicle is armed, or above it: a take-off, ten minutes there, and a landing.
fn stay(frame: MavFrame) -> Vec<MISSION_ITEM_INT_DATA> {
    let item = |(seq, (command, param1)): (u16, (MavCmd, f32))| MISSION_ITEM_INT_DATA {
        param1,
        x: i32::MAX,
        y: i32::MAX,
        z: if frame == MavFrame::MAV_FRAME_LOCAL_NED {
            -1.5
        } else {
            15.0
        },
        seq,
        command,
        target_system: 1,
        target_component: 1,
        frame,
        autocontinue: 1,
        mission_type: MavMissionType::MAV_MISSION_TYPE_MISSION,
        ..MISSION_ITEM_INT_DATA::default()
    };
    let items = [
        (MavCmd::MAV_CMD_NAV_TAKEOFF, 0.0),
        (MavCmd::MAV_CMD_NAV_LOITER_TIME, 600.0),
        (MavCmd::MAV_CMD_NAV_LAND, 0.0),
    ];
    (0..).zip(items).map(item).collect()
}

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
    let setup = mission_setup::<X500>(&config, Sources::All).unwrap();
    let mut trip = Trip::new(setup, Orders::GroundStation(&mavlink, config.vehicle.kind), person);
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
