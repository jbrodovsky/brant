//! Flights with a source of positions that speaks MAVLink. It sees the true place of the vehicle, with errors.
//!
//! The plots of the tracks, which are left in the temporary folder, are those of the guide.

use std::net::{SocketAddr, UdpSocket};
use std::path::Path;

use brant_mavlink::mavlink::dialects::common::{
    COMMAND_LONG_DATA, MISSION_COUNT_DATA, MISSION_ITEM_INT_DATA, MavCmd, MavFrame, MavMessage, MavMissionResult,
    MavMissionType, ODOMETRY_DATA, TIMESYNC_DATA,
};
use brant_mavlink::mavlink::{MAVLinkV2MessageRaw, MavHeader, MavlinkVersion, Message as _};
use num_traits::AsPrimitive;
use rand_chacha::ChaCha8Rng;
use rand_core::SeedableRng;
use rand_distr::{Distribution, StandardNormal};
use strapdown::nalgebra::Vector3;
use strapdown_physics::BodyState;

use super::*;
use crate::config::{FlightConfig, OdometryConfig, OutageConfig};
use crate::fly::made_up::scratch;
use crate::fly::mission_setup;
use crate::fly::vehicle::X500;

/// The errors of the source, in metres and in m/s. It says the truth about them.
const POSITION_SIGMA: f64 = 0.1;
const VELOCITY_SIGMA: f64 = 0.05;
/// The source sends this often.
const SOURCE_INTERVAL: Micros = Micros(100_000);
/// The component id of the source, which is that of a visual odometry.
const SOURCE: u8 = 197;

/// A ground station and a source of positions, on one socket. They take their turns with the vehicle, so that the
/// flight doesn't depend on how fast the computer is.
struct Others {
    socket: UdpSocket,
    vehicle: SocketAddr,
    items: Vec<MISSION_ITEM_INT_DATA>,
    noise: ChaCha8Rng,
    /// How far the vehicle's clock is ahead of the source's, once `TIMESYNC` has said it.
    ahead: Option<u64>,
    has_planned: bool,
    texts: Vec<String>,
}

impl Others {
    fn send(&self, component_id: u8, message: &MavMessage) {
        let mut frame = MAVLinkV2MessageRaw::new();
        let header = MavHeader {
            system_id: 1,
            component_id,
            sequence: 0,
        };
        frame.serialize_message(header, message);
        self.socket.send_to(frame.raw_bytes(), self.vehicle).unwrap();
    }

    /// Hears and answers what the vehicle has said.
    fn answer(&mut self) {
        let mut frame = MAVLinkV2MessageRaw::new();
        while self.socket.recv(frame.as_mut_slice()).is_ok() {
            let message = MavMessage::parse(MavlinkVersion::V2, frame.message_id(), frame.payload()).unwrap();
            self.answer_to(&message);
        }
    }

    fn answer_to(&mut self, message: &MavMessage) {
        match message {
            MavMessage::STATUSTEXT(text) => self.texts.push(text.text.to_str().unwrap().to_owned()),
            MavMessage::TIMESYNC(answer) if answer.tc1 != 0 => {
                self.ahead = Some(u64::try_from(answer.tc1.saturating_sub(answer.ts1) / 1_000).unwrap());
            }
            MavMessage::GLOBAL_POSITION_INT(_) if !self.has_planned => {
                self.has_planned = true;
                let count = MISSION_COUNT_DATA {
                    count: u16::try_from(self.items.len()).unwrap(),
                    target_system: 1,
                    target_component: 1,
                    ..MISSION_COUNT_DATA::default()
                };
                self.send(190, &MavMessage::MISSION_COUNT(count));
            }
            MavMessage::MISSION_REQUEST_INT(request) => {
                let item = self.items[usize::from(request.seq)].clone();
                self.send(190, &MavMessage::MISSION_ITEM_INT(item));
            }
            MavMessage::MISSION_ACK(answer) => {
                assert_eq!(
                    answer.mavtype,
                    MavMissionResult::MAV_MISSION_ACCEPTED,
                    "{:?}",
                    self.texts
                );
            }
            _ => {}
        }
    }

    fn arm(&self) {
        let arm = COMMAND_LONG_DATA {
            command: MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
            param1: 1.0,
            target_system: 1,
            target_component: 1,
            ..COMMAND_LONG_DATA::default()
        };
        self.send(190, &MavMessage::COMMAND_LONG(arm));
    }

    /// The source sees the vehicle at the time `now`. Its own clock is 5 s behind.
    fn see(&mut self, now: Micros, state: &BodyState, plane: &TangentPlane) {
        let own_time = now.0.saturating_sub(5_000_000);
        let question = TIMESYNC_DATA {
            ts1: i64::try_from(own_time.saturating_mul(1_000)).unwrap(),
            target_system: 1,
            target_component: 1,
            ..TIMESYNC_DATA::default()
        };
        self.send(SOURCE, &MavMessage::TIMESYNC(question));
        let Some(ahead) = self.ahead else { return };
        let to_plane = plane.axes().inverse();
        let place = *plane.to_local(&state.position).si();
        let attitude = to_plane.raw() * state.attitude.raw();
        let velocity = state.attitude.inverse().raw() * state.velocity.si();
        let [x, y, z] = self.with_errors(place, POSITION_SIGMA);
        let [vx, vy, vz] = self.with_errors(velocity, VELOCITY_SIGMA);
        let message = ODOMETRY_DATA {
            time_usec: own_time.saturating_add(ahead),
            x,
            y,
            z,
            q: [attitude.w, attitude.i, attitude.j, attitude.k].map(AsPrimitive::as_),
            vx,
            vy,
            vz,
            pose_covariance: covariance(POSITION_SIGMA),
            velocity_covariance: covariance(VELOCITY_SIGMA),
            frame_id: MavFrame::MAV_FRAME_LOCAL_NED,
            child_frame_id: MavFrame::MAV_FRAME_BODY_FRD,
            ..ODOMETRY_DATA::default()
        };
        self.send(SOURCE, &MavMessage::ODOMETRY(message));
    }

    fn with_errors(&mut self, vector: Vector3<f64>, sigma: f64) -> [f32; 3] {
        let error = Vector3::from_fn(|_, _| -> f64 { StandardNormal.sample(&mut self.noise) });
        (vector + sigma * error).map(AsPrimitive::as_).into()
    }
}

/// The upper triangle of a covariance of six numbers: three with this standard deviation, and three small angles.
fn covariance(sigma: f64) -> [f32; 21] {
    let mut covariance = [0.0; 21];
    for place in [0, 6, 11] {
        covariance[place] = (sigma * sigma).as_();
    }
    for place in [15, 18, 20] {
        covariance[place] = 1e-6;
    }
    covariance
}

/// Take-off, two places, and back. They are north and east of the start, in 1e-7 degrees.
fn items(start: (i32, i32)) -> Vec<MISSION_ITEM_INT_DATA> {
    let ways = [
        (MavCmd::MAV_CMD_NAV_TAKEOFF, 0, 0),
        (MavCmd::MAV_CMD_NAV_WAYPOINT, 10_800, 0),
        (MavCmd::MAV_CMD_NAV_WAYPOINT, 10_800, 13_300),
        (MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0),
    ];
    let item = |(seq, (command, north, east)): (u16, (MavCmd, i32, i32))| MISSION_ITEM_INT_DATA {
        param1: 0.0,
        param2: 0.0,
        param3: 0.0,
        param4: f32::NAN,
        x: start.0.saturating_add(north),
        y: start.1.saturating_add(east),
        z: 30.0,
        seq,
        command,
        target_system: 1,
        target_component: 1,
        frame: MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT,
        current: 0,
        autocontinue: 1,
        mission_type: MavMissionType::MAV_MISSION_TYPE_MISSION,
    };
    (0..).zip(ways).map(item).collect()
}

/// How a flight went.
struct Flown {
    /// The largest error of the position while there was no GNSS, in metres.
    worst: f64,
    /// What the vehicle has told the ground station.
    texts: Vec<String>,
    end: Result<(), String>,
}

/// Flies the mission without GNSS from the 60th second on, with or without the source.
fn fly_through_an_outage(name: &str, has_source: bool) -> Flown {
    let example = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/qgroundcontrol.toml");
    let mut config = FlightConfig::read(&example).unwrap();
    config.output.folder = scratch(name);
    let start = match &mut config.source {
        crate::config::FlightSource::Simulator { gnss_outage, start, .. } => {
            *gnss_outage = Some(OutageConfig {
                begin_s: 60.0,
                duration_s: 3_000.0,
            });
            start.unwrap()
        }
        crate::config::FlightSource::Recording { .. } | crate::config::FlightSource::Hardware { .. } => {
            panic!("example is simulated")
        }
    };
    let socket = UdpSocket::bind("127.0.0.1:0").unwrap();
    socket.set_nonblocking(true).unwrap();
    let listen = UdpSocket::bind("127.0.0.1:0").unwrap().local_addr().unwrap();
    let mavlink = MavlinkConfig {
        address: socket.local_addr().unwrap().to_string(),
        listen: listen.to_string(),
        speed: 1e6,
        odometry: Some(OdometryConfig {
            latitude_deg: start.latitude_deg,
            longitude_deg: start.longitude_deg,
            height_m: start.height_m,
        }),
        ..config.mavlink.clone().unwrap()
    };
    let source = crate::fly::world::simulator_source(&config.source).unwrap();
    let mut flight = MissionFlight::<X500>::prepare(
        mission_setup(&config, &source, Sources::All).unwrap(),
        Orders::GroundStation(&mavlink, VehicleKind::Multirotor),
    )
    .unwrap();
    let mut others = Others {
        socket,
        vehicle: listen,
        items: items(((start.latitude_deg * 1e7).as_(), (start.longitude_deg * 1e7).as_())),
        noise: ChaCha8Rng::seed_from_u64(7),
        ahead: None,
        has_planned: false,
        texts: Vec::new(),
    };
    let plane = flight.plane;
    let mut flown = Flown {
        worst: 0.0,
        texts: Vec::new(),
        end: Err("It never landed.".to_owned()),
    };
    let mut was_armed = false;
    while flight.world.time() < Micros(400_000_000) {
        let status = match flight.step() {
            Ok(status) => status,
            Err(error) => {
                flown.end = Err(error.to_string());
                break;
            }
        };
        let now = flight.world.time();
        others.answer();
        if has_source && now.0.is_multiple_of(SOURCE_INTERVAL.0) {
            others.see(now, flight.world.state(), &plane);
        }
        match status {
            CommanderStatus::Disarmed(disarmed) if was_armed => {
                flown.end = how_it_ended(&disarmed).map_err(|error| error.to_string());
                break;
            }
            CommanderStatus::Disarmed(_) if now.0.is_multiple_of(1_000_000) => others.arm(),
            CommanderStatus::Disarmed(_) => {}
            CommanderStatus::Armed(_) => {
                if !was_armed {
                    flight.begin_log().unwrap();
                }
                was_armed = true;
                if now >= Micros(65_000_000) {
                    let believed = flight.commander.estimator().unwrap().solution().position;
                    let error = (believed - flight.world.state().position).si().norm();
                    flown.worst = flown.worst.max(error);
                }
            }
        }
    }
    flown.texts = others.texts;
    flight.recorder.finish().unwrap();
    flown
}

#[test]
fn a_source_that_speaks_mavlink_carries_the_vehicle_home_without_gnss() {
    let flown = fly_through_an_outage("odometry", true);
    assert_eq!(flown.end, Ok(()), "{:?}", flown.texts);
    let says = |words: &str| flown.texts.iter().any(|text| text.contains(words));
    assert!(says("197"), "{:?}", flown.texts);
    // GNSS is good to 1.5 m, and the source to 0.1 m.
    assert!(flown.worst < 0.5, "{} m, {:?}", flown.worst, flown.texts);
}

#[test]
fn without_that_source_the_vehicle_loses_its_place() {
    let flown = fly_through_an_outage("no_odometry", false);
    assert!(flown.worst > 5.0, "{} m, {:?}", flown.worst, flown.texts);
}
