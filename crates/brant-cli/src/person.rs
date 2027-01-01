//! For tests: somebody at a ground station, with a joystick. They speak MAVLink over real sockets.

use std::net::{SocketAddr, UdpSocket};

use brant::mavlink::mavlink::dialects::common::{
    COMMAND_LONG_DATA, MANUAL_CONTROL_DATA, MISSION_COUNT_DATA, MISSION_ITEM_INT_DATA, MavCmd, MavFrame, MavMessage,
    MavMissionResult, MavMissionType,
};
use brant::mavlink::mavlink::{MAVLinkV2MessageRaw, MavHeader, MavlinkVersion, Message as _};
use num_traits::AsPrimitive;

use crate::config::MavlinkConfig;

/// A ground station with a joystick.
pub(crate) struct Person {
    socket: UdpSocket,
    vehicle: SocketAddr,
    items: Vec<MISSION_ITEM_INT_DATA>,
    has_planned: bool,
    pub(crate) is_accepted: bool,
    pub(crate) texts: Vec<String>,
}

impl Person {
    /// One who plans these `items`, and the settings of the vehicle that they talk to.
    pub(crate) fn new(items: Vec<MISSION_ITEM_INT_DATA>, config: &MavlinkConfig) -> (Self, MavlinkConfig) {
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

    pub(crate) fn command(&self, command: MavCmd, first: f32) {
        self.send(&MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
            command,
            param1: first,
            target_system: 1,
            target_component: 1,
            ..COMMAND_LONG_DATA::default()
        }));
    }

    /// Holds the joystick like this: forward, right, thrust and yaw, from -1000 to 1000. In the middle, the thrust is 500.
    pub(crate) fn hold_sticks(&self, [x, y, z, r]: [i16; 4]) {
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
    pub(crate) fn answer(&mut self) {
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
pub(crate) fn stay(frame: MavFrame) -> Vec<MISSION_ITEM_INT_DATA> {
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
