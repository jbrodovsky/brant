//! The connection of a ground station, which brings PX4 its mission and hears how it is getting on.

use std::io::{self, ErrorKind};
use std::net::{Ipv4Addr, UdpSocket};

use brant_cli::config::{ItemConfig, MissionConfig};
use mavlink::dialects::common::{
    COMMAND_LONG_DATA, GLOBAL_POSITION_INT_DATA, HEARTBEAT_DATA, MISSION_COUNT_DATA, MISSION_ITEM_INT_DATA,
    MavAutopilot, MavCmd, MavFrame, MavMessage, MavMissionResult, MavMissionType, MavModeFlag, MavSeverity, MavState,
    MavType, ODOMETRY_DATA, STATUSTEXT_DATA,
};
use num_traits::ToPrimitive;
use strapdown::nalgebra::Vector3;
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::{angle, length};
use strapdown::{Geodetic, LatitudeLongitude, Micros};

use super::frames::{Frames, Writer};
use crate::CompareError;
use crate::flight::Frame;

/// PX4's own port and the one that it sends to, for its first program. Each further one has the next.
const PX4_PORT: u16 = 14580;
const OWN_PORT: u16 = 14540;
/// How often to say what PX4 hasn't answered yet, and how often there is a heartbeat.
const INTERVAL: Micros = Micros(1_000_000);
/// How long PX4 stands on the ground before it is armed. It would take off earlier, but its height is still metres wrong
/// then, and it would keep that error for the whole flight.
const SETTLING: Micros = Micros(60_000_000);
/// More than the longest UDP packet.
const PACKET: usize = 1 << 16;
/// PX4 has been at a waypoint when it was this close, in metres. Brant has the same rule. PX4's own default is 10 m, with
/// which it would cut each corner.
const ACCEPTANCE_RADIUS: f32 = 1.0;
/// PX4's numbers for the mode in which it flies a mission.
const AUTO: f32 = 4.0;
const MISSION: f32 = 4.0;
/// The same as the custom mode of a heartbeat has them: the first in its third byte, the second in the fourth.
const MISSION_MODE: [u8; 2] = [4, 4];

/// How far a flight has come.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Stage {
    /// It hasn't been armed yet.
    OnTheGround,
    /// It is armed.
    Armed,
    /// It has been armed, and isn't any more.
    Disarmed,
}

/// Where PX4 believed that it was at one time.
#[derive(Clone, Copy, Debug)]
pub(super) struct Believed {
    pub(super) time: Micros,
    pub(super) position: Geodetic,
    pub(super) position_deviation: Vector3<f64>,
    /// To the north, to the east and down, in m/s.
    pub(super) velocity: Vector3<f64>,
    pub(super) velocity_deviation: Vector3<f64>,
}

/// The ground station.
#[derive(Debug)]
pub(super) struct GroundLink {
    socket: UdpSocket,
    writer: Writer,
    packet: Vec<u8>,
    mission: MissionConfig,
    /// The mission as PX4 takes it, once it is known from where.
    items: Vec<MISSION_ITEM_INT_DATA>,
    place: Option<Geodetic>,
    has_mission: bool,
    /// The number of this PX4 among MAVLink systems.
    system: u8,
    stage: Stage,
    next_heartbeat: Micros,
    /// The last deviations of the position and the velocity. They come in another message than the position.
    deviations: Option<[Vector3<f64>; 2]>,
    mode: [u8; 2],
    problems: Vec<String>,
    warnings: Vec<String>,
    now: Micros,
}

impl GroundLink {
    /// Opens the port for this `instance` of PX4, which is to fly `mission`.
    pub(super) fn open(instance: u8, mission: &MissionConfig) -> io::Result<Self> {
        let number = u16::from(instance);
        let socket = UdpSocket::bind((Ipv4Addr::LOCALHOST, OWN_PORT.saturating_add(number)))?;
        socket.connect((Ipv4Addr::LOCALHOST, PX4_PORT.saturating_add(number)))?;
        socket.set_nonblocking(true)?;
        Ok(Self {
            socket,
            writer: Writer::new(255, 190),
            packet: vec![0; PACKET],
            mission: mission.clone(),
            items: Vec::new(),
            place: None,
            has_mission: false,
            system: instance.saturating_add(1),
            stage: Stage::OnTheGround,
            next_heartbeat: Micros(0),
            deviations: None,
            mode: MISSION_MODE,
            problems: Vec::new(),
            warnings: Vec::new(),
            now: Micros(0),
        })
    }

    /// How far the flight has come.
    pub(super) const fn stage(&self) -> Stage {
        self.stage
    }

    /// What went wrong so far, and what PX4 warned of.
    pub(super) fn take_faults(&mut self) -> (Vec<String>, Vec<String>) {
        (std::mem::take(&mut self.problems), std::mem::take(&mut self.warnings))
    }

    /// Hears what PX4 has said, and says what it needs for its flight. Returns where it believed that it was.
    pub(super) fn exchange(&mut self, now: Micros) -> Result<Vec<Believed>, CompareError> {
        self.now = now;
        let mut believed = Vec::new();
        for message in self.receive()? {
            believed.extend(self.hear(&message)?);
        }
        self.place = believed.last().map(|believed| believed.position).or(self.place);
        if now >= self.next_heartbeat {
            self.next_heartbeat = Micros(now.0.saturating_add(INTERVAL.0));
            self.say(&MavMessage::HEARTBEAT(HEARTBEAT_DATA {
                custom_mode: 0,
                mavtype: MavType::MAV_TYPE_GCS,
                autopilot: MavAutopilot::MAV_AUTOPILOT_INVALID,
                base_mode: MavModeFlag::empty(),
                system_status: MavState::MAV_STATE_ACTIVE,
                mavlink_version: 3,
            }))?;
            if self.stage == Stage::OnTheGround {
                self.ask_for_the_flight()?;
            }
        }
        Ok(believed)
    }

    /// Brings the mission, or has the vehicle armed if it has it.
    ///
    /// The mission begins where PX4 believes that it is, and not where it truly is, because Brant's does so too.
    fn ask_for_the_flight(&mut self) -> Result<(), CompareError> {
        let Some(place) = self.place.filter(|_| self.now >= SETTLING) else {
            return Ok(());
        };
        if self.items.is_empty() {
            self.items = mission_items(&self.mission, &Frame::new(place), self.system)?;
        }
        if !self.has_mission {
            self.say(&MavMessage::MISSION_COUNT(MISSION_COUNT_DATA {
                count: self.items.len().to_u16().unwrap_or(u16::MAX),
                target_system: self.system,
                target_component: 1,
                mission_type: MavMissionType::MAV_MISSION_TYPE_MISSION,
                opaque_id: 0,
            }))?;
            return Ok(());
        }
        // 1 says that the mode is one of PX4's own.
        self.command(MavCmd::MAV_CMD_DO_SET_MODE, [1.0, AUTO, MISSION])?;
        self.command(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, [1.0, 0.0, 0.0])?;
        Ok(())
    }

    fn command(&mut self, command: MavCmd, [param1, param2, param3]: [f32; 3]) -> io::Result<()> {
        self.say(&MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
            param1,
            param2,
            param3,
            command,
            target_system: self.system,
            target_component: 1,
            ..COMMAND_LONG_DATA::default()
        }))
    }

    fn say(&mut self, message: &MavMessage) -> io::Result<()> {
        let bytes = self.writer.write(message);
        match self.socket.send(&bytes) {
            // PX4 hasn't opened its port yet.
            Err(error) if !is_nobody_there(&error) => Err(error),
            _ => Ok(()),
        }
    }

    fn receive(&mut self) -> io::Result<Vec<MavMessage>> {
        let mut messages = Vec::new();
        loop {
            match self.socket.recv(&mut self.packet) {
                Ok(length) => {
                    // A packet has whole messages.
                    let mut frames = Frames::default();
                    frames.push(self.packet.get(..length).unwrap_or_default());
                    while let Some(message) = frames.next() {
                        messages.push(message);
                    }
                }
                Err(error) if is_nobody_there(&error) => return Ok(messages),
                Err(error) => return Err(error),
            }
        }
    }

    fn hear(&mut self, message: &MavMessage) -> io::Result<Option<Believed>> {
        match message {
            MavMessage::HEARTBEAT(heartbeat) if heartbeat.autopilot == MavAutopilot::MAV_AUTOPILOT_PX4 => {
                self.hear_heartbeat(heartbeat);
            }
            MavMessage::MISSION_REQUEST_INT(request) => self.send_item(request.seq)?,
            MavMessage::MISSION_ACK(answer) => {
                self.has_mission = answer.mavtype == MavMissionResult::MAV_MISSION_ACCEPTED;
            }
            MavMessage::STATUSTEXT(text) => self.hear_text(text),
            MavMessage::ODOMETRY(odometry) => self.deviations = Some(deviations(odometry)),
            MavMessage::GLOBAL_POSITION_INT(position) => return Ok(self.believed(position)),
            _ => {}
        }
        Ok(None)
    }

    fn send_item(&mut self, sequence: u16) -> io::Result<()> {
        let item = self.items.get(usize::from(sequence)).cloned();
        item.map_or(Ok(()), |item| self.say(&MavMessage::MISSION_ITEM_INT(item)))
    }

    fn hear_heartbeat(&mut self, heartbeat: &HEARTBEAT_DATA) {
        let is_armed = heartbeat.base_mode.contains(MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED);
        self.stage = match (self.stage, is_armed) {
            (_, true) => Stage::Armed,
            (Stage::OnTheGround, false) => Stage::OnTheGround,
            (Stage::Armed | Stage::Disarmed, false) => Stage::Disarmed,
        };
        let [_, _, main, sub] = heartbeat.custom_mode.to_le_bytes();
        if is_armed && self.mode != [main, sub] {
            self.mode = [main, sub];
            let time = self.now.as_seconds();
            if self.mode != MISSION_MODE {
                self.problems
                    .push(format!("PX4 left its mission at {time:.1} s for its mode {main}.{sub}"));
            }
        }
    }

    /// Notes what PX4 warns of in flight. If it also gives up its mission, its mode says so. Before it is armed, it says what it is still waiting for.
    fn hear_text(&mut self, text: &STATUSTEXT_DATA) {
        let is_bad = matches!(
            text.severity,
            MavSeverity::MAV_SEVERITY_EMERGENCY
                | MavSeverity::MAV_SEVERITY_ALERT
                | MavSeverity::MAV_SEVERITY_CRITICAL
                | MavSeverity::MAV_SEVERITY_ERROR
        );
        let words = text.text.to_str().unwrap_or("a text that can't be read");
        // Such a text is of a vehicle that has landed, although the heartbeat that says so hasn't come yet.
        let is_on_the_ground = words.starts_with("Preflight");
        if is_bad && !is_on_the_ground && self.stage == Stage::Armed {
            self.warnings
                .push(format!("{:.1} s: {}", self.now.as_seconds(), words.trim()));
        }
    }

    /// `None` until PX4 has said how uncertain it is, or if there is no such place.
    fn believed(&self, message: &GLOBAL_POSITION_INT_DATA) -> Option<Believed> {
        let [position_deviation, velocity_deviation] = self.deviations?;
        let degrees = |number: i32| Angle::new::<angle::degree>(f64::from(number) * 1e-7);
        let place = LatitudeLongitude {
            latitude: degrees(message.lat),
            longitude: degrees(message.lon),
        };
        let height = Length::new::<length::millimeter>(f64::from(message.alt));
        Some(Believed {
            time: Micros(u64::from(message.time_boot_ms).saturating_mul(1_000)),
            position: Geodetic::new(place, height).ok()?,
            position_deviation,
            velocity: Vector3::new(message.vx, message.vy, message.vz).map(|number| f64::from(number) * 0.01),
            velocity_deviation,
        })
    }
}

/// Whether nothing has come, or nobody listens at the other port yet.
fn is_nobody_there(error: &io::Error) -> bool {
    matches!(error.kind(), ErrorKind::WouldBlock | ErrorKind::ConnectionRefused)
}

/// The standard deviations of the position and of the velocity, to the north, to the east and down. The message has the
/// upper triangle of a matrix of 6 by 6, row by row, and PX4 fills only its diagonal.
fn deviations(message: &ODOMETRY_DATA) -> [Vector3<f64>; 2] {
    [&message.pose_covariance, &message.velocity_covariance].map(|covariance| {
        let [north, _, _, _, _, _, east, _, _, _, _, down, ..] = *covariance;
        Vector3::new(north, east, down).map(|variance| f64::from(variance).sqrt())
    })
}

/// The mission as the PX4 with the number `system` takes it. Its heights are above the place where it is armed, as Brant's are.
fn mission_items(
    mission: &MissionConfig,
    frame: &Frame,
    system: u8,
) -> Result<Vec<MISSION_ITEM_INT_DATA>, CompareError> {
    let mut place = Vector3::zeros();
    let mut items: Vec<MISSION_ITEM_INT_DATA> = Vec::new();
    for item in &mission.item {
        let mut hold = 0.0;
        let command = match *item {
            ItemConfig::TakeOff { height_m } => {
                place = Vector3::new(0.0, 0.0, height_m);
                MavCmd::MAV_CMD_NAV_TAKEOFF
            }
            ItemConfig::Waypoint {
                north_m,
                east_m,
                height_m,
            } => {
                place = Vector3::new(north_m, east_m, height_m);
                MavCmd::MAV_CMD_NAV_WAYPOINT
            }
            ItemConfig::Loiter { seconds, .. } => {
                hold = seconds.to_f32().unwrap_or_default();
                MavCmd::MAV_CMD_NAV_LOITER_TIME
            }
            ItemConfig::Land {} => {
                place.z = 0.0;
                MavCmd::MAV_CMD_NAV_LAND
            }
            ItemConfig::Return {} => return Err(CompareError::Mission("PX4 returns another way than Brant")),
        };
        let geodetic = frame.geodetic(&place)?;
        let degrees = |angle: Angle| {
            (angle.get::<angle::degree>() * 1e7)
                .round()
                .to_i32()
                .unwrap_or_default()
        };
        let is_waypoint = command == MavCmd::MAV_CMD_NAV_WAYPOINT;
        items.push(MISSION_ITEM_INT_DATA {
            param1: hold,
            param2: if is_waypoint { ACCEPTANCE_RADIUS } else { 0.0 },
            param3: 0.0,
            // Not a number is the heading that PX4 chooses by itself, which is along its way.
            param4: f32::NAN,
            x: degrees(geodetic.latitude()),
            y: degrees(geodetic.longitude()),
            z: place.z.to_f32().unwrap_or_default(),
            seq: items.len().to_u16().unwrap_or(u16::MAX),
            command,
            target_system: system,
            target_component: 1,
            frame: MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT,
            current: u8::from(items.is_empty()),
            autocontinue: 1,
            mission_type: MavMissionType::MAV_MISSION_TYPE_MISSION,
        });
    }
    Ok(items)
}
