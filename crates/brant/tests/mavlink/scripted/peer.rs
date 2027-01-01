//! Both sides of the adapter, for a test to speak for.

use brant::mavlink::mavlink::dialects::common::{
    COMMAND_LONG_DATA, MISSION_COUNT_DATA, MISSION_ITEM_INT_DATA, MavCmd, MavFrame, MavMessage, MavMissionResult,
    MavMissionType, MavResult,
};
use brant::mavlink::mavlink::{MAVLinkV2MessageRaw, MavHeader, MavlinkVersion, Message as _};
use brant::mavlink::{Adapter, Output, ParameterRefusal, ParameterWish, Reader, Settings, VehicleKind};
use brant_msgs::message::{
    Armed, CommanderStatus, Disarmed, Doubts, Failures, Manoeuvre, MissionAnswer, Mode, NotReady, Obstacle, Place,
    PositionSource, Refusal, Request, RequestAnswer, Solution, Stage, Status,
};
use brant_msgs::{FromVehicle, ToVehicle};
use num_traits::AsPrimitive;
use strapdown::Micros;

/// The vehicle's clock is this far ahead of the adapter's.
pub(crate) const AHEAD: u64 = 7_000_000;
/// Where the vehicle stands at first.
pub(crate) const PLACE: (f64, f64, f32) = (45.0, 10.0, 250.0);

pub(crate) struct Peer {
    pub(crate) adapter: Adapter,
    pub(crate) now: Micros,
    /// Who the ground station is.
    pub(crate) id: (u8, u8),
    to_vehicle: Vec<ToVehicle>,
    to_ground: Vec<MavMessage>,
    /// The parameters that somebody wants to set, and that nobody has answered yet.
    pub(crate) wishes: Vec<ParameterWish>,
}

impl Peer {
    pub(crate) fn new(settings: Settings) -> Self {
        Self {
            adapter: Adapter::new(settings).unwrap(),
            now: Micros(1_000_000),
            id: (255, 190),
            to_vehicle: Vec::new(),
            to_ground: Vec::new(),
            wishes: Vec::new(),
        }
    }

    /// One whose vehicle knows where it is, and lacks only a mission.
    pub(crate) fn beside_a_vehicle() -> Self {
        let mut peer = Self::new(Settings::new(VehicleKind::Multirotor));
        peer.say(&disarmed(Some(Obstacle::NoMission)));
        peer.say_place(PLACE);
        peer.forget();
        peer
    }

    /// One whose vehicle has a mission too, and is ready.
    pub(crate) fn beside_a_ready_vehicle() -> Self {
        let mut peer = Self::beside_a_vehicle();
        assert_eq!(peer.plan(&round_trip()), MavMissionResult::MAV_MISSION_ACCEPTED);
        peer.say(&disarmed(None));
        peer.forget();
        peer
    }

    /// One whose vehicle is in the air.
    pub(crate) fn beside_a_flying_vehicle() -> Self {
        let mut peer = Self::beside_a_ready_vehicle();
        peer.say(&armed(Mode::Mission, 2));
        peer.forget();
        peer
    }

    fn with_adapter(&mut self, act: impl FnOnce(&mut Adapter, Micros, &mut dyn FnMut(Output))) {
        let Self {
            adapter,
            now,
            to_vehicle,
            to_ground,
            wishes,
            ..
        } = self;
        let mut bytes = Vec::new();
        act(adapter, *now, &mut |output| match output {
            Output::Vehicle(message) => to_vehicle.push(message),
            Output::Ground(frame) => bytes.extend_from_slice(frame.as_bytes()),
            Output::Parameter(wish) => wishes.push(wish),
        });
        to_ground.extend(read(&bytes));
    }

    /// The vehicle says something.
    pub(crate) fn say(&mut self, message: &FromVehicle) {
        let mut message = *message;
        if let FromVehicle::Status(status) = &mut message {
            status.time_us = self.now.0.saturating_add(AHEAD);
        }
        self.with_adapter(|adapter, now, mut out| adapter.hear_vehicle(now, &message, &mut out));
    }

    pub(crate) fn say_place(&mut self, place: (f64, f64, f32)) {
        let solution = Solution {
            time_us: self.now.0.saturating_add(AHEAD),
            ..solution(place)
        };
        self.say(&FromVehicle::Solution(solution));
    }

    /// The vehicle is so far north, east and down of the origin of its frame, which is nowhere on the Earth.
    pub(crate) fn say_local_place(&mut self, position_ned_m: [f32; 3]) {
        let solution = Solution {
            time_us: self.now.0.saturating_add(AHEAD),
            place: Place::Local { position_ned_m },
            ..solution(PLACE)
        };
        self.say(&FromVehicle::Solution(solution));
    }

    /// The ground station sends something.
    pub(crate) fn send(&mut self, message: &MavMessage) {
        let mut frame = MAVLinkV2MessageRaw::new();
        let (system, component_id) = self.id;
        let header = MavHeader {
            system_id: u32::from(system),
            component_id,
            sequence: 0,
        };
        frame.serialize_message(header, message);
        self.send_bytes(frame.raw_bytes());
    }

    pub(crate) fn send_bytes(&mut self, bytes: &[u8]) {
        let mut reader = Reader::new();
        let heard: Vec<_> = bytes.iter().filter_map(|byte| reader.push(*byte)).collect();
        for heard in heard {
            self.with_adapter(|adapter, now, mut out| adapter.hear_ground(now, &heard, &mut out));
        }
    }

    /// The vehicle takes a parameter that somebody wanted to set, with this value.
    pub(crate) fn accept(&mut self, wish: &ParameterWish, value: f32) {
        self.with_adapter(|adapter, _, mut out| adapter.accept_parameter(wish, value, &mut out));
    }

    /// The vehicle doesn't take it.
    pub(crate) fn refuse(&mut self, wish: &ParameterWish, why: ParameterRefusal) {
        self.with_adapter(|adapter, _, mut out| adapter.refuse_parameter(wish, why, &mut out));
    }

    /// The time goes on, and the vehicle goes on saying the same.
    pub(crate) fn wait(&mut self, seconds: f64, status: &FromVehicle) {
        let steps = Micros::from_seconds(seconds).unwrap().0 / 100_000;
        for _ in 0..steps {
            self.now = Micros(self.now.0.saturating_add(100_000));
            self.say(status);
            self.with_adapter(|adapter, now, mut out| adapter.step(now, &mut out));
        }
    }

    /// The time goes on, and the vehicle says nothing.
    pub(crate) fn wait_in_silence(&mut self, seconds: f64) {
        let steps = Micros::from_seconds(seconds).unwrap().0 / 100_000;
        for _ in 0..steps {
            self.now = Micros(self.now.0.saturating_add(100_000));
            self.with_adapter(|adapter, now, mut out| adapter.step(now, &mut out));
        }
    }

    /// What has gone to the vehicle since the last call, without heartbeats.
    pub(crate) fn at_the_vehicle(&mut self) -> Vec<ToVehicle> {
        let mut messages = std::mem::take(&mut self.to_vehicle);
        messages.retain(|message| *message != ToVehicle::Heartbeat);
        messages
    }

    /// What has come to the ground station since the last call.
    pub(crate) fn at_the_ground(&mut self) -> Vec<MavMessage> {
        std::mem::take(&mut self.to_ground)
    }

    pub(crate) fn forget(&mut self) {
        self.to_vehicle.clear();
        self.to_ground.clear();
    }

    pub(crate) fn forget_the_ground(&mut self) {
        self.to_ground.clear();
    }

    /// The texts that have come to the ground station since the last call.
    pub(crate) fn texts(&mut self) -> Vec<String> {
        texts_in(&self.at_the_ground())
    }

    // ---- Commands ----

    /// Sends a command with these numbers.
    pub(crate) fn command(&mut self, command: MavCmd, numbers: [f32; 7]) {
        let [param1, param2, param3, param4, param5, param6, param7] = numbers;
        self.send(&MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
            param1,
            param2,
            param3,
            param4,
            param5,
            param6,
            param7,
            command,
            target_system: 1,
            target_component: 1,
            confirmation: 0,
        }));
    }

    /// Sends a command, lets the vehicle give this answer if it is asked, and returns what the ground station hears: the
    /// request, the result and the texts.
    pub(crate) fn command_and_hear(
        &mut self,
        command: MavCmd,
        numbers: [f32; 7],
        answer: Result<(), Refusal>,
    ) -> (Option<Request>, MavResult, Vec<String>) {
        self.forget();
        self.command(command, numbers);
        let request = match self.at_the_vehicle()[..] {
            [] => None,
            [ToVehicle::Request(request)] => Some(request),
            ref others => panic!("{others:?}"),
        };
        if let Some(request) = request {
            assert_eq!(self.at_the_ground(), [], "the answer comes from the vehicle");
            self.say(&FromVehicle::RequestAnswer(RequestAnswer {
                request,
                result: answer,
            }));
        }
        let heard = self.at_the_ground();
        let results: Vec<_> = heard
            .iter()
            .filter_map(|message| match message {
                MavMessage::COMMAND_ACK(ack) => Some(ack),
                _ => None,
            })
            .collect();
        let [ack] = results[..] else {
            panic!("{heard:?}");
        };
        assert_eq!(ack.command, command);
        assert_eq!((ack.target_system, ack.target_component), self.id);
        (request, ack.result, texts_in(&heard))
    }

    // ---- Missions ----

    pub(crate) fn announce(&mut self, count: usize) {
        self.send(&MavMessage::MISSION_COUNT(MISSION_COUNT_DATA {
            count: u16::try_from(count).unwrap(),
            target_system: 1,
            target_component: 1,
            mission_type: MavMissionType::MAV_MISSION_TYPE_MISSION,
            opaque_id: 0,
        }));
    }

    /// Sends a mission as a ground station does, and returns the answer. The vehicle takes everything.
    pub(crate) fn plan(&mut self, items: &[MISSION_ITEM_INT_DATA]) -> MavMissionResult {
        self.forget();
        self.announce(items.len());
        for item in items {
            match self.at_the_ground()[..] {
                [MavMessage::MISSION_REQUEST_INT(ref request)] => assert_eq!(request.seq, item.seq),
                ref others => return answer_in(others).unwrap(),
            }
            self.send(&MavMessage::MISSION_ITEM_INT(item.clone()));
        }
        self.vehicle_takes_the_mission();
        let heard = self.at_the_ground();
        self.to_ground.clone_from(&heard);
        answer_in(&heard).unwrap()
    }

    /// The vehicle has got the items of a mission, and says that it has it. Returns these.
    pub(crate) fn vehicle_takes_the_mission(&mut self) -> Vec<brant_msgs::message::MissionItem> {
        let items: Vec<_> = self
            .at_the_vehicle()
            .into_iter()
            .map(|message| match message {
                ToVehicle::MissionItem(item) => item,
                other => panic!("{other:?}"),
            })
            .collect();
        if let Some(item) = items.first() {
            self.say(&FromVehicle::MissionAnswer(MissionAnswer {
                mission: item.mission,
                result: Ok(()),
            }));
        }
        items.into_iter().map(|item| item.item).collect()
    }
}

/// The messages in these bytes.
pub(crate) fn read(mut bytes: &[u8]) -> Vec<MavMessage> {
    let mut messages = Vec::new();
    while !bytes.is_empty() {
        let mut frame = MAVLinkV2MessageRaw::new();
        let length = usize::from(bytes[1]) + 12;
        frame.as_mut_slice()[..length].copy_from_slice(&bytes[..length]);
        assert!(frame.has_valid_crc::<MavMessage>());
        assert_eq!((frame.system_id(), frame.component_id()), (1, 1));
        messages.push(MavMessage::parse(MavlinkVersion::V2, frame.message_id(), frame.payload()).unwrap());
        bytes = &bytes[length..];
    }
    messages
}

pub(crate) fn texts_in(messages: &[MavMessage]) -> Vec<String> {
    let mut texts: Vec<String> = Vec::new();
    for message in messages {
        let MavMessage::STATUSTEXT(text) = message else {
            continue;
        };
        let words = text.text.to_str().unwrap();
        match texts.last_mut() {
            Some(last) if text.chunk_seq > 0 => last.push_str(words),
            _ => texts.push(words.to_owned()),
        }
    }
    texts
}

pub(crate) fn answer_in(messages: &[MavMessage]) -> Option<MavMissionResult> {
    messages.iter().find_map(|message| match message {
        MavMessage::MISSION_ACK(ack) => Some(ack.mavtype),
        _ => None,
    })
}

pub(crate) fn disarmed(obstacle: Option<Obstacle>) -> FromVehicle {
    FromVehicle::Status(Status {
        time_us: 0,
        commander: CommanderStatus::Disarmed(Disarmed {
            ready: obstacle.map_or(Ok(()), |obstacle| {
                Err(NotReady([Some(obstacle), None, None, None, None]))
            }),
            starts_from: Some(PositionSource::Gnss),
            noisy_imu: None,
            gave_up: None,
            failed: None,
        }),
    })
}

pub(crate) fn armed(mode: Mode, item: u8) -> FromVehicle {
    FromVehicle::Status(Status {
        time_us: 0,
        commander: CommanderStatus::Armed(Armed {
            stage: Stage {
                mode,
                item,
                manoeuvre: Manoeuvre::Line,
            },
            held: None,
            failsafe: None,
            is_on_the_ground: false,
            is_committed: false,
            doubts: Doubts::default(),
            refused_leg: None,
            failures: Failures::default(),
        }),
    })
}

/// Changes an armed status.
pub(crate) fn but(mut status: FromVehicle, change: impl FnOnce(&mut Armed)) -> FromVehicle {
    if let FromVehicle::Status(Status {
        commander: CommanderStatus::Armed(armed),
        ..
    }) = &mut status
    {
        change(armed);
    }
    status
}

pub(crate) const fn solution((latitude_deg, longitude_deg, height_m): (f64, f64, f32)) -> Solution {
    Solution {
        time_us: 0,
        place: Place::Geodetic {
            latitude_deg,
            longitude_deg,
            height_m,
        },
        velocity_ned_m_s: [3.0, -4.0, -1.5],
        roll_deg: 10.0,
        pitch_deg: -5.0,
        heading_deg: 270.0,
        position_sigma_ned_m: [0.3, 0.4, 0.7],
        velocity_sigma_ned_m_s: [0.1; 3],
        attitude_sigma_ned_deg: [0.5; 3],
    }
}

/// About how many units of 1e-7 degrees a metre is, to the north and to the east at the place of the vehicle.
const NORTH: f64 = 1e7 / 111_131.8;
const EAST: f64 = 1e7 / 78_846.8;

/// An item `north` and `east` of the vehicle's place, and `height` above it.
pub(crate) fn item(seq: u16, command: MavCmd, [north, east, height]: [f64; 3]) -> MISSION_ITEM_INT_DATA {
    MISSION_ITEM_INT_DATA {
        param1: 0.0,
        param2: 0.0,
        param3: 0.0,
        param4: f32::NAN,
        x: (PLACE.0 * 1e7 + north * NORTH).as_(),
        y: (PLACE.1 * 1e7 + east * EAST).as_(),
        z: height.as_(),
        seq,
        command,
        target_system: 1,
        target_component: 1,
        frame: MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT,
        current: 0,
        autocontinue: 1,
        mission_type: MavMissionType::MAV_MISSION_TYPE_MISSION,
    }
}

/// Up, to a corner with a hold of 5 s, to another one, and back.
pub(crate) fn round_trip() -> Vec<MISSION_ITEM_INT_DATA> {
    vec![
        item(0, MavCmd::MAV_CMD_NAV_TAKEOFF, [0.0, 0.0, 20.0]),
        MISSION_ITEM_INT_DATA {
            param1: 5.0,
            ..item(1, MavCmd::MAV_CMD_NAV_WAYPOINT, [100.0, 0.0, 25.0])
        },
        item(2, MavCmd::MAV_CMD_NAV_WAYPOINT, [100.0, 80.0, 30.0]),
        MISSION_ITEM_INT_DATA {
            x: 0,
            y: 0,
            frame: MavFrame::MAV_FRAME_MISSION,
            ..item(3, MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH, [0.0; 3])
        },
    ]
}
