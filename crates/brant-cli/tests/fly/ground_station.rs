//! Whole flights that a scripted ground station plans and commands, over UDP, as QGroundControl does.

use std::fs;
use std::net::{SocketAddr, UdpSocket};
use std::path::{Path, PathBuf};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use brant_cli::config::{
    ArmingConfig, DriveRouteConfig, FailsafeConfig, FlightConfig, LocalizationConfig, ManoeuvresConfig, MappingConfig,
    MavlinkConfig, MissionSource, Output,
};
use brant_cli::drive::{self, DriveConfig, DriveStart};
use brant_cli::extension::Table;
use brant_cli::fly::{self, BadEnd, FlightError, FlightSummary};
use brant_flight::Mode;
use brant_mavlink::mavlink::dialects::common::{
    COMMAND_LONG_DATA, GLOBAL_POSITION_INT_DATA, MISSION_COUNT_DATA, MISSION_ITEM_INT_DATA, MavCmd, MavFrame,
    MavMessage, MavMissionResult, MavMissionType, MavModeFlag, MavParamError, MavResult, PARAM_REQUEST_READ_DATA,
    PARAM_SET_DATA,
};
use brant_mavlink::mavlink::{MAVLinkV2MessageRaw, MavHeader, MavlinkVersion, Message as _};
use brant_world::{FloorPlan, LidarConfig, MotionSensors, Surroundings};
use num_traits::AsPrimitive;
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::angle::degree;
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length;
use strapdown::{Geodetic, LatitudeLongitude, PlanarPose};
use strapdown_cli::log::LogItem;

use crate::common::{folder, read_log};
use crate::extensions::{EveryStep, assert_every_step};

/// Where `examples/qgroundcontrol.toml` starts, in 1e-7 degrees.
const START: (i32, i32) = (473_977_420, 85_455_940);
/// About how many of these are a metre, to the north and to the east.
const NORTH: f64 = 1e7 / 111_179.0;
const EAST: f64 = 1e7 / 75_434.0;
/// How long a test waits for anything, in real time.
const PATIENCE: Duration = Duration::from_secs(60);

/// A free UDP port of this computer.
fn free_address() -> SocketAddr {
    UdpSocket::bind("127.0.0.1:0").unwrap().local_addr().unwrap()
}

type Flight = JoinHandle<Result<FlightSummary, FlightError>>;

/// The program at the other end, which hears everything that the vehicle says.
struct Ground {
    socket: UdpSocket,
    vehicle: SocketAddr,
    texts: Vec<String>,
}

impl Ground {
    fn new(socket: UdpSocket, vehicle: SocketAddr) -> Self {
        socket.set_read_timeout(Some(Duration::from_millis(200))).unwrap();
        Self {
            socket,
            vehicle,
            texts: Vec::new(),
        }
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

    /// The next message, or `None` after a while without any.
    fn hear(&mut self) -> Option<MavMessage> {
        let mut frame = MAVLinkV2MessageRaw::new();
        self.socket.recv(frame.as_mut_slice()).ok()?;
        assert!(frame.has_valid_crc::<MavMessage>());
        let message = MavMessage::parse(MavlinkVersion::V2, frame.message_id(), frame.payload()).unwrap();
        if let MavMessage::STATUSTEXT(text) = &message {
            let words = text.text.to_str().unwrap();
            match self.texts.last_mut() {
                Some(last) if text.chunk_seq > 0 => last.push_str(words),
                _ => self.texts.push(words.to_owned()),
            }
        }
        Some(message)
    }

    /// Waits for a message in which `find` finds something.
    fn wait_for<Found>(&mut self, what: &str, mut find: impl FnMut(&MavMessage) -> Option<Found>) -> Found {
        let begin = Instant::now();
        while begin.elapsed() < PATIENCE {
            if let Some(found) = self.hear().as_ref().and_then(&mut find) {
                return found;
            }
        }
        panic!("no {what}. The texts were {:?}", self.texts);
    }

    fn command(&mut self, command: MavCmd, first: f32) -> MavResult {
        self.send(&MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
            command,
            param1: first,
            target_system: 1,
            target_component: 1,
            ..COMMAND_LONG_DATA::default()
        }));
        self.wait_for("answer", |message| match message {
            MavMessage::COMMAND_ACK(ack) if ack.command == command => Some(ack.result),
            _ => None,
        })
    }

    /// Sends a mission as soon as the vehicle knows where it is.
    fn plan(&mut self, items: &[MISSION_ITEM_INT_DATA]) -> MavMissionResult {
        self.wait_for_position(|_| true);
        self.send(&MavMessage::MISSION_COUNT(MISSION_COUNT_DATA {
            count: u16::try_from(items.len()).unwrap(),
            target_system: 1,
            target_component: 1,
            mission_type: MavMissionType::MAV_MISSION_TYPE_MISSION,
            opaque_id: 0,
        }));
        loop {
            let next = self.wait_for("request for an item", |message| match message {
                MavMessage::MISSION_REQUEST_INT(request) => Some(Ok(request.seq)),
                MavMessage::MISSION_ACK(ack) => Some(Err(ack.mavtype)),
                _ => None,
            });
            match next {
                Ok(sequence) => self.send(&MavMessage::MISSION_ITEM_INT(items[usize::from(sequence)].clone())),
                Err(result) => return result,
            }
        }
    }

    fn arm(&mut self) {
        let arm = MavCmd::MAV_CMD_COMPONENT_ARM_DISARM;
        let begin = Instant::now();
        while self.command(arm, 1.0) != MavResult::MAV_RESULT_ACCEPTED {
            assert!(begin.elapsed() < PATIENCE, "{:?}", self.texts);
            thread::sleep(Duration::from_millis(20));
        }
    }

    fn wait_for_position(&mut self, is_right: impl Fn(&GLOBAL_POSITION_INT_DATA) -> bool) {
        self.wait_for("such position", |message| match message {
            MavMessage::GLOBAL_POSITION_INT(position) if is_right(position) => Some(()),
            _ => None,
        });
    }

    fn wait_for_mode(&mut self, mode: u32) {
        self.wait_for("such mode", |message| match message {
            MavMessage::HEARTBEAT(beat) if beat.custom_mode == mode => Some(()),
            _ => None,
        });
    }

    fn wait_for_the_end(&mut self) {
        self.wait_for("landing", |message| match message {
            MavMessage::HEARTBEAT(beat) if !beat.base_mode.contains(MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED) => {
                Some(())
            }
            _ => None,
        });
    }
}

fn item(seq: u16, command: MavCmd, [north, east, height]: [f64; 3]) -> MISSION_ITEM_INT_DATA {
    MISSION_ITEM_INT_DATA {
        param1: 0.0,
        param2: 0.0,
        param3: 0.0,
        param4: f32::NAN,
        x: START.0.saturating_add((north * NORTH).as_()),
        y: START.1.saturating_add((east * EAST).as_()),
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

fn round_trip() -> [MISSION_ITEM_INT_DATA; 4] {
    [
        item(0, MavCmd::MAV_CMD_NAV_TAKEOFF, [0.0, 0.0, 30.0]),
        item(1, MavCmd::MAV_CMD_NAV_WAYPOINT, [120.0, 0.0, 30.0]),
        item(2, MavCmd::MAV_CMD_NAV_WAYPOINT, [120.0, 100.0, 40.0]),
        item(3, MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH, [0.0; 3]),
    ]
}

/// The config in the file `name` of the examples.
fn example(name: &str) -> FlightConfig {
    let examples = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples");
    FlightConfig::read(&examples.join(name)).unwrap()
}

/// Starts the vehicle of the example. Returns the flight and its ground station.
fn start(name: &str) -> (Flight, Ground) {
    start_with(example("qgroundcontrol.toml"), name)
}

fn start_with(config: FlightConfig, name: &str) -> (Flight, Ground) {
    start_as(config, name, |config| fly::run(&config))
}

/// The same with an extension that records every step.
fn start_extended(name: &str) -> (Flight, Ground) {
    let fly = |config: FlightConfig| fly::run_extended(&config, &EveryStep, Table::new());
    start_as(example("qgroundcontrol.toml"), name, fly)
}

/// The settings for a ground station at a new socket, and where the vehicle listens.
fn link_to(config: MavlinkConfig) -> (MavlinkConfig, UdpSocket, SocketAddr) {
    let socket = UdpSocket::bind("127.0.0.1:0").unwrap();
    let listen = free_address();
    let config = MavlinkConfig {
        address: socket.local_addr().unwrap().to_string(),
        listen: listen.to_string(),
        // The answers come in real time, and wait for nobody.
        speed: 30.0,
        ..config
    };
    (config, socket, listen)
}

fn start_as(
    mut config: FlightConfig,
    name: &str,
    fly: impl FnOnce(FlightConfig) -> Result<FlightSummary, FlightError> + Send + 'static,
) -> (Flight, Ground) {
    config.output.folder = folder(name);
    let (mavlink, socket, listen) = link_to(config.mavlink.unwrap_or_default());
    config.mavlink = Some(mavlink);
    let flight = thread::spawn(move || fly(config));
    (flight, Ground::new(socket, listen))
}

fn modes_of(summary: &FlightSummary) -> Vec<Mode> {
    let mut modes: Vec<_> = summary
        .mission
        .as_ref()
        .unwrap()
        .stages
        .iter()
        .map(|stage| stage.stage.mode)
        .collect();
    modes.dedup();
    modes
}

#[test]
fn a_ground_station_sends_a_mission_and_arms_the_vehicle_which_flies_it_and_lands() {
    let (flight, mut ground) = start("ground_station");
    assert_eq!(ground.plan(&round_trip()), MavMissionResult::MAV_MISSION_ACCEPTED);
    ground.arm();
    let mut reached = Vec::new();
    ground.wait_for("way back", |message| {
        if let MavMessage::MISSION_ITEM_REACHED(item) = message {
            reached.push(item.seq);
        }
        matches!(message, MavMessage::HEARTBEAT(beat) if beat.custom_mode == 4).then_some(())
    });
    assert_eq!(reached, [0, 1]);
    ground.wait_for_the_end();

    let summary = flight.join().unwrap().unwrap();
    assert_eq!(
        modes_of(&summary),
        [Mode::TakeOff, Mode::Mission, Mode::Return, Mode::Land]
    );
    let output = Path::new(env!("CARGO_TARGET_TMPDIR")).join("fly/ground_station");

    let mission = summary.mission.unwrap();
    assert_eq!(mission.failsafes, []);
    let touchdown = mission.touchdown.unwrap();
    let off = touchdown.along.unwrap().abs().max(touchdown.across.unwrap().abs());
    // It is as far off as its first fixes.
    assert!(off.get::<length::meter>() < 5.0, "{off:?}");
    assert!(fs::metadata(output.join("flight.mcap")).unwrap().len() > 1_000_000);
}

/// What the vehicle says of a parameter.
type Answer = Result<f32, MavParamError>;

/// The next answer about the parameter `name`, if one comes soon.
fn next_answer(ground: &mut Ground, name: &str) -> Option<Answer> {
    let begin = Instant::now();
    while begin.elapsed() < Duration::from_millis(500) {
        match ground.hear() {
            Some(MavMessage::PARAM_VALUE(value)) if value.param_id.to_str() == Ok(name) => {
                return Some(Ok(value.param_value));
            }
            Some(MavMessage::PARAM_ERROR(error)) => return Some(Err(error.error)),
            _ => {}
        }
    }
    None
}

/// Sends `wish`, which is about the parameter `name`, and returns the answer. As a ground station does, it asks again
/// if nothing comes: the vehicle may not listen yet. `None` if nothing ever comes.
fn answer_to(ground: &mut Ground, wish: &MavMessage, name: &str) -> Option<Answer> {
    let begin = Instant::now();
    let mut asked_again = 0_u32;
    while begin.elapsed() < PATIENCE {
        ground.send(wish);
        if let Some(answer) = next_answer(ground, name) {
            // Each wish has an answer of its own. The others mustn't be taken for those to the next question.
            for _ in 0..asked_again {
                next_answer(ground, name);
            }
            return Some(answer);
        }
        asked_again = asked_again.saturating_add(1);
    }
    None
}

fn read_parameter(ground: &mut Ground, name: &str) -> Answer {
    let wish = MavMessage::PARAM_REQUEST_READ(PARAM_REQUEST_READ_DATA {
        param_index: -1,
        target_system: 1,
        target_component: 1,
        param_id: name.into(),
    });
    answer_to(ground, &wish, name).unwrap()
}

fn wish_for(name: &str, param_value: f32) -> MavMessage {
    MavMessage::PARAM_SET(PARAM_SET_DATA {
        param_value,
        target_system: 1,
        target_component: 1,
        param_id: name.into(),
        ..PARAM_SET_DATA::default()
    })
}

fn set_parameter(ground: &mut Ground, name: &str, param_value: f32) -> Answer {
    answer_to(ground, &wish_for(name, param_value), name).unwrap()
}

#[test]
fn a_ground_station_reads_the_lookahead_and_sets_it_while_the_vehicle_is_disarmed() {
    let (flight, mut ground) = start("parameters");
    let default = read_parameter(&mut ground, "GUID_LOOKAHEAD").unwrap();
    assert!(default > 1.0, "{default}");
    assert_eq!(
        set_parameter(&mut ground, "GUID_LOOKAHEAD", -1.0),
        Err(MavParamError::MAV_PARAM_ERROR_VALUE_OUT_OF_RANGE)
    );
    assert_eq!(read_parameter(&mut ground, "GUID_LOOKAHEAD"), Ok(default));
    let wanted = default * 1.5;
    assert_eq!(set_parameter(&mut ground, "GUID_LOOKAHEAD", wanted), Ok(wanted));
    assert_eq!(read_parameter(&mut ground, "GUID_LOOKAHEAD"), Ok(wanted));
    // The law of this config has no such setting.
    assert_eq!(
        read_parameter(&mut ground, "GUID_GAIN"),
        Err(MavParamError::MAV_PARAM_ERROR_DOES_NOT_EXIST)
    );

    assert_eq!(ground.plan(&round_trip()), MavMissionResult::MAV_MISSION_ACCEPTED);
    ground.arm();
    assert_eq!(
        set_parameter(&mut ground, "GUID_LOOKAHEAD", default),
        Err(MavParamError::MAV_PARAM_ERROR_PERMISSION_DENIED)
    );
    ground.wait_for_the_end();
    // No flight would use it any more. The vehicle is there only for a moment, and may not hear this on a slow computer.
    ground.send(&wish_for("GUID_LOOKAHEAD", default));
    let answer = next_answer(&mut ground, "GUID_LOOKAHEAD");
    assert!(!matches!(answer, Some(Ok(_))), "{answer:?}");
    let mission = flight.join().unwrap().unwrap().mission.unwrap();
    assert_eq!(mission.failsafes, []);
}

#[test]
fn a_flight_that_is_stopped_ends_at_once_and_leaves_its_log() {
    let config = example("qgroundcontrol.toml");
    let pace = config.mavlink.as_ref().unwrap().pace.clone();
    let (flight, mut ground) = start_with(config, "ground_station_stopped");
    assert_eq!(ground.plan(&round_trip()), MavMissionResult::MAV_MISSION_ACCEPTED);
    ground.arm();
    ground.wait_for_position(|position| position.relative_alt > 10_000);
    pace.obey("pause").unwrap();
    pace.obey("stop").unwrap();

    let ended = flight.join().unwrap().unwrap_err();
    let FlightError::EndedBadly { cause, log, .. } = ended else {
        panic!("{ended}");
    };
    assert!(matches!(cause, BadEnd::Stopped), "{cause}");
    assert!(read_log(&log.unwrap()).len() > 1000);
}

#[test]
fn an_extension_stays_for_as_long_as_the_vehicle_does_after_it_is_disarmed() {
    let (flight, mut ground) = start_extended("ground_station_extended");
    assert_eq!(ground.plan(&round_trip()), MavMissionResult::MAV_MISSION_ACCEPTED);
    ground.arm();
    ground.wait_for_the_end();

    let summary = flight.join().unwrap().unwrap();
    let output = Path::new(env!("CARGO_TARGET_TMPDIR")).join("fly/ground_station_extended");
    let log = read_log(&output.join("flight.mcap"));
    let recorded = assert_every_step(&summary, &log);
    let last_event = log.iter().rev().find_map(|item| match item {
        LogItem::Event(event) => Some(event.available_at.0),
        _ => None,
    });
    // The vehicle was still there for 5 s after it was disarmed, and an extension with it.
    assert_eq!(recorded.last().unwrap().saturating_sub(last_event.unwrap()), 5_004_000);
}

#[test]
fn a_fixed_wing_is_launched_once_a_ground_station_has_armed_it() {
    let mut config = example("demo/fixed-wing.toml");
    config.mission = None;
    let brant_cli::config::FlightSource::Simulator { gnss_outage, start, .. } = &mut config.source else {
        panic!("expected simulator source");
    };
    *gnss_outage = None;
    let start = start.as_mut().unwrap();
    (start.latitude_deg, start.longitude_deg) = (f64::from(START.0) / 1e7, f64::from(START.1) / 1e7);
    let (flight, mut ground) = start_with(config, "ground_station_fixed_wing");
    let way = [
        item(0, MavCmd::MAV_CMD_NAV_TAKEOFF, [0.0, 0.0, 60.0]),
        item(1, MavCmd::MAV_CMD_NAV_WAYPOINT, [800.0, 300.0, 100.0]),
        item(2, MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH, [0.0; 3]),
    ];
    assert_eq!(
        ground.plan(&way),
        MavMissionResult::MAV_MISSION_ACCEPTED,
        "{:?}",
        ground.texts
    );
    ground.arm();
    ground.wait_for_mode(2);
    ground.wait_for_the_end();
    let summary = flight.join().unwrap().unwrap();
    assert_eq!(
        modes_of(&summary),
        [Mode::TakeOff, Mode::Mission, Mode::Return, Mode::Land]
    );
}

#[test]
fn a_ground_station_holds_the_vehicle_lets_it_go_on_and_brings_it_back() {
    let (flight, mut ground) = start("ground_station_commands");
    assert_eq!(ground.plan(&round_trip()), MavMissionResult::MAV_MISSION_ACCEPTED);
    ground.arm();
    ground.wait_for_mode(2);
    let forty_meters_north = START.0.saturating_add((40.0 * NORTH).as_());
    ground.wait_for_position(|position| position.lat > forty_meters_north);
    let pause = MavCmd::MAV_CMD_DO_PAUSE_CONTINUE;
    assert_eq!(ground.command(pause, 0.0), MavResult::MAV_RESULT_ACCEPTED);
    ground.wait_for_mode(3);
    assert_eq!(ground.command(pause, 1.0), MavResult::MAV_RESULT_ACCEPTED);
    ground.wait_for_mode(2);
    // In the air, nobody can disarm it.
    let disarm = MavCmd::MAV_CMD_COMPONENT_ARM_DISARM;
    assert_eq!(ground.command(disarm, 0.0), MavResult::MAV_RESULT_TEMPORARILY_REJECTED);
    let come_back = MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH;
    assert_eq!(ground.command(come_back, 0.0), MavResult::MAV_RESULT_ACCEPTED);
    ground.wait_for_mode(4);
    ground.wait_for_the_end();
    let modes = modes_of(&flight.join().unwrap().unwrap());
    let expected = [
        Mode::TakeOff,
        Mode::Mission,
        Mode::Hold,
        Mode::Mission,
        Mode::Return,
        Mode::Land,
    ];
    assert_eq!(modes, expected);
}

/// A corridor of 6 by 2 m with a niche. The robot starts at one end.
const CORRIDOR: &str = r#"
name = "corridor"
start = { north = 0.0, east = 0.0 }
walls = [
    [[-1.0, -1.0], [5.0, -1.0], [5.0, 1.0], [3.0, 1.0], [3.0, 1.5], [2.0, 1.5], [2.0, 1.0], [-1.0, 1.0], [-1.0, -1.0]],
]
way = [[3.5, 0.0]]
"#;

fn drive_in_the_corridor(start: DriveStart, folder: PathBuf) -> DriveConfig {
    let degrees = |scaled: i32| Angle::new::<degree>(f64::from(scaled) / 1e7);
    let origin = LatitudeLongitude {
        latitude: degrees(START.0),
        longitude: degrees(START.1),
    };
    DriveConfig {
        route: DriveRouteConfig::default(),
        mapping: MappingConfig::default(),
        localization: LocalizationConfig::default(),
        manoeuvres: ManoeuvresConfig::default(),
        arming: ArmingConfig::default(),
        failsafe: FailsafeConfig::default(),
        plan: FloorPlan::from_toml(CORRIDOR).unwrap(),
        surroundings: Surroundings::default(),
        origin: Some(Geodetic::new(origin, Length::default()).unwrap()),
        start,
        goals: vec![Vector2::new(0.0, 0.0)],
        zones: Vec::new(),
        lanes: Vec::new(),
        cover: None,
        dock: None,
        mavlink: None,
        signals: None,
        motion: MotionSensors::wheels(),
        gnss_outage: None,
        lidar: LidarConfig::small(),
        seed: 1,
        output: Output::new(folder),
    }
}

/// While somebody else drives it, it finds itself on its map as well, and maps on from there.
#[test]
fn a_robot_that_a_ground_station_commands_goes_on_with_the_record_of_its_map() {
    let before = folder("ground_station_map_before");
    drive::run(&drive_in_the_corridor(DriveStart::EmptyMap, before.clone())).unwrap();
    let start = DriveStart::SavedMap {
        map: before.join("map.record"),
        pose: PlanarPose::default(),
        position_sigma: Length::new::<length::meter>(0.1),
        heading_sigma: Angle::new::<degree>(3.0),
    };
    let after = folder("ground_station_map");
    let mut config = drive_in_the_corridor(start, after.clone());
    config.goals.clear();
    let (mavlink, socket, listen) = link_to(MavlinkConfig::default());
    config.mavlink = Some(mavlink);
    let robot = thread::spawn(move || drive::run(&config).unwrap());

    let mut ground = Ground::new(socket, listen);
    let mission = [
        item(0, MavCmd::MAV_CMD_NAV_TAKEOFF, [0.0, 0.0, 1.0]),
        item(1, MavCmd::MAV_CMD_NAV_WAYPOINT, [3.0, 0.0, 1.0]),
        item(2, MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH, [0.0; 3]),
    ];
    assert_eq!(ground.plan(&mission), MavMissionResult::MAV_MISSION_ACCEPTED);
    ground.arm();
    ground.wait_for_the_end();
    let summary = robot.join().unwrap();
    assert!(summary.is_success(), "{summary}");
    for file in ["map.record", "map.yaml"] {
        assert!(after.join(file).exists(), "{file}: {summary}");
    }
}

type Change = fn(&mut MavlinkConfig);

#[test]
fn settings_of_the_link_that_cannot_work_are_named() {
    let good = example("qgroundcontrol.toml");
    let mission = MissionSource {
        file: "mission.toml".into(),
    };
    let cases: [(Change, &str); 6] = [
        (|link| link.speed = 0.0, "[mavlink]: speed: "),
        (|link| link.listen = "nowhere".to_owned(), "[mavlink]: listen: "),
        (|link| link.address = "[::1]:14550".to_owned(), "[mavlink]: address: "),
        (|link| link.system_id = 0, "[mavlink]: the system id"),
        (
            |link| link.geoid_height_m = f64::NAN,
            "[mavlink]: the height of the sea",
        ),
        (|link| link.loiter_radius_m = -1.0, "[mavlink]: the radius"),
    ];
    for (change, problem) in cases {
        let mut config = good.clone();
        config.output.folder = folder("ground_station_settings");
        let link = config.mavlink.as_mut().unwrap();
        link.listen = "127.0.0.1:0".to_owned();
        change(link);
        let error = fly::run(&config).unwrap_err().to_string();
        assert!(error.starts_with(problem), "{error}");
    }
    let both = FlightConfig {
        mission: Some(mission),
        ..good
    };
    let error = fly::run(&both).unwrap_err().to_string();
    assert!(error.starts_with("[mavlink]: there is a `[mission]` too"), "{error}");
}
