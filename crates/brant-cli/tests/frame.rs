//! `[navigation]` and the flags `--planar` and `--geodetic`: whether `brant fly`, `brant drive` and `brant sail` navigate on the
//! Earth or in a local frame.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

use brant_cli::config::{DriveFile, FlightConfig, FrameKind, PoseSensorConfig, SailConfig};
use brant_cli::fly;
use brant_cli::setup::FileKind;
use strapdown::Geodetic;
use strapdown::uom::si::angle::degree;
use strapdown::uom::si::length::meter;
use strapdown_cli::log::{FlightTruth, LogItem, LogReader};

const PLANAR: &str = "--planar";
const GEODETIC: &str = "--geodetic";

/// Up to 10 m, 15 m to the north, and back. That is high enough for the errors of GNSS.
const HALL: &str = r#"
[[item]]
kind = "take-off"
height_m = 10.0
[[item]]
kind = "waypoint"
north_m = 15.0
east_m = 0.0
height_m = 10.0
[[item]]
kind = "return"
[[item]]
kind = "land"
"#;

/// 15 m to the north, and back.
const HARBOUR: &str = r#"
[[item]]
kind = "take-off"
height_m = 1.0
[[item]]
kind = "waypoint"
north_m = 15.0
east_m = 0.0
height_m = 1.0
[[item]]
kind = "return"
[[item]]
kind = "land"
"#;

/// Two rooms of 4 by 4 m with a door between them.
const TWO_ROOMS: &str = r#"
name = "two rooms"
start = { north = 1.0, east = 1.0 }
walls = [
    [[0.0, 0.0], [4.0, 0.0], [4.0, 8.0], [0.0, 8.0], [0.0, 0.0]],
    [[0.0, 4.0], [1.5, 4.0], [1.5, 4.1], [0.0, 4.1]],
    [[4.0, 4.0], [2.5, 4.0], [2.5, 4.1], [4.0, 4.1]],
]
way = [[2.0, 1.0], [2.0, 6.0], [3.0, 6.0]]
"#;

/// Where the floor plan, the flight or the trip is on the Earth, in degrees and metres.
const PLACE: [f64; 3] = [45.6, 10.65, 112.0];

/// What a flight or a trip needs on the Earth, in `[source]`.
const ON_THE_EARTH: &str = "date = 2026-06-21\n\
     start = { latitude_deg = 45.6, longitude_deg = 10.65, height_m = 112.0, course_deg = 0.0 }\n";
/// The same of a drive, in `[navigation]`.
const FLOOR_PLAN: &str = "origin = { latitude_deg = 45.6, longitude_deg = 10.65, height_m = 112.0 }\n";
/// What a flight or a trip needs in a local frame, in `[navigation]`.
const SEEN: &str = "pose = { kind = \"motion-capture\" }\n";
const ASSIGNED: &str = "start = { north_m = 4.0, east_m = -1.5, heading_deg = 70.0 }\n";

/// The three commands that navigate.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Vehicle {
    Fly,
    Sail,
    Drive,
}
use Vehicle::{Drive, Fly, Sail};

/// What a command did.
struct Done {
    is_success: bool,
    text: String,
    error: String,
    log: PathBuf,
}

impl Vehicle {
    const fn command(self) -> &'static str {
        match self {
            Fly => "fly",
            Sail => "sail",
            Drive => "drive",
        }
    }

    const fn log(self) -> &'static str {
        match self {
            Fly => "flight.mcap",
            Sail => "sail.mcap",
            Drive => "drive.mcap",
        }
    }

    /// What stands in the file above all sections of the vehicle, and in `[source]`.
    fn file(self, folder: &Path, source: &str, more: &str) -> String {
        let seed = "[source]\nkind = \"simulator\"\nseed = 1\n";
        let parts =
            "[estimator]\nkind = \"ekf\"\nbaro = true\nmag = true\n[guidance]\nkind = \"line-of-sight\"\n[mission]\n";
        let folder = folder.display();
        let rest = match self {
            Fly => format!(
                "[vehicle]\nkind = \"multirotor\"\n[controller]\nkind = \"geometric\"\n{parts}file = \"{folder}/mission.toml\"\n"
            ),
            Sail => format!("[vehicle]\nkind = \"two-propellers\"\n{parts}file = \"{folder}/mission.toml\"\n"),
            Drive => format!(
                "rooms = \"{folder}/rooms.toml\"\n{source}[vehicle]\nkind = \"differential-drive\"\n\
                 [[goal]]\nnorth_m = 1.0\neast_m = 2.0\n"
            ),
        };
        let source = if self == Drive { "" } else { source };
        format!("{seed}{source}{rest}[output]\nfolder = \"{folder}/out\"\n{more}")
    }

    /// Runs the command with a config that has these lines in `[source]`, and `more` at its end.
    fn run(self, name: &str, source: &str, more: &str, flags: &[&str]) -> Done {
        let folder = folder(&format!("{}_{name}", self.command()));
        let config = folder.join("config.toml");
        fs::write(&config, self.file(&folder, source, more)).unwrap();
        let mission = if self == Sail { HARBOUR } else { HALL };
        fs::write(folder.join("mission.toml"), mission).unwrap();
        fs::write(folder.join("rooms.toml"), TWO_ROOMS).unwrap();
        let output = Command::new(env!("CARGO_BIN_EXE_brant"))
            .arg(self.command())
            .arg(&config)
            .args(flags)
            .output()
            .unwrap();
        Done {
            is_success: output.status.success(),
            text: String::from_utf8(output.stdout).unwrap(),
            error: String::from_utf8(output.stderr).unwrap(),
            log: folder.join("out").join(self.log()),
        }
    }

    /// Its own frame if nobody says which.
    const fn usual(self) -> FrameKind {
        match self {
            Drive => FrameKind::Local,
            Fly | Sail => FrameKind::Geodetic,
        }
    }

    /// What it needs on the Earth: lines of `[source]`, and lines of `[navigation]`.
    const fn for_the_earth(self) -> [&'static str; 2] {
        match self {
            Drive => ["", FLOOR_PLAN],
            Fly | Sail => [ON_THE_EARTH, ""],
        }
    }

    /// What it needs in a local frame.
    const fn for_a_room(self) -> [&'static str; 2] {
        match self {
            Drive => ["", ""],
            Fly | Sail => ["", SEEN],
        }
    }

    /// What it needs in either. The file is good for both frames.
    fn for_both(self) -> [String; 2] {
        let (earth, room) = (self.for_the_earth(), self.for_a_room());
        [0, 1].map(|part| format!("{}{}", earth[part], room[part]))
    }
}

/// A new empty folder for the files of one test.
fn folder(name: &str) -> PathBuf {
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join("frame").join(name);
    if folder.exists() {
        fs::remove_dir_all(&folder).unwrap();
    }
    fs::create_dir_all(&folder).unwrap();
    folder
}

fn truth(log: &Path) -> Vec<FlightTruth> {
    let items = LogReader::open(log).unwrap().map(|record| record.unwrap().item);
    items
        .filter_map(|item| match item {
            LogItem::Truth(truth) => Some(truth),
            _ => None,
        })
        .collect()
}

/// Fails unless the command came to its end in this frame, and the log says so: its truth begins at `PLACE` or near the origin.
fn assert_went_well(vehicle: Vehicle, done: &Done, frame: FrameKind) {
    assert!(done.is_success, "{vehicle:?} {frame:?}: {}{}", done.text, done.error);
    let is_local = LogReader::open(&done.log).unwrap().is_local();
    assert_eq!(is_local, frame == FrameKind::Local, "{vehicle:?}");
    let truth = truth(&done.log);
    let (first, last) = (truth[0].state.position, truth.last().unwrap().state.position);
    match frame {
        FrameKind::Local => assert!(first.norm().get::<meter>() < 10.0),
        FrameKind::Geodetic => {
            let place = Geodetic::from_ecef(&first).unwrap();
            let [latitude, longitude, height] = PLACE;
            assert!((place.latitude().get::<degree>() - latitude).abs() < 1e-4);
            assert!((place.longitude().get::<degree>() - longitude).abs() < 1e-4);
            assert!((place.height().get::<meter>() - height).abs() < 1.0);
        }
    }
    let way = (last - first).norm().get::<meter>();
    let farthest = if vehicle == Sail { 5.0 } else { 3.0 };
    assert!(way < farthest, "{vehicle:?} {frame:?}: it ended {way} m from its start");
}

fn section(frame: &str, lines: &str) -> String {
    format!("[navigation]\n{frame}{lines}")
}

/// A robot is in a room, and aircraft and boats are on the Earth, if nobody says anything.
#[test]
fn without_a_section_each_command_has_its_own_frame() {
    for vehicle in [Fly, Sail, Drive] {
        let source = if vehicle == Drive { "" } else { ON_THE_EARTH };
        let done = vehicle.run("default", source, "", &[]);
        assert_went_well(vehicle, &done, vehicle.usual());
        assert_eq!(done.error, "");
        // The file that says it itself, and the flag, change nothing.
        let said = match vehicle.usual() {
            FrameKind::Local => ["frame = \"local\"\n", PLANAR],
            FrameKind::Geodetic => ["frame = \"geodetic\"\n", GEODETIC],
        };
        let log = fs::read(&done.log).unwrap();
        for (name, more, flags) in [
            ("said", section(said[0], ""), &[][..]),
            ("asked", String::new(), &said[1..]),
        ] {
            let other = vehicle.run(name, source, &more, flags);
            assert_eq!(other.error, "", "{vehicle:?} {name}");
            assert!(fs::read(&other.log).unwrap() == log, "{vehicle:?} {name}");
        }
    }
}

/// The value in the file counts, and a flag wins over it.
#[test]
fn a_flag_wins_over_the_frame_of_the_file() {
    let cases = [
        ("local", "", FrameKind::Local),
        ("local", PLANAR, FrameKind::Local),
        ("local", GEODETIC, FrameKind::Geodetic),
        ("geodetic", "", FrameKind::Geodetic),
        ("geodetic", PLANAR, FrameKind::Local),
        ("geodetic", GEODETIC, FrameKind::Geodetic),
    ];
    for vehicle in [Fly, Sail, Drive] {
        for (number, (stated, flag, frame)) in cases.into_iter().enumerate() {
            // Without a flag, a file for the Earth has nothing of a room.
            let [source, lines] = if (stated, flag) == ("geodetic", "") {
                vehicle.for_the_earth().map(str::to_owned)
            } else {
                vehicle.for_both()
            };
            let more = section(&format!("frame = \"{stated}\"\n"), &lines);
            let flags: Vec<_> = (!flag.is_empty()).then_some(flag).into_iter().collect();
            let done = vehicle.run(&format!("value_{number}"), &source, &more, &flags);
            assert_went_well(vehicle, &done, frame);
        }
    }
}

#[test]
fn both_flags_together_are_refused() {
    for vehicle in [Fly, Sail, Drive] {
        let [source, lines] = vehicle.for_both();
        let done = vehicle.run("both", &source, &section("", &lines), &[PLANAR, GEODETIC]);
        assert!(!done.is_success);
        for word in [PLANAR, GEODETIC, "cannot be used with"] {
            assert!(done.error.contains(word), "{}", done.error);
        }
    }
}

/// The same settings give the same files, in the frame that isn't the usual one, too.
#[test]
fn a_second_run_in_the_other_frame_gives_the_same_bytes() {
    for vehicle in [Fly, Sail, Drive] {
        let ([source, lines], flag) = match vehicle {
            Drive => (vehicle.for_the_earth(), GEODETIC),
            Fly | Sail => (vehicle.for_a_room(), PLANAR),
        };
        let log = |name| fs::read(vehicle.run(name, source, &section("", lines), &[flag]).log).unwrap();
        assert!(log("once") == log("twice"), "{vehicle:?}");
    }
}

/// What a file has for the other frame isn't used, and the command says so.
#[test]
fn what_is_only_for_the_other_frame_is_named_when_it_is_left_out() {
    for (vehicle, flag, expected) in [
        (Fly, PLANAR, ["`[source.start]`", "`date`"]),
        (Sail, PLANAR, ["`[source.start]`", "`date`"]),
        (Fly, GEODETIC, ["`[navigation.pose]`", "`[navigation.start]`"]),
        (Sail, GEODETIC, ["`[navigation.pose]`", "`[navigation.start]`"]),
        (Drive, PLANAR, ["`[navigation.origin]`", "on the Earth"]),
        (Drive, GEODETIC, ["`[navigation.start]`", "local frame"]),
    ] {
        let [source, lines] = vehicle.for_both();
        let start = match vehicle {
            Drive => "start = { north_m = 1.0, east_m = 2.0, heading_deg = 0.0 }\n",
            Fly | Sail => ASSIGNED,
        };
        let done = vehicle.run("unused", &source, &section("", &format!("{lines}{start}")), &[flag]);
        assert!(done.is_success, "{vehicle:?} {flag}: {}", done.error);
        assert!(done.error.starts_with("warning: "), "{}", done.error);
        for word in expected {
            assert!(done.error.contains(word), "{vehicle:?} {flag}: {}", done.error);
        }
    }
}

/// Fails unless the command refuses a config with these lines in `[source]` and `more` at its end before it moves. The error has to have
/// all of the `words`, which have a `|` between them, and it never has a name that only the code knows.
fn assert_refused(vehicle: Vehicle, source: &str, more: &str, flag: &str, words: &str) {
    let name = format!(
        "refused_{}",
        words.replace(|letter: char| !letter.is_alphanumeric(), "_")
    );
    let flags: Vec<_> = (!flag.is_empty()).then_some(flag).into_iter().collect();
    let done = vehicle.run(&name, source, more, &flags);
    assert!(!done.is_success, "{words}: {}", done.text);
    for word in words.split('|') {
        assert!(done.error.contains(word), "{word}: {}", done.error);
    }
    assert!(!done.error.contains("local_frame"), "{}", done.error);
    assert!(!done.log.exists(), "{words}");
}

const LOCAL: &str = "frame = \"local\"\n";
const ON_EARTH: &str = "frame = \"geodetic\"\n";

/// Whatever a frame needs, the error says how it is written.
#[test]
fn what_is_missing_is_named() {
    let (day, place) = ON_THE_EARTH.split_once('\n').unwrap();
    for vehicle in [Fly, Sail] {
        assert_refused(vehicle, "", "", "", "[source.start]|latitude_deg|--planar");
        assert_refused(vehicle, &format!("{day}\n"), "", "", "[source.start]|height_m");
        assert_refused(vehicle, place, "", "", "[source]|date|2026-06-21");
        let room = section(LOCAL, SEEN);
        assert_refused(vehicle, "", &room, GEODETIC, "[source.start]|longitude_deg");
    }
    assert_refused(Drive, "", "", GEODETIC, "[navigation.origin]|latitude_deg|--planar");
    assert_refused(
        Drive,
        "",
        &section(ON_EARTH, ""),
        "",
        "[navigation.origin]|longitude_deg",
    );
}

/// Nothing is missing then: the vehicle goes by its motion for as long as that is good enough.
#[test]
fn a_vehicle_whose_position_nothing_shows_sets_out_with_a_warning() {
    let not_told = ASSIGNED.replace(" }", ", assigned = false }");
    for vehicle in [Fly, Sail] {
        for (name, source, more, flags) in [
            ("on_a_plane", ON_THE_EARTH, String::new(), vec![PLANAR]),
            ("assigned", "", section(LOCAL, ASSIGNED), vec![]),
            ("not_assigned", "", section(LOCAL, &not_told), vec![]),
        ] {
            let done = vehicle.run(&format!("unseen_{name}"), source, &more, &flags);
            assert!(done.is_success, "{vehicle:?} {name}: {}", done.error);
            assert!(
                done.error.contains("[navigation.pose]"),
                "{vehicle:?} {name}: {}",
                done.error
            );
        }
    }
}

/// Without a flag, nothing is left out in silence: a file that says two things has to be put right.
#[test]
fn what_only_the_other_frame_has_is_refused() {
    let both = format!("{SEEN}{ASSIGNED}");
    let chosen = "`[navigation.pose]`|frame = \"local\"|--planar";
    for vehicle in [Fly, Sail] {
        assert_refused(vehicle, ON_THE_EARTH, &section(ON_EARTH, SEEN), "", chosen);
        assert_refused(
            vehicle,
            ON_THE_EARTH,
            &section("", &both),
            "",
            "`[navigation.start]`, `[navigation.pose]`",
        );
        for frame in [LOCAL, ON_EARTH] {
            let more = section(frame, FLOOR_PLAN);
            assert_refused(vehicle, ON_THE_EARTH, &more, "", "[navigation.origin]|[source.start]");
        }
        let more = section(LOCAL, SEEN);
        let source = "gnss_outage = { begin_s = 1.0, duration_s = 1.0 }\n";
        assert_refused(vehicle, source, &more, "", "[source]|gnss_outage|local frame|Remove");
        let more = format!("{more}[sensors.imu]\n[sensors.gnss]\n");
        assert_refused(vehicle, "", &more, "", "[sensors]|gnss|local frame|Remove");
        let more = format!("{}[arming]\nmost_imu_noise = 5.0\n", section(LOCAL, SEEN));
        assert_refused(vehicle, "", &more, "", "[arming]|most_imu_noise|[estimator]");
    }
    let more = section(ON_EARTH, &format!("{FLOOR_PLAN}{ASSIGNED}"));
    assert_refused(Drive, "", &more, "", "`[navigation.start]`|frame = \"local\"");
}

/// A robot has its lidar in both frames, so no other frame would help.
#[test]
fn a_drive_has_no_use_for_what_shows_others_their_place() {
    let outage = |key| format!("{key} = {{ begin_s = 1.0, duration_s = 1.0 }}\n");
    for (name, lines, words) in [
        ("pose", SEEN.to_owned(), "[navigation.pose]|lidar|Remove it"),
        (
            "pose_outage",
            outage("pose_outage"),
            "[navigation]|pose_outage|lidar|Remove it",
        ),
        (
            "height_outage",
            outage("height_outage"),
            "[navigation]|height_outage|lidar|Remove it",
        ),
    ] {
        for (stated, flag) in [("", ""), (ON_EARTH, ""), ("", GEODETIC), (ON_EARTH, PLANAR)] {
            let more = section(stated, &format!("{FLOOR_PLAN}{lines}"));
            assert_refused(Drive, "", &more, flag, words);
            let done = Drive.run(
                &format!("no_use_{name}"),
                "",
                &more,
                &[flag][usize::from(flag.is_empty())..],
            );
            assert!(!done.error.contains("only a local frame has"), "{}", done.error);
            assert!(!done.error.contains("--planar"), "{}", done.error);
        }
    }
}

/// Without a start on the Earth, another frame is only an answer for what can move in it.
#[test]
fn a_local_frame_is_only_suggested_where_it_works() {
    let folder = folder("suggested");
    let path = folder.join("config.toml");
    fs::write(folder.join("mission.toml"), HALL).unwrap();
    let mission = format!("[mission]\nfile = \"{}/mission.toml\"\n", folder.display());
    let leg = "[[leg]]\nkind = \"line\"\nnorth_m = 9.0\neast_m = 0.0\nheight_m = 9.0\nspeed_m_s = 1.0\n";
    let flight = Fly.file(&folder, "date = 2026-06-21\n", "");
    let trip = Sail.file(&folder, "date = 2026-06-21\n", "");
    let gnss = "[sensors.imu]\n[sensors.gnss]\n";
    for (command, file, is_suggested) in [
        ("fly", flight.clone(), true),
        ("sail", trip.clone(), true),
        ("budget", flight.clone(), false),
        ("fly", flight.replace("\"multirotor\"", "\"fixed-wing\""), false),
        ("fly", flight.replace(&mission, leg), false),
        ("fly", flight.replace(&mission, "[mavlink]\n"), true),
        ("fly", format!("{flight}{gnss}"), false),
        ("sail", format!("{trip}{gnss}"), false),
        ("fly", format!("{flight}[arming]\nmost_imu_noise = 5.0\n"), false),
    ] {
        fs::write(&path, &file).unwrap();
        let mut run = Command::new(env!("CARGO_BIN_EXE_brant"));
        if command == "budget" {
            run.arg("doctor");
        }
        let output = run.arg(command).arg(&path).output();
        let error = String::from_utf8(output.unwrap().stderr).unwrap();
        assert!(
            error.contains("[source.start]") && error.contains("latitude_deg"),
            "{error}"
        );
        assert_eq!(error.contains("--planar"), is_suggested, "{command}: {error}\n{file}");
        assert_eq!(error.contains("frame = \"local\""), is_suggested, "{error}");
    }
}

/// The map says where the robot stands on it, so the start can't be somewhere else.
#[test]
fn a_robot_has_one_start() {
    let start = "start = { north_m = 1.0, east_m = 1.0, heading_deg = 0.0 }\n";
    let map = "[map]\nfile = \"map.yaml\"\nnorth_m = 1.0\neast_m = 1.0\nheading_deg = 0.0\n";
    let more = format!("{}{map}", section("", start));
    assert_refused(Drive, "", &more, "", "[navigation.start]|`[map]`|remove one");
}

#[test]
fn a_value_that_cant_be_is_refused() {
    let refuse = |vehicle, lines: &str, words: &str| assert_refused(vehicle, "", &section(LOCAL, lines), "", words);
    refuse(
        Drive,
        "start = { north_m = 4.0, east_m = 3.0, heading_deg = 0.0 }",
        "[navigation.start]|wall",
    );
    let start = "start = { north_m = 1.0, east_m = 3.0, heading_deg = 0.0";
    refuse(
        Drive,
        &format!("{start}, ground_m = 1.0 }}"),
        "[navigation.start]|ground_m",
    );
    refuse(
        Drive,
        &format!("{start}, assigned = false }}"),
        "[navigation.start]|assigned",
    );
    for (start, words) in [
        ("north_m = nan, east_m = 3.0, heading_deg = 0.0", "north_m|100000"),
        ("north_m = 200000, east_m = 3.0, heading_deg = 0.0", "north_m|100000"),
        ("north_m = 1.0, east_m = -1e300, heading_deg = 0.0", "east_m|100000"),
        // Each is within the limit, and both together are 113 km away.
        (
            "north_m = 80000, east_m = -80000, heading_deg = 0.0",
            "north_m|east_m|100000",
        ),
        ("north_m = 1.0, east_m = 3.0, heading_deg = 1e18", "heading_deg|360"),
    ] {
        let words = format!("[navigation.start]|{words}");
        for vehicle in [Drive, Fly, Sail] {
            let pose = vehicle.for_a_room()[1];
            refuse(vehicle, &format!("{pose}start = {{ {start} }}"), &words);
        }
    }
    let start = format!("{SEEN}start = {{ north_m = nan, east_m = 0.0, heading_deg = 0.0 }}");
    let outage = format!("{SEEN}pose_outage = {{ begin_s = 1.0, duration_s = -1.0 }}");
    for vehicle in [Fly, Sail] {
        refuse(vehicle, &start, "[navigation.start]|north_m");
        refuse(vehicle, "pose = { kind = \"radar\" }", "radar|motion-capture");
        refuse(
            vehicle,
            "pose = { kind = \"tags\", position_m = 0.0 }",
            "[navigation.pose]|position_m",
        );
        refuse(vehicle, &outage, "[navigation]|pose_outage.duration_s");
        assert_refused(
            vehicle,
            "",
            "[navigation]\nframe = \"flat\"\n",
            "",
            "flat|local|geodetic",
        );
    }
    for (origin, words) in [
        (
            "latitude_deg = 95.0, longitude_deg = 0.0, height_m = 0.0",
            "[navigation.origin]|latitude_deg|-90",
        ),
        (
            "latitude_deg = 5.0, longitude_deg = 0.0, height_m = 1e6",
            "[navigation.origin]|height_m",
        ),
    ] {
        let more = section(ON_EARTH, &format!("origin = {{ {origin} }}"));
        assert_refused(Drive, "", &more, "", words);
    }
}

/// What a flight can't do there, whatever the section says.
#[test]
fn a_flight_in_a_local_frame_refuses_what_is_only_on_the_earth() {
    let folder = folder("fly_refuses");
    let path = folder.join("config.toml");
    fs::write(folder.join("mission.toml"), HALL).unwrap();
    let good = Fly.file(&folder, "", &section("frame = \"local\"\n", SEEN));
    let mission = format!("[mission]\nfile = \"{}/mission.toml\"\n", folder.display());
    let leg = "[[leg]]\nkind = \"line\"\nnorth_m = 1.0\neast_m = 0.0\nheight_m = 1.0\nspeed_m_s = 1.0\n";
    for (command, file, words) in [
        (
            "fly",
            good.replace("\"multirotor\"", "\"fixed-wing\""),
            ["[vehicle]", "multirotor"],
        ),
        ("fly", good.replace(&mission, leg), ["[[leg]]", "local frame"]),
        (
            "fly",
            good.replace(
                &mission,
                "[mavlink.odometry]\nlatitude_deg = 45.0\nlongitude_deg = 10.0\nheight_m = 0.0\n",
            ),
            ["[mavlink.odometry]", "local frame"],
        ),
        (
            "fly",
            good.replace(&mission, "[mavlink.odometry]\nlatitude_deg = 45.0\n"),
            ["[mavlink.odometry]", "all three or none"],
        ),
        (
            "fly",
            good.replace(
                "kind = \"simulator\"\nseed = 1",
                "kind = \"recording\"\npath = \"room.mcap\"",
            ),
            ["navigation frame", "simulation"],
        ),
        ("fly", good.replace(&mission, ""), ["[mission]", "[mavlink]"]),
        (
            "fly",
            good.replace(&mission, &format!("{mission}[mavlink]\n")),
            ["[mavlink]", "one or the other"],
        ),
        ("budget", good, ["[navigation]", "budget"]),
    ] {
        fs::write(&path, file).unwrap();
        let mut run = Command::new(env!("CARGO_BIN_EXE_brant"));
        if command == "budget" {
            run.arg("doctor");
        }
        let output = run.arg(command).arg(&path).output();
        let error = String::from_utf8(output.unwrap().stderr).unwrap();
        assert!(words.iter().all(|word| error.contains(word)), "{error}");
    }
}

/// A drive without a config file has no place for the origin.
#[test]
fn a_drive_without_a_file_says_what_it_needs_on_the_earth() {
    let folder = folder("no_file");
    let run = |flag| {
        let output = Command::new(env!("CARGO_BIN_EXE_brant"))
            .args(["drive", "--to", "7.5,9.5", flag, "--output"])
            .arg(&folder)
            .output();
        output.unwrap()
    };
    let refused = String::from_utf8(run(GEODETIC).stderr).unwrap();
    assert!(
        refused.contains("[navigation.origin]") && refused.contains("config file"),
        "{refused}"
    );
    assert!(run(PLANAR).status.success());
}

/// The robot stands there, and knows it. It goes to its goal on the same floor plan.
#[test]
fn a_robot_starts_where_the_section_says() {
    let start = "start = { north_m = 1.0, east_m = 3.0, heading_deg = 45.0 }\n";
    let done = Drive.run("start", "", &section("", start), &[]);
    assert!(done.is_success, "{}{}", done.text, done.error);
    let [north, east, _] = truth(&done.log)[0].state.position.get::<meter>().into();
    assert!(
        (north - 1.0).abs() < 0.01 && (east - 3.0).abs() < 0.01,
        "{north} {east}"
    );
}

/// Near a pole, north is another way a few metres further on. The robot steers by its floor plan, so it drives as anywhere else.
#[test]
fn a_robot_drives_at_the_poles_as_anywhere_else() {
    let seconds = |name: &str, latitude: &str, longitude: &str| {
        let place = format!("origin = {{ latitude_deg = {latitude}, longitude_deg = {longitude}, height_m = 0.0 }}\n");
        let done = Drive.run(name, "", &section(ON_EARTH, &place), &[]);
        assert!(done.is_success, "{latitude}: {}{}", done.text, done.error);
        let truth = truth(&done.log);
        truth.last().unwrap().time.as_seconds()
    };
    let usual = seconds("usual_place", "45.6", "10.65");
    for (name, latitude, longitude) in [
        ("north_pole", "90.0", "0.0"),
        ("north_pole_east", "90.0", "120.0"),
        ("near_the_pole", "89.99999", "0.0"),
        ("south_pole", "-90.0", "0.0"),
    ] {
        let taken = seconds(name, latitude, longitude);
        assert!(
            (taken - usual).abs() < 0.5,
            "{name}: {taken} s, and {usual} s elsewhere"
        );
    }
}

/// The map of a drive in a room is good for one on the Earth, because it counts from the same origin.
#[test]
fn a_robot_on_the_earth_can_have_a_map() {
    let first = Drive.run("map_first", "", "", &[]);
    assert!(first.is_success);
    let map = first.log.with_file_name("map.yaml");
    // From the pole, every way is south, but the robot drives by its map.
    let pole = "origin = { latitude_deg = 90.0, longitude_deg = 0.0, height_m = 0.0 }\n";
    for (name, place) in [("map_then", FLOOR_PLAN), ("map_at_the_pole", pole)] {
        let more = format!(
            "{}[map]\nfile = \"{}\"\nnorth_m = 1.05\neast_m = 0.95\nheading_deg = 3.0\n",
            section(ON_EARTH, place),
            map.display()
        );
        let done = Drive.run(name, "", &more, &[]);
        assert!(done.is_success, "{name}: {}{}", done.text, done.error);
        assert!(done.text.contains("found itself"), "{name}: {}", done.text);
        if place == FLOOR_PLAN {
            assert_went_well(Drive, &done, FrameKind::Geodetic);
        }
    }
}

/// The presets are those of the code, and a number that is stated wins.
#[test]
fn a_source_of_poses_is_named_or_described() {
    let folder = folder("presets");
    let path = folder.join("config.toml");
    let pose = |kind: &str| {
        let lines = format!("pose = {{ kind = {kind} }}\nheight_outage = {{ begin_s = 9.0, duration_s = 1.0 }}\n");
        fs::write(&path, Fly.file(&folder, "", &section("frame = \"local\"\n", &lines))).unwrap();
        let frame = FlightConfig::read(&path).unwrap().local_frame.unwrap();
        assert_eq!((frame.is_assigned, frame.height_outage.unwrap().begin_s), (false, 9.0));
        frame.pose.unwrap()
    };
    assert_eq!(pose("\"motion-capture\""), PoseSensorConfig::motion_capture());
    assert_eq!(pose("\"tags\""), PoseSensorConfig::tags());
    assert_eq!(pose("\"flat-lidar\""), PoseSensorConfig::flat_lidar());
    let described = PoseSensorConfig {
        position_m: 0.1,
        heading_deg: 2.0,
        shows_height: false,
        interval_s: 0.5,
        delay_s: 0.2,
    };
    let numbers = "position_m = 0.1, heading_deg = 2.0, shows_height = false, interval_s = 0.5, delay_s = 0.2";
    assert_eq!(pose(&format!("\"tags\", {numbers}")), described);
}

/// Over furniture, such a vehicle climbs. So nobody chooses that without being told.
#[test]
fn a_height_from_one_sensor_alone_brings_a_warning() {
    let lidar = "pose = { kind = \"flat-lidar\" }\n";
    for (name, pose, sensors, expected) in [
        ("range", lidar, "[sensors.range]\n", Some("table")),
        ("baro", lidar, "[sensors.baro]\n", Some("weather")),
        ("two", lidar, "[sensors.range]\n[sensors.baro]\n", None),
        ("seen", SEEN, "[sensors.range]\n", None),
        ("usual", lidar, "", None),
    ] {
        let imu = if sensors.is_empty() { "" } else { "[sensors.imu]\n" };
        let more = format!("{}{imu}{sensors}", section("frame = \"local\"\n", pose));
        let done = Fly.run(&format!("height_{name}"), "", &more, &[]);
        match expected {
            Some(word) => assert!(
                done.error.starts_with("warning: ")
                    && done.error.contains(word)
                    && done.error.contains("Sources of positions"),
                "{name}: {}",
                done.error
            ),
            None => assert_eq!(done.error, "", "{name}"),
        }
    }
}

/// `brant fly examples/...` and its like, in the frame that the example is for.
#[test]
fn the_examples_of_local_frames_can_be_read() {
    let examples = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples");
    let flight = FlightConfig::read(&examples.join("room.toml")).unwrap();
    let trip = SailConfig::read(&examples.join("harbour.toml")).unwrap();
    assert!(flight.local_frame.is_some() && trip.local_frame.is_some());
    assert!(matches!(
        flight.source,
        brant_cli::config::FlightSource::Simulator { start: None, .. }
    ));
    let (drive, unused) = DriveFile::read_in(&examples.join("drive.toml"), Some(FrameKind::Local)).unwrap();
    assert_eq!((drive.navigation.frame, unused), (Some(FrameKind::Local), None));
}

/// `[arming]` isn't for legs. A default that is written out says nothing new, so files that have it still fly.
#[test]
fn legs_take_the_default_of_the_noise_written_out() {
    let template = FileKind::Flight.template();
    let with = |noise: &str| {
        let text = template.replace("#most_imu_noise = 5.0", &format!("most_imu_noise = {noise}"));
        fly::check(&toml::from_str::<FlightConfig>(&text).unwrap())
    };
    with("5.0").unwrap();
    assert!(with("4.0").unwrap_err().to_string().contains("[arming]"));
}
