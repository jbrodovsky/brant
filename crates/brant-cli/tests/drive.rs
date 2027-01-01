//! `brant drive`: a robot maps rooms and drives through them, and what it says if it can't.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::path::{Path, PathBuf};
use std::process::{self, Command};

use brant::devices::{PrintedTag, TagCamera, TagCameraConfig};
use brant::map::{Mapper, MapperConfig, PoseHistory};
use brant::route::Reason;
use brant::route::{Lane, Traffic};
use brant::tags::{Camera, DetectorConfig, Locator, LocatorConfig, Mounting, Picture, Tag, find_tags};
use brant::world::{FloorPlan, LidarConfig, LidarRobot, MotionSensors, Seen, Surroundings, navigator, position};
use brant_cli::config::{
    ArmingConfig, DriveFile, DriveRouteConfig, DriveSource, FailsafeConfig, LocalizationConfig, ManoeuvresConfig,
    MapConfig, MappingConfig, MavlinkConfig, Output, PlaceConfig,
};
use brant_cli::drive::{
    Area, DriveConfig, DriveError, DriveStart, DriveSummary, ScanRecord, Stopped, Sweep, run, run_extended, run_with,
};
use brant_cli::extension::{
    Cause, Extended, Extension, ExtensionSummary, Participant, Record, RunKind, RunStart, Step, Table,
};
use brant_cli::scene::SceneRecord;
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::angle::degree;
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length::{centimeter, meter};
use strapdown::{
    Estimator, Geodetic, LatitudeLongitude, Ltp, Micros, Outcome, PlanarPose, Position, RollPitchHeading, SensorEvent,
    SensorSample, SourceId, TangentPlane, Vec3,
};
use strapdown_cli::log::{LogItem, LogReader};
use strapdown_physics::Seed;

/// Two rooms of 4 by 4 m with a door between them, and in the second a closet that nobody can get into.
const TWO_ROOMS: &str = r#"
name = "two rooms"
start = { north = 1.0, east = 1.0 }
walls = [
    [[0.0, 0.0], [4.0, 0.0], [4.0, 8.0], [0.0, 8.0], [0.0, 0.0]],
    [[0.0, 4.0], [1.5, 4.0], [1.5, 4.1], [0.0, 4.1]],
    [[4.0, 4.0], [2.5, 4.0], [2.5, 4.1], [4.0, 4.1]],
    [[0.0, 6.4], [1.6, 6.4], [1.6, 8.0]],
]
way = [[2.0, 1.0], [2.0, 6.0], [3.0, 6.0]]
"#;

/// The robot sees into the closet through a gap of 20 cm, but is wider than that.
fn with_a_gap_in_the_closet() -> String {
    let wall = "[[0.0, 6.4], [1.6, 6.4], [1.6, 8.0]]";
    let gap = "[[0.0, 6.4], [1.6, 6.4], [1.6, 7.1]], [[1.6, 7.3], [1.6, 8.0]]";
    TWO_ROOMS.replace(wall, gap).replace("[3.0, 6.0]]", "[2.0, 7.5]]")
}

/// A new empty folder for the output of one test.
fn folder(name: &str) -> PathBuf {
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join("drive").join(name);
    if folder.exists() {
        fs::remove_dir_all(&folder).unwrap();
    }
    folder
}

fn drive(plan: &str, goals: &[[f64; 2]], output: &Path) -> DriveConfig {
    DriveConfig {
        route: DriveRouteConfig::default(),
        mapping: MappingConfig::default(),
        localization: LocalizationConfig::default(),
        manoeuvres: ManoeuvresConfig::default(),
        arming: ArmingConfig::default(),
        failsafe: FailsafeConfig::default(),
        plan: FloorPlan::from_toml(plan).unwrap(),
        surroundings: Surroundings::default(),
        origin: None,
        start: DriveStart::EmptyMap,
        goals: goals.iter().copied().map(Vector2::from).collect(),
        zones: Vec::new(),
        lanes: Vec::new(),
        cover: None,
        dock: None,
        mavlink: None,
        motion: MotionSensors::wheels(),
        gnss_outage: None,
        lidar: LidarConfig::small(),
        seed: 1,
        signals: None,
        output: Output::new(output.to_owned()),
    }
}

/// Whether this says where the robot is, and not how it moves.
fn is_fix(sample: &SensorSample) -> bool {
    matches!(sample, SensorSample::Position(_) | SensorSample::Heading(_))
}

#[test]
fn it_maps_two_rooms_and_drives_where_it_is_told() {
    let folder = folder("two-rooms");
    let summary = run(&drive(TWO_ROOMS, &[[1.0, 1.0], [3.0, 7.0]], &folder)).unwrap();
    assert!(summary.is_success(), "{summary}");
    assert_eq!(summary.goals.len(), 2);
    for goal in &summary.goals {
        assert!(goal.off.get::<centimeter>() < 10.0, "{summary}");
    }
    assert!(summary.nearest.get::<meter>() < 0.5, "a door of 1 m: {summary}");
    let plot = fs::read_to_string(folder.join("track.svg")).unwrap();
    assert_eq!(plot.matches("<circle").count(), 2);
    assert!(folder.join("map.yaml").exists() && folder.join("map.pgm").exists());
}

/// After its goal in the second of the two rooms, it sweeps the first half of that, up to the closet.
#[test]
fn it_sweeps_the_floor_of_its_config() {
    let folder = folder("cover");
    let area = Area::new(
        [[0.0, 4.1], [0.0, 6.4], [4.0, 6.4], [4.0, 4.1]]
            .map(Vector2::from)
            .to_vec(),
    )
    .unwrap();
    let mut config = drive(TWO_ROOMS, &[[2.0, 5.2]], &folder);
    config.cover = Some(Sweep {
        tool: Length::new::<centimeter>(20.0),
        area: Some(area),
    });
    let mut way = Vec::new();
    let summary = run_with(&config, |robot, seen| {
        way.push((robot.now(), position(&robot.pose())));
        seen
    });
    let summary = summary.unwrap();
    assert!(summary.is_success(), "{summary}");
    let floor = summary.floor.as_ref().unwrap();
    assert!(floor.is_finished && floor.done > 0.97, "{summary}");
    assert!(
        summary.to_string().contains("Its tool of 20 cm was over 9"),
        "{summary}"
    );
    way.retain(|(now, _)| *now > summary.goals[0].end && *now < floor.end);
    assert!(
        way.iter().all(|(_, place)| (4.1..6.4).contains(&place.y)),
        "it stays there"
    );
    // By the truth, and not by its map: what is 30 cm from the walls and the edge.
    let steps = |from: f64, to: f64| {
        (0..)
            .map(move |step| from + 0.05 * f64::from(step))
            .take_while(move |at| *at < to)
    };
    let missed = steps(0.3, 3.7).flat_map(|north| steps(4.4, 6.1).map(move |east| Vector2::new(north, east)));
    let missed = missed.filter(|spot| way.iter().all(|(_, place)| (place - spot).norm() > 0.1));
    let missed: Vec<_> = missed.collect();
    assert!(missed.len() < 25, "at most 1 % of 2,300 spots: {missed:?}");
    assert!(folder.join("map.yaml").exists() && folder.join("map.record").exists());
    let plot = fs::read_to_string(folder.join("track.svg")).unwrap();
    assert_eq!(plot.matches("fill=\"#d93025\"").count(), floor.left.len());
}

/// It would begin somewhere else than it was told to.
#[test]
fn it_does_not_sweep_if_it_gave_up_a_goal() {
    let plan = with_a_gap_in_the_closet();
    let mut config = drive(&plan, &[[0.8, 7.2], [2.0, 5.2]], &folder("cover-given-up"));
    config.cover = Some(Sweep {
        tool: Length::new::<centimeter>(20.0),
        area: None,
    });
    let summary = run(&config).unwrap();
    assert_eq!(summary.goals.len(), 2, "{summary}");
    assert_eq!(summary.goals[0].gave_up, Some(Reason::NoWay));
    let floor = summary.floor.as_ref().unwrap();
    assert!(floor.done.abs() < 1e-9 && !floor.is_finished && !summary.is_success());
    assert!(summary.to_string().contains("It isn't done."), "{summary}");
}

#[test]
fn a_floor_that_cannot_be_swept_is_refused() {
    let sweep = |centimeters| {
        Some(Sweep {
            tool: Length::new::<centimeter>(centimeters),
            area: None,
        })
    };
    let mut config = drive(TWO_ROOMS, &[], &folder("bad-cover"));
    config.cover = sweep(60.0);
    let refused = run(&config).unwrap_err().to_string();
    assert!(refused.starts_with("[cover]: "), "{refused}");
    config.cover = sweep(20.0);
    let line = vec![Vector2::new(1.0, 1.0), Vector2::new(3.0, 1.0)];
    config.lanes = vec![Lane::new(line, Length::new::<meter>(0.8), Traffic::BothWays).unwrap()];
    assert!(matches!(run(&config), Err(DriveError::CoverAndLanes)));
    let line = vec![Vector2::new(1.0, 1.0), Vector2::new(3.0, 1.0)];
    assert!(matches!(Area::new(line), Err(DriveError::CoverArea(_))));
}

/// The charger stands in the second of the two rooms, at its southern wall.
const DOCK: &str = r"
    [dock]
    north_m = 0.45
    east_m = 5.3
    heading_deg = 180.0
    shape_m = [[0.05, -0.25], [0.15, -0.15], [0.15, 0.15], [0.05, 0.25]]
";

fn drive_to_dock(dock: &str, folder: &Path) -> Result<DriveConfig, DriveError> {
    drive_to_dock_in(TWO_ROOMS, dock, folder)
}

fn drive_to_dock_in(plan: &str, dock: &str, folder: &Path) -> Result<DriveConfig, DriveError> {
    let rooms = folder.with_extension("toml");
    fs::create_dir_all(folder.parent().unwrap()).unwrap();
    fs::write(&rooms, plan).unwrap();
    let mut file = DriveFile::new(folder.to_owned());
    file.source = DriveSource::Simulator {
        seed: 1,
        date: None,
        rooms: Some(rooms),
        surroundings: None,
        gnss_outage: None,
    };
    let config: toml::Table = toml::from_str(dock).unwrap();
    file.dock = Some(config["dock"].clone().try_into().unwrap());
    DriveConfig::try_from(&file)
}

#[test]
fn it_docks_in_the_end() {
    let folder = folder("dock");
    let summary = run(&drive_to_dock(DOCK, &folder).unwrap()).unwrap();
    assert!(summary.is_success(), "{summary}");
    let docked = summary.docked.unwrap();
    let [ahead, aside] = docked.off.map(|off| off.get::<centimeter>().abs());
    assert!(ahead < 2.0 && aside < 1.0, "{summary}");
    assert!(docked.askew.get::<degree>().abs() < 2.0, "{summary}");
    assert!(summary.to_string().contains("It docked at "), "{summary}");
    assert!(folder.join("map.record").exists());
}

/// It has to get home, but the drive has failed.
#[test]
fn it_docks_even_if_it_gave_something_up() {
    let plan = with_a_gap_in_the_closet();
    let mut config = drive_to_dock_in(&plan, DOCK, &folder("dock-given-up")).unwrap();
    config.goals = vec![Vector2::new(0.8, 7.2)];
    config.cover = Some(Sweep {
        tool: Length::new::<centimeter>(20.0),
        area: None,
    });
    let summary = run(&config).unwrap();
    assert_eq!(summary.goals[0].gave_up, Some(Reason::NoWay), "{summary}");
    assert!(!summary.floor.as_ref().unwrap().is_finished, "{summary}");
    assert_eq!(summary.docked.unwrap().gave_up, None, "{summary}");
    assert!(!summary.is_success(), "{summary}");
}

/// By its map alone, and backwards. The lidar would see a dock behind the robot as well.
#[test]
fn it_backs_onto_a_dock_that_it_does_not_see() {
    let folder = folder("dock-by-map");
    let dock = "[dock]\nnorth_m = 0.5\neast_m = 5.3\nheading_deg = 0.0\nbackwards = true";
    let summary = run(&drive_to_dock(dock, &folder).unwrap()).unwrap();
    assert!(summary.is_success(), "{summary}");
    let docked = summary.docked.unwrap();
    assert!(
        docked.off.iter().all(|off| off.get::<centimeter>().abs() < 5.0),
        "{summary}"
    );
}

#[test]
fn a_dock_without_a_bend_is_refused() {
    let flat = DOCK.replace(
        "[[0.05, -0.25], [0.15, -0.15], [0.15, 0.15], [0.05, 0.25]]",
        "[[0.15, -0.15], [0.15, 0.15]]",
    );
    let refused = drive_to_dock(&flat, &folder("dock-flat")).unwrap_err();
    assert!(matches!(refused, DriveError::DockShape(_)), "{refused}");
    // In a wall.
    let config = drive_to_dock(&DOCK.replace("0.45", "-2.0"), &folder("dock-outside")).unwrap();
    let refused = run(&config).unwrap_err().to_string();
    assert!(refused.starts_with("[dock]: "), "{refused}");
}

/// In the corridor of the office, everybody keeps to the right.
#[test]
fn it_keeps_to_the_lanes_of_its_config() {
    let folder = folder("lanes");
    let mut file = DriveFile::new(folder.clone());
    let config: toml::Table = toml::from_str(
        r"
        [[lane]]
        points_m = [[5.05, 0.5], [5.05, 15.5]]
        width_m = 0.8
        one_way = true
        [[lane]]
        points_m = [[5.95, 15.5], [5.95, 0.5]]
        width_m = 0.8
        one_way = true
        ",
    )
    .unwrap();
    file.lane = config["lane"].clone().try_into().unwrap();
    file.goal = [[3.0, 13.5], [3.0, 2.5]]
        .map(|[north_m, east_m]| PlaceConfig { north_m, east_m })
        .to_vec();
    let mut way = Vec::new();
    let summary = run_with(&DriveConfig::try_from(&file).unwrap(), |robot, seen| {
        way.push((robot.now(), position(&robot.pose())));
        seen
    });
    let summary = summary.unwrap();
    assert!(summary.is_success(), "{summary}");
    let there = summary.goals[0].end;
    // Well inside of the corridor, away from the doors.
    let is_in_corridor = |place: &Vector2<f64>| (4.6..6.4).contains(&place.x) && (4.0..12.0).contains(&place.y);
    let in_corridor = |is_back: bool| {
        let driven = way
            .iter()
            .filter(move |(now, _)| *now > summary.mapped && (*now > there) == is_back);
        driven
            .map(|(_, place)| *place)
            .filter(is_in_corridor)
            .collect::<Vec<_>>()
    };
    let (out, back) = (in_corridor(false), in_corridor(true));
    assert!(out.len() > 1_000 && back.len() > 1_000);
    assert!(
        out.iter().all(|place| place.x < 5.5),
        "to the east in the southern lane"
    );
    assert!(
        back.iter().all(|place| place.x > 5.5),
        "to the west in the northern one"
    );
    let plot = fs::read_to_string(folder.join("track.svg")).unwrap();
    assert_eq!(plot.matches("stroke=\"#188038\"").count(), 4);

    file.lane[1].width_m = 0.0;
    let refused = DriveConfig::try_from(&file).unwrap_err().to_string();
    assert!(refused.starts_with("lane number 2: "), "{refused}");
}

#[test]
fn it_keeps_to_the_zones_of_its_config() {
    let folder = folder("zones");
    let mut file = DriveFile::new(folder.clone());
    let config: toml::Table = toml::from_str(
        r"
        [[zone]]
        corners_m = [[5.6, 4.0], [5.6, 6.0], [7.0, 6.0], [7.0, 4.0]]
        [[zone]]
        corners_m = [[4.0, 4.0], [4.0, 6.0], [5.6, 6.0], [5.6, 4.0]]
        speed_m_s = 0.1
        ",
    )
    .unwrap();
    file.zone = config["zone"].clone().try_into().unwrap();
    file.goal = vec![PlaceConfig {
        north_m: 5.5,
        east_m: 8.0,
    }];
    let summary = run(&DriveConfig::try_from(&file).unwrap()).unwrap();
    assert!(summary.is_success(), "{summary}");
    let plot = fs::read_to_string(folder.join("track.svg")).unwrap();
    assert_eq!(plot.matches("<polygon").count(), 2);
    // The mapping ends in the room at the west end. The 2 m at 0.1 m/s alone take 20 s.
    let seconds = summary.duration.as_seconds() - summary.mapped.as_seconds();
    assert!(seconds > 30.0, "{seconds}");

    file.goal[0] = PlaceConfig {
        north_m: 6.0,
        east_m: 5.0,
    };
    let refused = run(&DriveConfig::try_from(&file).unwrap()).unwrap_err().to_string();
    assert!(refused.contains("can't go to 6,5"), "{refused}");
    file.zone[1].speed_m_s = Some(-0.1);
    let refused = DriveConfig::try_from(&file).unwrap_err().to_string();
    assert!(refused.starts_with("zone number 2: "), "{refused}");
}

#[test]
fn a_second_run_gives_the_same_bytes() {
    let folders = ["once", "twice"].map(folder);
    let summaries = folders
        .each_ref()
        .map(|folder| run(&drive(TWO_ROOMS, &[[3.0, 7.0]], folder)).unwrap());
    assert_eq!(summaries[0], summaries[1]);
    for file in ["drive.mcap", "track.svg", "map.yaml", "map.pgm"] {
        let [once, twice] = folders.each_ref().map(|folder| fs::read(folder.join(file)).unwrap());
        assert!(once == twice, "{file}");
    }
}

/// The log has nothing but what the robot was given, what it made of that, and the truth. So whoever has the log can make the
/// map again, with other settings too.
#[test]
fn the_log_alone_gives_the_same_poses_again() {
    let folder = folder("replayed");
    let summary = run(&drive(TWO_ROOMS, &[[3.0, 7.0]], &folder)).unwrap();
    let start = FloorPlan::from_toml(TWO_ROOMS).unwrap().start();
    let mut wheels = navigator(start).unwrap();
    let mut history = PoseHistory::new(Micros(500_000));
    let mut mapper = Mapper::new(&start, MapperConfig::default()).unwrap();
    let [mut scans, mut solutions, mut truths] = [0; 3];
    let mut last_truth = None;
    let log = LogReader::open(&folder.join("drive.mcap")).unwrap();
    assert!(log.is_local(), "a room is nowhere on the Earth");
    for record in log {
        match record.unwrap().item {
            LogItem::Start(state) => {
                assert_eq!(state.position, wheels.solution().position);
                assert!((state.sigmas.position.get::<centimeter>() - 1.0).abs() < 1e-9);
            }
            // The navigation of the autopilot has these too, and the mapper must not know them.
            LogItem::Event(event) if is_fix(&event.sample) => {}
            LogItem::Event(event) => {
                wheels.handle(&event, &mut |_| {}).unwrap();
                history.push(event.available_at, wheels.pose()).unwrap();
            }
            LogItem::Solution { name, .. } if name == "autopilot" => {}
            LogItem::Solution { name, solution } => {
                assert_eq!((name.as_str(), solution), ("wheels", wheels.solution()));
                solutions += 1;
            }
            LogItem::Truth(truth) => {
                last_truth = Some(TangentPlane::local().to_local(&truth.state.position));
                truths += 1;
            }
            // What is there to be drawn. The mapper must not know that, either.
            item if SceneRecord::from_item(&item).unwrap().is_some() => {}
            item => {
                let Some(scan) = ScanRecord::from_item(&item).unwrap() else {
                    assert!(matches!(item, LogItem::Report { .. }), "{item:?}");
                    continue;
                };
                let pose_at = |time| history.at(time).unwrap_or_default();
                mapper.step(&scan.view(), pose_at).unwrap();
                assert_eq!(mapper.pose(), scan.on_the_map, "at {:?}", scan.time);
                scans += 1;
            }
        }
    }
    let seconds = summary.duration.as_seconds();
    for count in [scans, solutions, truths] {
        assert!(
            (f64::from(count) - 10.0 * seconds).abs() < 5.0,
            "{count} in {seconds} s"
        );
    }
    // The truth is on the axes of the floor plan.
    let place = last_truth.unwrap();
    let off = (place.get::<meter>().xy() - Vector2::new(3.0, 7.0)).norm();
    assert!((off - summary.goals[0].off.get::<meter>()).abs() < 0.02, "{off}");
}

/// As `brant fly` does it: what a drive leaves behind appears only once it is over.
#[test]
fn a_drive_that_ends_with_an_error_leaves_the_older_log_and_plot() {
    let folder = folder("older");
    fs::create_dir_all(&folder).unwrap();
    for name in ["drive.mcap", "track.svg"] {
        fs::write(folder.join(name), "older").unwrap();
    }
    run(&drive(TWO_ROOMS, &[[1.0, 4.05]], &folder)).unwrap_err();
    let mut names: Vec<_> = fs::read_dir(&folder)
        .unwrap()
        .map(|entry| entry.unwrap().file_name())
        .collect();
    names.sort();
    assert_eq!(names, ["drive.mcap", "track.svg"]);
    for name in names {
        assert_eq!(fs::read_to_string(folder.join(name)).unwrap(), "older");
    }
}

#[test]
fn it_gives_up_a_goal_without_a_way_and_goes_to_the_next() {
    let plan = with_a_gap_in_the_closet();
    let summary = run(&drive(&plan, &[[0.8, 7.2], [1.0, 1.0]], &folder("closet")));
    let summary = summary.unwrap();
    assert!(!summary.is_success());
    let gave_up: Vec<_> = summary.goals.iter().map(|goal| goal.gave_up).collect();
    assert_eq!(gave_up, [Some(Reason::NoWay), None], "{summary}");
    assert!(
        summary.to_string().contains("It gave up goal 1: there is no way."),
        "{summary}"
    );
}

#[test]
fn it_says_what_is_wrong_with_the_settings() {
    let no_way = TWO_ROOMS.split("way = ").next().unwrap();
    let error = run(&drive(no_way, &[[1.0, 1.0]], &folder("no-way"))).unwrap_err();
    assert!(matches!(error, DriveError::NoWay), "{error}");
    let error = run(&drive(TWO_ROOMS, &[], &folder("no-goal"))).unwrap_err();
    assert!(matches!(error, DriveError::NoGoal), "{error}");
    let output = folder("goal-that-is-no-place");
    let error = run(&drive(TWO_ROOMS, &[[1.0, 1.0], [1.0, f64::INFINITY]], &output)).unwrap_err();
    assert!(matches!(error, DriveError::GoalNotFinite { number: 2, .. }), "{error}");
    assert!(!output.exists(), "it says so before it drives");
    let mut config = drive(TWO_ROOMS, &[[1.0, 1.0]], &folder("interval"));
    config.output.solution_interval_s = -1.0;
    let error = run(&config).unwrap_err().to_string();
    assert_eq!(error, "[output]: solution_interval_s: it must be zero or more seconds");
    let output = folder("route-without-speed");
    let mut config = drive(TWO_ROOMS, &[[1.0, 1.0]], &output);
    config.route.speed_m_s = 0.0;
    // Without its lidar, it would stop long before it needs to know a way.
    let error = run_with(&config, |_, _| Vec::new()).unwrap_err().to_string();
    assert_eq!(error, "[route]: speed_m_s: it must be finite and more than zero");
    assert!(!output.exists(), "it says so before it drives");
    let error = run(&drive(TWO_ROOMS, &[[1.0, 4.05]], &folder("in-a-wall"))).unwrap_err();
    assert_eq!(
        error.to_string(),
        "can't go to 1,4.05: the robot doesn't fit where the goal is"
    );
}

/// Runs `brant drive` with these arguments.
fn brant_drive(arguments: &[&str]) -> process::Output {
    Command::new(env!("CARGO_BIN_EXE_brant"))
        .arg("drive")
        .args(arguments)
        .output()
        .unwrap()
}

#[test]
fn the_command_takes_goals_and_rooms_and_says_where_the_results_are() {
    let folder = folder("command");
    fs::create_dir_all(&folder).unwrap();
    let rooms = folder.join("rooms.toml");
    fs::write(&rooms, TWO_ROOMS).unwrap();
    let paths = [&rooms, &folder].map(|path| path.to_str().unwrap());
    let done = brant_drive(&["--to", "1,1", "--to", "3, 7", "--rooms", paths[0], "-o", paths[1]]);
    let printed = String::from_utf8(done.stdout).unwrap();
    assert!(done.status.success(), "{printed}");
    assert!(printed.contains("the robot mapped \"two rooms\"."), "{printed}");
    let last = format!("\nThe log and the plots are in {}.\n", folder.display());
    assert!(printed.ends_with(&last), "{printed}");
    assert!(folder.join("track.svg").exists());
}

/// Runs `brant drive` in the two rooms with `--json`, and returns what that wrote and whether the command succeeded.
fn results_of(folder: &Path, plan: &str, goals: &[&str]) -> (serde_json::Value, bool) {
    fs::create_dir_all(folder).unwrap();
    let (rooms, json) = (folder.join("rooms.toml"), folder.join("drive.json"));
    fs::write(&rooms, plan).unwrap();
    let paths = [&rooms, folder, &json].map(|path| path.to_str().unwrap());
    let goals = goals.iter().flat_map(|goal| ["--to", goal]);
    let options = ["--rooms", paths[0], "-o", paths[1], "--json", paths[2]];
    let done = brant_drive(&goals.chain(options).collect::<Vec<_>>());
    let results = fs::read_to_string(&json).unwrap_or_else(|_| panic!("{}", String::from_utf8_lossy(&done.stderr)));
    (serde_json::from_str(&results).unwrap(), done.status.success())
}

#[test]
fn the_command_writes_how_it_went_as_json() {
    let (results, is_success) = results_of(&folder("json"), TWO_ROOMS, &["1,1", "3,7"]);
    assert!(is_success);
    let number = |pointer: &str| results.pointer(pointer).unwrap().as_f64().unwrap();
    assert_eq!(results["bad_end"], serde_json::Value::Null);
    assert_eq!((number("/goals_reached"), number("/goals/1/north_m")), (2.0, 3.0));
    assert!(number("/mapped_s") < number("/goals/0/end_s") && number("/goals/1/end_s") < number("/duration_s"));
    assert!(number("/goals/1/off_m") < 0.1);
    // Along the way of the plan, back to the first goal and to the second one, it is a bit more than 6, 7 and 6 m.
    assert!((17.0..25.0).contains(&number("/driven_m")), "{}", number("/driven_m"));
    assert!((0.05..0.5).contains(&number("/nearest_m")));
    for error in ["map_position_error", "position_error"] {
        let [rms, largest] = ["rms", "largest"].map(|size| number(&format!("/{error}_{size}_m")));
        assert!(0.0 < rms && rms < largest && largest < 0.3, "{error}: {rms}, {largest}");
    }
    assert!(number("/map_heading_error_rms_deg") < 3.0 && number("/heading_error_rms_deg") < 3.0);
    assert_eq!(number("/guard/stopped"), 0.0);
}

#[test]
fn the_json_of_a_bad_drive_says_why_it_was_bad() {
    let plan = with_a_gap_in_the_closet();
    let (results, is_success) = results_of(&folder("bad-json"), &plan, &["0.8,7.2", "1,1"]);
    assert!(!is_success);
    assert_eq!(results["bad_end"], "the robot gave a goal up or touched something");
    assert_eq!(results["goals_reached"], 1);
    assert_eq!(results["goals"][0]["gave_up"], "there is no way");
    assert_eq!(results["goals"][1]["gave_up"], serde_json::Value::Null);
}

#[test]
fn the_json_must_not_take_the_place_of_the_config() {
    let folder = folder("json-over-config");
    fs::create_dir_all(&folder).unwrap();
    let file = config_file(&folder);
    let text = fs::read_to_string(&file).unwrap();
    let path = file.to_str().unwrap();
    assert!(!brant_drive(&[path, "--json", path]).status.success());
    assert_eq!(fs::read_to_string(&file).unwrap(), text);
}

/// Drives as the config file of the two rooms says with these sections in addition, into a folder of that name.
fn drive_with_sections(folder: &Path, name: &str, sections: &str) -> DriveSummary {
    fs::create_dir_all(folder).unwrap();
    let file = config_file(folder);
    let text = format!("{}\n{sections}", fs::read_to_string(&file).unwrap());
    fs::write(&file, text).unwrap();
    let mut config = DriveConfig::try_from(&DriveFile::read(&file).unwrap()).unwrap();
    config.output.folder = folder.join(name);
    run(&config).unwrap()
}

/// The room to the walls is what the margin is for, and the same seed makes the drives comparable.
#[test]
fn the_sections_of_a_config_file_say_how_the_robot_drives_and_maps() {
    let folder = folder("tuned");
    let usual = drive_with_sections(&folder, "usual", "");
    let seconds = |summary: &DriveSummary| summary.duration.as_seconds();
    let on_the_way = |summary: &DriveSummary| seconds(summary) - summary.mapped.as_seconds();
    let slow = drive_with_sections(&folder, "slow", "[route]\nspeed_m_s = 0.25");
    assert!(usual.is_success() && slow.is_success(), "{usual}\n{slow}");
    assert_eq!(usual.mapped, slow.mapped);
    assert!(on_the_way(&slow) > 1.5 * on_the_way(&usual), "{usual}\n{slow}");
    let calm = drive_with_sections(&folder, "calm", "[manoeuvres]\nstill_time_s = 5.0");
    assert!((3.5..4.5).contains(&(seconds(&calm) - seconds(&usual))), "{calm}");

    let resolution = |name: &str| {
        let map = fs::read_to_string(folder.join(name).join("map.yaml")).unwrap();
        map.lines()
            .find(|line| line.starts_with("resolution"))
            .unwrap()
            .to_owned()
    };
    assert_eq!(resolution("usual"), "resolution: 0.05");
    drive_with_sections(&folder, "coarse", "[mapping]\ncell_m = 0.1");
    assert_eq!(resolution("coarse"), "resolution: 0.1");
    let map = folder.join("usual").join("map.yaml");
    let on_it = format!("[map]\nfile = {map:?}\nnorth_m = 1.05\neast_m = 1.0\nheading_deg = 0.0\n");
    let found = drive_with_sections(&folder, "found", &on_it);
    assert!(found.is_success(), "{found}");
    // No scan is all on the map.
    let strict = format!("{on_it}[localization]\nsmallest_overlap = 1.0");
    let lost = drive_with_sections(&folder, "lost", &strict);
    assert_eq!(lost.stopped, Some(Stopped::NotFound), "{lost}");
}

/// The example names its sensors, so it shows that they are read.
#[test]
fn the_example_drives_to_its_goals() {
    let example = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/drive.toml");
    let mut config = DriveConfig::try_from(&DriveFile::read(&example).unwrap()).unwrap();
    assert_eq!(config.output, Output::new("target/drive".into()));
    config.output.folder = folder("example");
    let summary = run(&config).unwrap();
    assert!(summary.is_success() && summary.goals.len() == 3, "{summary}");
}

/// A config file in `folder` that is about two rooms, with the lidar of a real one.
fn config_file(folder: &Path) -> PathBuf {
    let rooms = folder.join("rooms.toml");
    fs::write(&rooms, TWO_ROOMS).unwrap();
    let file = folder.join("drive.toml");
    let text = format!(
        "[source]\nkind = \"simulator\"\nseed = 3\nrooms = {rooms:?}\n[[sensors.odometry]]\nkind = \"wheels\"\n\
         [sensors.lidar]\nmodel = \"ld19\"\n[vehicle]\nkind = \"differential-drive\"\n[[goal]]\nnorth_m = 1.0\neast_m = 1.0\n\
         [output]\nfolder = {:?}\nsolution_interval_s = 1.0\n",
        folder.join("by-file")
    );
    fs::write(&file, text).unwrap();
    file
}

#[test]
fn the_command_line_wins_over_the_config_file() {
    let folder = folder("config");
    fs::create_dir_all(&folder).unwrap();
    let file = config_file(&folder);
    let read = DriveConfig::try_from(&DriveFile::read(&file).unwrap()).unwrap();
    assert_eq!(
        (read.plan.name(), read.seed, read.lidar),
        ("two rooms", 3, LidarConfig::ld19())
    );

    let file = file.to_str().unwrap();
    let log = |name: &str| fs::read(folder.join(name).join("drive.mcap")).unwrap();
    let done = brant_drive(&[file]);
    assert!(done.status.success(), "{}", String::from_utf8_lossy(&done.stderr));
    let output = folder.join("by-arguments");
    let output = output.to_str().unwrap();
    // The same settings give the same drive.
    assert!(
        brant_drive(&[file, "-o", output, "--seed", "3", "--to", "1,1"])
            .status
            .success()
    );
    assert!(log("by-file") == log("by-arguments"));
    // Another seed gives another one, and `--to` takes the place of all goals.
    let done = brant_drive(&[file, "-o", output, "--seed", "4", "--to", "3,7"]);
    let printed = String::from_utf8(done.stdout).unwrap();
    assert!(
        printed.contains("3.00      7.00") && !printed.contains("1.00      1.00"),
        "{printed}"
    );
    assert!(log("by-file") != log("by-arguments"));
}

#[test]
fn it_says_what_is_wrong_with_a_config_file() {
    let folder = folder("wrong-config");
    fs::create_dir_all(&folder).unwrap();
    let file = config_file(&folder);
    let text = fs::read_to_string(&file).unwrap();
    for (from, to, expected) in [
        ("seed = 3", "sed = 3", "unknown field `sed`"),
        ("differential-drive", "boat", "unknown variant `boat`"),
        ("[[goal]]", "[goal]", "write `[[goal]]`"),
        ("north_m = 1.0\n", "", "`[[goal]]` number 1: missing field `north_m`"),
        ("[[goal]]\nnorth_m = 1.0\neast_m = 1.0\n", "", "no goal is given"),
        (
            "north_m = 1.0",
            "north_m = nan",
            "goal number 1 is NaN,1: `north_m` and `east_m` have to be finite",
        ),
        ("rooms.toml", "none.toml", "none.toml"),
    ] {
        let wrong = text.replace(from, to);
        assert_ne!(wrong, text);
        fs::write(&file, wrong).unwrap();
        let done = brant_drive(&[file.to_str().unwrap()]);
        let error = String::from_utf8(done.stderr).unwrap();
        assert_eq!(done.status.code(), Some(1), "{error}");
        assert!(error.contains(expected), "no {expected} in: {error}");
    }
}

#[test]
fn the_command_fails_if_the_robot_touches_a_wall() {
    let folder = folder("touches");
    fs::create_dir_all(&folder).unwrap();
    let rooms = folder.join("rooms.toml");
    // Whoever steers it drives along the wall, 5 cm from its middle.
    fs::write(&rooms, TWO_ROOMS.replace("way = [", "way = [[0.05, 1.0], ")).unwrap();
    let paths = [&rooms, &folder].map(|path| path.to_str().unwrap());
    let done = brant_drive(&["--to", "1,1", "--rooms", paths[0], "-o", paths[1]]);
    assert_eq!(done.status.code(), Some(1));
    assert!(String::from_utf8(done.stdout).unwrap().contains("It touched a wall."));
    let error = String::from_utf8(done.stderr).unwrap();
    assert_eq!(error, "error: the robot gave a goal up or touched something\n");
}

#[test]
fn the_command_refuses_a_place_that_is_none() {
    for arguments in [&["--to", "1"][..], &["--to", "1,x"], &["--to", "1,NaN"], &[]] {
        let done = brant_drive(arguments);
        assert_eq!(done.status.code(), Some(2), "{arguments:?}");
        assert_eq!(String::from_utf8(done.stdout).unwrap(), "");
    }
}

/// The two rooms, with the sensors of this text.
fn drive_with(sensors: &str, output: &Path) -> Result<DriveConfig, DriveError> {
    let text = format!(
        "[source]\nkind = 'simulator'\nseed = 1\n[vehicle]\nkind = 'differential-drive'\n{sensors}\n\
         [output]\nfolder = 'out'\n"
    );
    let by_file = DriveConfig::try_from(&toml::from_str::<DriveFile>(&text).unwrap())?;
    Ok(DriveConfig {
        route: DriveRouteConfig::default(),
        mapping: MappingConfig::default(),
        localization: LocalizationConfig::default(),
        manoeuvres: ManoeuvresConfig::default(),
        arming: ArmingConfig::default(),
        failsafe: FailsafeConfig::default(),
        motion: by_file.motion,
        lidar: by_file.lidar,
        ..drive(TWO_ROOMS, &[[3.0, 7.0]], output)
    })
}

/// A camera can take the place of the wheels, and an IMU can help either. The log has the readings of each.
#[test]
fn any_mix_of_wheels_a_camera_and_an_imu_finds_the_way() {
    let wheels = "[[sensors.odometry]]\nkind = 'wheels'\n[sensors.lidar]\n";
    let camera = "[[sensors.odometry]]\nkind = 'visual'\n[sensors.lidar]\n";
    let imu = "[sensors.imu]\nmodel = 'icm42688p'\n";
    let everything = format!("[[sensors.odometry]]\nkind = 'visual'\n{wheels}{imu}");
    for (name, sensors, odometry, has_imu) in [
        ("camera", camera.to_owned(), 1, false),
        ("wheels-and-imu", format!("{wheels}{imu}"), 1, true),
        ("everything", everything, 2, true),
    ] {
        let folder = folder(name);
        let summary = run(&drive_with(&sensors, &folder).unwrap()).unwrap();
        assert!(summary.is_success(), "{name}: {summary}");
        assert!(summary.goals[0].off.get::<centimeter>() < 10.0, "{name}: {summary}");
        assert_eq!(sensors_in(&folder.join("drive.mcap")), (odometry, has_imu), "{name}");
    }
}

/// How many sources of odometry the log of a robot with more than wheels has, and whether it has an IMU.
fn sensors_in(log: &Path) -> (usize, bool) {
    let mut sources = BTreeSet::new();
    let mut has_imu = false;
    let mut last_solution = Micros(0);
    for record in LogReader::open(log).unwrap() {
        match record.unwrap().item {
            LogItem::Event(event) => match event.sample {
                SensorSample::Odometry(sample) => {
                    sources.insert(sample.source.0);
                }
                SensorSample::Imu(_) => has_imu = true,
                sample if is_fix(&sample) => {}
                other => panic!("{other:?}"),
            },
            LogItem::Solution { name, .. } if name == "autopilot" => {}
            LogItem::Solution { name, solution } => {
                assert_eq!(name, "motion");
                last_solution = solution.time;
            }
            // Late odometry gives a solution from before now, and the truth has to be that of the same time.
            LogItem::Truth(truth) => assert_eq!(truth.time, last_solution),
            _ => {}
        }
    }
    (sources.len(), has_imu)
}

/// So the numbers in the guide are those of a drive whose file says nothing about sensors.
#[test]
fn a_robot_has_wheels_and_a_small_lidar_if_nothing_is_said() {
    let config = drive_with("", Path::new("out")).unwrap();
    assert_eq!(
        (config.motion, config.lidar),
        (MotionSensors::wheels(), LidarConfig::small())
    );
}

#[test]
fn it_says_what_is_wrong_with_the_sensors() {
    let wheels = "[[sensors.odometry]]\nkind = 'wheels'\n";
    let lidar = "[sensors.lidar]\n";
    for (sensors, expected) in [
        (
            format!("[sensors.imu]\n{lidar}"),
            "[sensors]: odometry: a drive needs it",
        ),
        (wheels.to_owned(), "[sensors]: lidar: a drive needs one"),
        (
            format!("{wheels}{lidar}[sensors.mag]\n"),
            "[sensors.mag]: a magnetometer shows where north is, but this drive is in a local frame",
        ),
        (
            format!("{wheels}{lidar}[sensors.baro]\n"),
            "[sensors]: baro: a robot has no use for one",
        ),
        (
            format!("{wheels}speed_scale = -1\n{lidar}"),
            "`[[sensors.odometry]]` number 1: speed_scale",
        ),
        (
            format!("{wheels}{lidar}[sensors.imu]\nnoise_scale = 0\n"),
            "[sensors.imu]: noise_scale",
        ),
        (
            format!("{wheels}{lidar}[[sensors.imu]]\n[[sensors.imu]]\n"),
            "[sensors]: imu: a robot in rooms can't use more than one yet",
        ),
    ] {
        let error = drive_with(&sensors, Path::new("out")).unwrap_err().to_string();
        assert!(error.starts_with(expected), "no {expected} in: {error}");
    }
}

/// As for a flight, the sensors can be in a file of their own.
#[test]
fn the_sensors_can_be_in_a_file_of_their_own() {
    let folder = folder("package");
    fs::create_dir_all(&folder).unwrap();
    let file = config_file(&folder);
    let text = fs::read_to_string(&file).unwrap();
    let inline = DriveFile::read(&file).unwrap();
    let package = folder.join("sensors.toml");
    fs::write(&package, "[[odometry]]\nkind = 'wheels'\n[lidar]\nmodel = 'ld19'\n").unwrap();
    let sections = "[[sensors.odometry]]\nkind = \"wheels\"\n[sensors.lidar]\nmodel = \"ld19\"\n";
    let named = text.replace(sections, &format!("[sensors]\nfile = {package:?}\n"));
    assert_ne!(named, text);
    fs::write(&file, named).unwrap();
    assert_eq!(DriveFile::read(&file).unwrap(), inline);
}

/// The same two rooms, measured from where the robot stands.
const ROOMS_AROUND_THE_ROBOT: &str = r#"
name = "rooms around the robot"
start = { north = 0.0, east = 0.0 }
walls = [
    [[-1.0, -1.0], [3.0, -1.0], [3.0, 7.0], [-1.0, 7.0], [-1.0, -1.0]],
    [[-1.0, 3.0], [0.5, 3.0], [0.5, 3.1], [-1.0, 3.1]],
    [[3.0, 3.0], [1.5, 3.0], [1.5, 3.1], [3.0, 3.1]],
    [[-1.0, 5.4], [0.6, 5.4], [0.6, 7.0]],
]
way = [[1.0, 0.0], [1.0, 5.0], [2.0, 5.0]]
"#;

/// Its goals, one in each room. The second is where it stood at first.
const GOALS: [[f64; 2]; 2] = [[2.0, 6.0], [0.0, 0.0]];
/// The tags that its camera sees.
const TAGS: SourceId = SourceId(20);
/// From the exposure until the tags are found.
const LATENCY: Micros = Micros(80_000);

/// A camera that looks ahead, and tags on the outer walls, whose places are known to 1 cm.
struct Eye {
    camera: TagCamera,
    printed: Vec<PrintedTag>,
    locator: Locator,
    coming: Vec<SensorEvent>,
}

impl Eye {
    const LENS: TagCameraConfig = TagCameraConfig {
        size: [480, 360],
        focal_length: [300.0, 300.0],
        middle: [241.0, 178.0],
        distortion: [-0.25, 0.06, 0.0005, 0.0, 0.0],
        blur: 0.7,
        noise: 3.0,
    };

    /// 5 cm ahead of the middle of the robot, and 20 cm above the floor.
    fn mounting() -> Mounting {
        Mounting {
            place: Vec3::forward_right_down::<meter>(0.05, 0.0, -0.2),
            turn: RollPitchHeading::default(),
        }
    }

    fn new() -> Self {
        // Where each hangs, which way is right on it, and where it faces.
        let walls = [
            ([3.0, 1.0], [0.0, 1.0], 180.0),
            ([3.0, 5.0], [0.0, 1.0], 180.0),
            ([1.0, 7.0], [-1.0, 0.0], 270.0),
            ([1.0, -1.0], [1.0, 0.0], 90.0),
            ([-1.0, 1.0], [0.0, -1.0], 0.0),
        ];
        let (mut printed, mut known) = (Vec::new(), Vec::new());
        for (number, ([north, east], [right_north, right_east], faces)) in (0_u16..).zip(walls) {
            let place = |off: f64| {
                Vec3::<Ltp, Position>::north_east_down::<meter>(
                    north + right_north * off,
                    east + right_east * off,
                    -0.3,
                )
            };
            let size = Length::new::<meter>(0.3);
            known.push(Tag::on_wall(number, size, place(0.0), Angle::new::<degree>(faces)).unwrap());
            printed.push(PrintedTag {
                number,
                size,
                middle: place(0.01 * f64::from(number).sin()),
                right: [right_north, right_east, 0.0],
                down: [0.0, 0.0, 1.0],
            });
        }
        let calibration = "image_width: 480\nimage_height: 360\ncamera_name: front\ncamera_matrix:\n  rows: 3\n  cols: 3\n  \
                           data: [300.0, 0.0, 241.0, 0.0, 300.0, 178.0, 0.0, 0.0, 1.0]\ndistortion_model: plumb_bob\n\
                           distortion_coefficients:\n  rows: 1\n  cols: 5\n  data: [-0.25, 0.06, 0.0005, 0.0, 0.0]\n";
        let camera = Camera::from_calibration(calibration).unwrap();
        Self {
            camera: TagCamera::new(Self::LENS, Seed::single(1)),
            printed,
            locator: Locator::local(camera, Self::mounting(), known, LocatorConfig::new(TAGS)).unwrap(),
            coming: Vec::new(),
        }
    }

    /// Takes two pictures a second, and adds what the tags in them say once that is known.
    fn look(&mut self, robot: &LidarRobot, mut seen: Vec<Seen>) -> Vec<Seen> {
        let now = robot.now();
        if now.0.is_multiple_of(500_000) {
            let (state, room) = (robot.true_state_at(now), TangentPlane::local());
            let attitude = room.axes().inverse() * state.attitude;
            let lens = room.to_local(&state.position) + attitude * Self::mounting().place;
            let pixels = self.camera.take(lens, attitude, &self.printed);
            let tags = find_tags(&Picture::new(&pixels, 480, 360).unwrap(), &DetectorConfig::default());
            if let Ok(location) = self.locator.locate(&tags) {
                let available_at = Micros(now.0.saturating_add(LATENCY.0));
                self.coming.extend(location.events(now, available_at));
            }
        }
        let (come, coming) = self.coming.iter().partition(|event| event.available_at <= now);
        self.coming = coming;
        let come: Vec<SensorEvent> = come;
        seen.extend(come.into_iter().map(Seen::Sensor));
        seen
    }
}

/// Wheels, a camera for the motion, an IMU and a lidar.
fn with_every_sensor(start: DriveStart, output: &Path) -> DriveConfig {
    let sensors = "[[sensors.odometry]]\nkind = 'wheels'\n[[sensors.odometry]]\nkind = 'visual'\n\
                   [sensors.imu]\nmodel = 'icm42688p'\n[sensors.lidar]\n";
    DriveConfig {
        start,
        motion: drive_with(sensors, output).unwrap().motion,
        ..drive(ROOMS_AROUND_THE_ROBOT, &GOALS, output)
    }
}

/// How often the navigation of the autopilot took each kind of measurement, and how often it refused it.
fn taken_in(log: &Path) -> BTreeMap<String, [u32; 2]> {
    let mut counts = BTreeMap::new();
    for record in LogReader::open(log).unwrap() {
        if let LogItem::Report { name, report } = record.unwrap().item
            && name == "autopilot"
        {
            let [taken, refused] = counts.entry(format!("{:?}", report.kind)).or_insert([0; 2]);
            let is_taken = matches!(report.outcome, Outcome::Accepted | Outcome::Forced);
            let count: &mut u32 = if is_taken { taken } else { refused };
            *count = count.saturating_add(1);
        }
    }
    counts
}

/// Checks a drive with every sensor that there is, and that its navigation had them all.
fn check_that_all_work_together(summary: &DriveSummary, folder: &Path) {
    assert!(summary.is_success(), "{summary}");
    assert_eq!(summary.goals.len(), 2);
    for goal in &summary.goals {
        assert!(goal.off.get::<centimeter>() < 10.0, "{summary}");
    }
    let counts = taken_in(&folder.join("drive.mcap"));
    for (kind, least) in [
        ("Odometry(SourceId(1))", 1000),
        ("Odometry(SourceId(2))", 100),
        ("Position(SourceId(10))", 30),
        ("Heading(SourceId(10))", 30),
        ("Heading(SourceId(20))", 10),
    ] {
        let [taken, refused] = counts.get(kind).copied().unwrap_or_default();
        assert!(
            taken >= least && refused.saturating_mul(50) <= taken,
            "{kind}: {counts:?}"
        );
    }
}

/// The room is wherever the robot stands, and it knows nothing of it.
#[test]
fn a_robot_at_the_origin_maps_with_every_sensor_at_once() {
    let folders = ["all-from-nothing", "all-from-nothing-again"].map(folder);
    let summaries = folders.each_ref().map(|folder| {
        let mut eye = Eye::new();
        let config = with_every_sensor(DriveStart::EmptyMap, folder);
        run_with(&config, |robot, seen| eye.look(robot, seen)).unwrap()
    });
    let summary = &summaries[0];
    check_that_all_work_together(summary, &folders[0]);
    let error = summary.navigation_position_error;
    assert!(
        error.rms.get::<centimeter>() < 3.0 && error.largest.get::<centimeter>() < 8.0,
        "{error:?}"
    );
    assert!(!summary.had_map);

    assert_eq!(summaries[0], summaries[1]);
    let [once, twice] = folders.map(|folder| fs::read(folder.join("drive.mcap")).unwrap());
    assert!(once == twice, "the same settings give the same log");
}

/// The map of an earlier drive, and a robot that is said to be this far to the north and to the east of where it is, and turned by so
/// many degrees.
fn on_the_map_of(earlier: &str, [north, east, heading]: [f64; 3]) -> DriveStart {
    let folder = folder(earlier);
    run(&drive(ROOMS_AROUND_THE_ROBOT, &GOALS[..1], &folder)).unwrap();
    DriveStart::SavedMap {
        map: folder.join("map.yaml"),
        pose: PlanarPose {
            north: Length::new::<meter>(north),
            east: Length::new::<meter>(east),
            heading: Angle::new::<degree>(heading),
        },
        position_sigma: Length::new::<meter>(0.15),
        heading_sigma: Angle::new::<degree>(6.0),
    }
}

#[test]
fn a_robot_with_a_map_drives_from_where_it_is_told_to_be() {
    // Somebody knows it exactly, or is off by 28 cm and 10 degrees.
    for (name, off) in [("map-exact", [0.0; 3]), ("map-beside", [0.2, -0.2, 10.0])] {
        let start = on_the_map_of(&format!("{name}-before"), off);
        let folder = folder(name);
        let mut eye = Eye::new();
        let config = with_every_sensor(start, &folder);
        let summary = run_with(&config, |robot, seen| eye.look(robot, seen)).unwrap();
        check_that_all_work_together(&summary, &folder);
        assert!(
            summary.had_map && summary.to_string().contains("found itself in"),
            "{summary}"
        );
        // It turns on the spot until it knows where it is.
        assert!(summary.mapped < Micros(15_000_000), "{name}: {summary}");
        for file in ["map.yaml", "map.record"] {
            assert!(!folder.join(file).exists(), "the map is the one that it had");
        }
    }
}

/// The second drive writes the map anew, with what stands there now, and a third can go on with it.
#[test]
fn a_robot_goes_on_with_the_record_of_a_map() {
    let start = on_the_map_of("record-before", [0.1, -0.1, 5.0]);
    let DriveStart::SavedMap { mut map, pose, .. } = start else {
        panic!("{start:?}")
    };
    let mut sizes = Vec::new();
    for name in ["record-second", "record-third"] {
        map.set_file_name("map.record");
        let folder = folder(name);
        let start = DriveStart::SavedMap {
            map: map.clone(),
            pose,
            position_sigma: Length::new::<meter>(0.15),
            heading_sigma: Angle::new::<degree>(6.0),
        };
        let summary = run(&DriveConfig {
            start,
            ..drive(ROOMS_AROUND_THE_ROBOT, &GOALS, &folder)
        })
        .unwrap();
        assert!(summary.is_success() && summary.had_map, "{summary}");
        let error = summary.position_error.largest.get::<centimeter>();
        assert!(error < 12.0, "{summary}");
        assert!(folder.join("map.yaml").exists() && folder.join("map.pgm").exists());
        map = folder.join("map.record");
        sizes.push(fs::metadata(&map).unwrap().len());
    }
    // What is double is taken out, so the same way again doesn't add as much again.
    let [second, third] = sizes[..] else {
        panic!("{sizes:?}")
    };
    assert!(third < second + second / 10, "{sizes:?}");
}

/// Without tags and an IMU, too. The lidar alone has to find the error of the start.
#[test]
fn wheels_and_a_lidar_are_enough_to_start_beside_the_assigned_pose() {
    let start = on_the_map_of("map-plain-before", [-0.15, 0.2, -8.0]);
    let config = DriveConfig {
        start,
        ..drive(ROOMS_AROUND_THE_ROBOT, &GOALS, &folder("map-plain"))
    };
    let summary = run(&config).unwrap();
    assert!(summary.is_success(), "{summary}");
    for goal in &summary.goals {
        assert!(goal.off.get::<centimeter>() < 10.0, "{summary}");
    }
}

/// Whatever the config accepts has to work, with every kind of odometry that finds how the robot turns.
#[test]
fn a_robot_that_knows_as_little_as_it_may_still_sets_out() {
    let start = on_the_map_of("map-vague-before", [0.2, -0.2, 10.0]);
    let DriveStart::SavedMap { map, pose, .. } = start else {
        panic!("{start:?}")
    };
    let sigmas = [
        (MapConfig::LARGEST_POSITION_SIGMA_M, 5.0),
        (0.1, MapConfig::LARGEST_HEADING_SIGMA_DEG),
        (
            MapConfig::LARGEST_POSITION_SIGMA_M,
            MapConfig::LARGEST_HEADING_SIGMA_DEG,
        ),
    ];
    for (position_sigma, heading_sigma) in sigmas {
        for sensors in [
            "[[sensors.odometry]]\nkind = 'wheels'\n",
            "[[sensors.odometry]]\nkind = 'visual'\n",
            "[[sensors.odometry]]\nkind = 'wheels'\n[sensors.imu]\nmodel = 'icm42688p'\n",
        ] {
            let folder = folder("map-vague");
            let start = DriveStart::SavedMap {
                map: map.clone(),
                pose,
                position_sigma: Length::new::<meter>(position_sigma),
                heading_sigma: Angle::new::<degree>(heading_sigma),
            };
            let config = DriveConfig {
                start,
                motion: drive_with(&format!("{sensors}[sensors.lidar]\n"), &folder)
                    .unwrap()
                    .motion,
                ..drive(ROOMS_AROUND_THE_ROBOT, &GOALS, &folder)
            };
            let summary = run(&config).unwrap();
            assert!(
                summary.is_success(),
                "{position_sigma} m, {heading_sigma} degrees, {sensors}: {summary}"
            );
        }
    }
}

/// It is in the other room, and doesn't drive anywhere with a pose that is wrong.
#[test]
fn a_robot_that_is_somewhere_else_on_the_map_does_not_set_out() {
    let start = on_the_map_of("map-wrong-before", [1.0, 5.0, 0.0]);
    let config = DriveConfig {
        start,
        ..drive(ROOMS_AROUND_THE_ROBOT, &GOALS, &folder("map-wrong"))
    };
    let mut places = Vec::new();
    let summary = run_with(&config, |robot, seen| {
        places.push(position(&robot.pose()));
        seen
    });
    let summary = summary.unwrap();
    assert_eq!(
        (summary.stopped.clone(), summary.goals.len()),
        (Some(Stopped::NotFound), 0)
    );
    assert!(!summary.is_success());
    assert!(
        summary.to_string().contains("the robot didn't find itself in"),
        "{summary}"
    );
    assert!(places.iter().all(|place| place.norm() < 0.05));
}

/// Next to so large a heading, the little that the robot should turn in a step is lost. So it stands for ever, or turns without end.
#[test]
fn a_robot_that_never_comes_to_the_end_of_its_way_gives_up() {
    let rooms = TWO_ROOMS.replace("east = 1.0 }", "east = 1.0, heading_deg = 1e18 }");
    let config = drive(&rooms, &[[3.0, 7.0]], &folder("endless"));
    assert!(config.plan.start().heading.get::<degree>() > 1e17);
    let summary = run(&config).unwrap();
    // A minute, 3 places, and 7 m.
    let limit = Micros(220_000_000);
    assert_eq!(summary.stopped, Some(Stopped::StillMapping(limit)), "{summary}");
    assert!(!summary.is_success() && !summary.knows_rooms && summary.goals.is_empty());
    let end = summary.duration.as_seconds();
    assert!((220.0..251.0).contains(&end), "{end} s");
    let text = summary.to_string();
    assert!(
        text.contains("still mapping after 220 s") && text.contains("`way`"),
        "{text}"
    );
}

/// How far the robot was at each time, with a lidar that is silent while `is_silent`.
fn drive_without_scans(name: &str, is_silent: impl Fn(f64) -> bool) -> (DriveSummary, Vec<(f64, Vector2<f64>)>) {
    let mut places = Vec::new();
    let config = drive(TWO_ROOMS, &[[1.0, 1.0], [3.0, 7.0]], &folder(name));
    let summary = run_with(&config, |robot, mut seen| {
        let now = robot.now().as_seconds();
        places.push((now, position(&robot.pose())));
        seen.retain(|seen| matches!(seen, Seen::Sensor(_)) || !is_silent(now));
        seen
    });
    (summary.unwrap(), places)
}

/// How far the robot was from its place at `from`, at most until `to`.
fn largest_way(places: &[(f64, Vector2<f64>)], from: f64, to: f64) -> f64 {
    let mut within = places.iter().filter(|(time, _)| (from..to).contains(time));
    let (_, first) = within.next().unwrap();
    within.map(|(_, place)| (place - first).norm()).fold(0.0, f64::max)
}

#[test]
fn a_robot_whose_drive_is_stopped_writes_what_it_has() {
    let mut config = drive(TWO_ROOMS, &[], &folder("stopped"));
    let mavlink = MavlinkConfig {
        listen: "127.0.0.1:0".to_owned(),
        speed: 100.0,
        ..MavlinkConfig::default()
    };
    let pace = mavlink.pace.clone();
    config.mavlink = Some(mavlink);
    let summary = run_with(&config, |robot, seen| {
        if robot.now() == Micros(3_000_000) {
            pace.obey("stop").unwrap();
        }
        seen
    });
    let summary = summary.unwrap();
    assert_eq!(summary.stopped, Some(Stopped::Asked), "{summary}");
    assert!(summary.duration.as_seconds() < 10.0, "{summary}");
    // A robot that hasn't moved has no map yet.
    let output = &config.output.folder;
    assert!(output.join("track.svg").exists());
    assert!(LogReader::open(&output.join("drive.mcap")).unwrap().count() > 100);
}

/// How many places each way has that the log in this `folder` holds.
fn planned_ways(folder: &Path) -> Vec<usize> {
    let log = LogReader::open(&folder.join("drive.mcap")).unwrap();
    let ways = log.filter_map(|record| match SceneRecord::from_item(&record.unwrap().item).unwrap() {
        Some((_, SceneRecord::Way(way))) => Some(way.way_m.len()),
        _ => None,
    });
    ways.collect()
}

#[test]
fn a_robot_that_loses_its_lidar_stands_still_and_gives_up() {
    // While somebody steers it, and on its way to the first goal.
    for (name, lost_at) in [("blind-mapping", 6.0), ("blind-driving", 25.0)] {
        let (summary, places) = drive_without_scans(name, |now| now > lost_at);
        assert_eq!(summary.stopped, Some(Stopped::NoLidar), "{summary}");
        assert!(!summary.is_success() && summary.goals.is_empty());
        assert!(
            summary
                .to_string()
                .contains("It stopped before it was at goal 1: its lidar was silent."),
            "{summary}"
        );
        assert!(
            largest_way(&places, lost_at - 1.0, lost_at) > 0.2,
            "{name}: it was on its way"
        );
        // It takes 0.35 s to notice, and a moment to stop. It says so after 10 s.
        assert!(largest_way(&places, lost_at + 0.8, f64::INFINITY) < 0.01, "{name}");
        let end = summary.duration.as_seconds();
        assert!((lost_at + 10.0..lost_at + 13.0).contains(&end), "{name}: {end} s");
        assert!(folder_has_results(name));
    }
    // It was on its way to a goal, and has none any more. Else a viewer shows the last one up to the end of the log.
    let ways = planned_ways(&Path::new(env!("CARGO_TARGET_TMPDIR")).join("drive/blind-driving"));
    assert!(ways.iter().any(|places| *places > 1), "{ways:?}");
    assert_eq!(ways.last(), Some(&0), "{ways:?}");
    // It has no map then, and not a single number in the plot is one of a map.
    let (summary, _) = drive_without_scans("blind-from-the-start", |_| true);
    assert_eq!(summary.stopped, Some(Stopped::NoLidar), "{summary}");
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join("drive/blind-from-the-start");
    let plot = fs::read_to_string(folder.join("track.svg")).unwrap();
    assert!(!plot.contains("inf") && !plot.contains("NaN"));
    assert!(!folder.join("map.yaml").exists());
}

fn folder_has_results(name: &str) -> bool {
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join("drive").join(name);
    ["drive.mcap", "track.svg", "map.yaml", "map.pgm"]
        .iter()
        .all(|file| folder.join(file).exists())
}

#[test]
fn a_robot_whose_lidar_comes_back_goes_on() {
    let (summary, places) = drive_without_scans("blind-for-a-while", |now| (25.0..30.0).contains(&now));
    assert!(summary.is_success(), "{summary}");
    assert!(largest_way(&places, 25.8, 30.0) < 0.01);
}

/// Nothing shows how it moves any more, so its commander has no state. That is a failure, and not only a doubt.
#[test]
fn a_robot_without_its_wheels_is_disarmed() {
    let config = drive(TWO_ROOMS, &[[1.0, 1.0]], &folder("no-wheels"));
    let summary = run_with(&config, |robot, mut seen| {
        seen.retain(|seen| matches!(seen, Seen::Scan(_)) || robot.now() < Micros(25_000_000));
        seen
    });
    let summary = summary.unwrap();
    let Some(Stopped::Disarmed(why)) = &summary.stopped else {
        panic!("{summary}")
    };
    assert!(why.starts_with("navigation: "), "{why}");
    assert!(summary.duration < Micros(27_000_000), "{summary}");
}

#[test]
fn a_config_file_names_the_map_and_where_the_robot_stands() {
    let folder = folder("map-config");
    fs::create_dir_all(&folder).unwrap();
    let before = folder.join("before");
    run(&drive(TWO_ROOMS, &[[3.0, 7.0]], &before)).unwrap();
    let file = config_file(&folder);
    let map = format!(
        "[map]\nfile = {:?}\nnorth_m = 1.1\neast_m = 0.9\nheading_deg = 4\n",
        before.join("map.yaml")
    );
    let text = fs::read_to_string(&file).unwrap() + &map;
    fs::write(&file, &text).unwrap();
    let done = brant_drive(&[file.to_str().unwrap(), "--to", "3,7"]);
    let printed = String::from_utf8(done.stdout).unwrap();
    assert!(done.status.success(), "{printed}");
    assert!(
        printed.contains("the robot found itself in \"two rooms\"."),
        "{printed}"
    );

    for (from, to, expected) in [
        (
            "north_m = 1.1",
            "north_m = nan",
            "[map]: north_m, east_m and heading_deg have to be finite",
        ),
        (
            "north_m = 1.1",
            "north_m = 200000",
            "[map]: north_m: it must be from -100000",
        ),
        (
            "heading_deg = 4",
            "heading_deg = 1e18",
            "[map]: heading_deg: it must be from -360 to 360",
        ),
        (
            "heading_deg = 4",
            "heading_deg = 4\nposition_sigma_m = 0.5",
            "[map]: position_sigma_m: it must be",
        ),
        (
            "heading_deg = 4",
            "heading_deg = 4\nheading_sigma_deg = 0",
            "[map]: heading_sigma_deg: it must be",
        ),
        ("heading_deg = 4\n", "", "missing field `heading_deg`"),
        ("map.yaml", "none.yaml", "none.yaml"),
    ] {
        let wrong = text.replace(from, to);
        assert_ne!(wrong, text);
        fs::write(&file, wrong).unwrap();
        let done = brant_drive(&[file.to_str().unwrap()]);
        let error = String::from_utf8(done.stderr).unwrap();
        assert_eq!(done.status.code(), Some(1), "{error}");
        assert!(error.contains(expected), "no {expected} in: {error}");
    }
}

fn read_log(path: &Path) -> Vec<LogItem> {
    let log = LogReader::open(path).unwrap();
    log.map(|record| record.unwrap().item).collect()
}

/// Smoke that takes the scans of the lidar from some time on, if its table says so. `gives_up` makes it fail then.
struct Smoke;

struct InSmoke {
    from: Option<Micros>,
    gives_up: bool,
    taken: u32,
    last: Micros,
    /// The steps in which it was told where the autopilot thinks it is, and those in which it wasn't.
    known: u32,
    unknown: u32,
    /// How old that was at most, and how far from the truth.
    late_us: u64,
    off_m: f64,
}

impl Extension for Smoke {
    fn name(&self) -> &'static str {
        "smoke"
    }

    fn begin(&self, table: Table, start: &RunStart) -> Result<Box<dyn Participant>, Cause> {
        if start.kind != RunKind::Drive {
            return Err("another command says that it runs this".into());
        }
        if !start.plane.is_local() {
            return Err("it is only for rooms".into());
        }
        Ok(Box::new(InSmoke {
            from: table
                .get("from_s")
                .and_then(toml::Value::as_float)
                .and_then(Micros::from_seconds),
            gives_up: table.contains_key("gives_up"),
            taken: 0,
            last: Micros(0),
            known: 0,
            unknown: 0,
            late_us: 0,
            off_m: 0.0,
        }))
    }
}

impl Participant for InSmoke {
    fn step(&mut self, step: &mut Step<'_>) -> Result<(), Cause> {
        self.last = step.time;
        match step.solution {
            Some(solution) => {
                let off = (solution.position - step.state.position).norm().get::<meter>();
                self.known = self.known.saturating_add(1);
                self.late_us = self.late_us.max(step.time.0.saturating_sub(solution.time.0));
                self.off_m = self.off_m.max(off);
            }
            None => self.unknown = self.unknown.saturating_add(1),
        }
        if self.from.is_none_or(|from| step.time < from) {
            return Ok(());
        }
        if self.gives_up {
            return Err("it is too thick".into());
        }
        let scans = u32::try_from(step.scans.len())?;
        self.taken = self.taken.saturating_add(scans);
        step.scans.clear();
        step.records
            .push(Record::new("taken", &serde_json::json!({"scans": self.taken}))?);
        Ok(())
    }

    fn introduce(&mut self) -> Result<Vec<Record>, Cause> {
        Ok(match self.from {
            Some(from) => vec![Record::new("begins", &serde_json::json!({"at_us": from.0}))?],
            None => Vec::new(),
        })
    }

    fn summary(&self) -> Option<ExtensionSummary> {
        Some(ExtensionSummary {
            text: format!("The smoke took {} scans.", self.taken),
            results: serde_json::Map::from_iter([
                ("last_us".into(), self.last.0.into()),
                ("known".into(), self.known.into()),
                ("unknown".into(), self.unknown.into()),
                ("late_us".into(), self.late_us.into()),
                ("off_m".into(), self.off_m.into()),
            ]),
        })
    }
}

#[test]
fn an_extension_takes_part_in_a_drive() {
    let folder = folder("extension");
    let table = toml::from_str("from_s = 5.0").unwrap();
    let summary = run_extended(&drive(TWO_ROOMS, &[[1.0, 1.0]], &folder), &Smoke, table).unwrap();
    // The robot stands still without its lidar, and nobody waits longer than 10 s.
    assert_eq!(summary.stopped, Some(Stopped::NoLidar));
    let (name, said) = summary.extension.as_ref().unwrap();
    assert_eq!(*name, "smoke");
    assert!(
        summary.to_string().ends_with(&format!("\n\n{}", said.text)),
        "{summary}"
    );

    let (mut scans, mut begins, mut taken) = (Vec::new(), 0, Vec::new());
    for item in read_log(&folder.join("drive.mcap")) {
        let LogItem::Extra { name, time, .. } = item else {
            continue;
        };
        match name.as_str() {
            "scan" => scans.push(time.0),
            "smoke/begins" => begins += 1,
            "smoke/taken" => taken.push(time.0),
            _ => {}
        }
    }
    assert!(!scans.is_empty() && scans.iter().all(|time| *time < 5_000_000));
    assert_eq!((begins, taken.first()), (1, Some(&5_000_000)));
    assert_eq!(taken.last().copied(), said.results["last_us"].as_u64());
    // It was told in every step where the pilot thought the robot was: 10 ms ago, and in the frame of the room.
    assert_eq!(said.results["late_us"], serde_json::json!(10_000));
    let told = |key: &str| said.results[key].as_f64().unwrap();
    assert!(
        told("known") > 1_000.0 && said.results["unknown"] == serde_json::json!(0),
        "{:?}",
        said.results
    );
    assert!(told("off_m") < 0.1, "{:?}", said.results);
}

#[test]
fn a_drive_is_the_same_with_an_idle_extension() {
    let (with, without) = (folder("extension_idle"), folder("extension_none"));
    let goals = [[1.0, 1.0]];
    let mut summary = run_extended(&drive(TWO_ROOMS, &goals, &with), &Smoke, Table::new()).unwrap();
    summary.extension = None;
    assert_eq!(summary, run(&drive(TWO_ROOMS, &goals, &without)).unwrap());
    for name in ["drive.mcap", "track.svg", "map.pgm"] {
        let bytes = |folder: &Path| fs::read(folder.join(name)).unwrap();
        assert!(bytes(&with) == bytes(&without), "{name}");
    }
}

#[test]
fn a_drive_ends_with_an_extension_that_fails() {
    let folder = folder("extension_fails");
    let mut config = drive(TWO_ROOMS, &[[1.0, 1.0]], &folder);
    let table: Table = toml::from_str("from_s = 1.0\ngives_up = true").unwrap();
    let error = run_extended(&config, &Smoke, table.clone()).unwrap_err();
    assert_eq!(error.to_string(), "the extension `smoke` failed: it is too thick");
    assert_eq!(fs::read_dir(&folder).unwrap().count(), 0);

    config.origin = Some(
        Geodetic::new(
            LatitudeLongitude {
                latitude: Angle::new::<degree>(47.0),
                longitude: Angle::new::<degree>(8.0),
            },
            Length::default(),
        )
        .unwrap(),
    );
    let error = run_extended(&config, &Smoke, table).unwrap_err();
    assert_eq!(error.to_string(), "[smoke]: it is only for rooms");
}

#[test]
fn the_config_of_a_drive_can_have_the_table_of_an_extension() {
    let folder = folder("extension_config");
    fs::create_dir_all(&folder).unwrap();
    let path = folder.join("drive.toml");
    let example = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/drive.toml");
    let plain = fs::read_to_string(&example).unwrap();
    fs::write(&path, format!("{plain}\n[smoke]\nfrom_s = 1.0\n")).unwrap();
    let Extended { config, table, .. } = DriveFile::read_extended(&path, None, &Smoke).unwrap();
    assert_eq!(config, DriveFile::read(&example).unwrap());
    assert_eq!(table.unwrap()["from_s"].as_float(), Some(1.0));
    let error = DriveFile::read(&path).unwrap_err().to_string();
    assert!(error.contains("unknown field `smoke`"), "{error}");
}

/// Extracts all scan poses from a drive or replay log, in order.
fn scan_poses(log: &Path) -> Vec<strapdown::PlanarPose> {
    LogReader::open(log)
        .unwrap()
        .filter_map(|record| ScanRecord::from_item(&record.unwrap().item).unwrap())
        .map(|scan| scan.on_the_map)
        .collect()
}

#[test]
fn drive_cli_replays_a_recording_bit_for_bit_including_delayed_odometry() {
    let folder = folder("cli-replay");
    let wheels_out = folder.join("wheels");
    run(&drive(TWO_ROOMS, &[[3.0, 7.0]], &wheels_out)).unwrap();
    let wheels_log = wheels_out.join("drive.mcap");

    // 1. `--replay` without a config file gives bit-for-bit identical scan poses and all output files.
    let replayed_out = folder.join("replayed-wheels");
    let done = brant_drive(&[
        "--replay",
        wheels_log.to_str().unwrap(),
        "-o",
        replayed_out.to_str().unwrap(),
    ]);
    let stdout = String::from_utf8(done.stdout).unwrap();
    assert!(done.status.success(), "{}", String::from_utf8_lossy(&done.stderr));
    assert!(
        stdout.contains("The replay ran") && stdout.contains("error on the map"),
        "{stdout}"
    );
    for name in ["replay.mcap", "map.yaml", "map.pgm", "track.svg"] {
        assert!(replayed_out.join(name).is_file(), "missing {name}");
    }
    let original_poses = scan_poses(&wheels_log);
    let replayed_log = replayed_out.join("replay.mcap");
    assert!(LogReader::open(&replayed_log).unwrap().is_local());
    let replayed_poses = scan_poses(&replayed_log);
    assert!(original_poses.len() > 20);
    assert_eq!(format!("{original_poses:?}"), format!("{replayed_poses:?}"));

    // 2. Delayed visual odometry + IMU gives bit-for-bit identical poses when replayed with the same `[sensors.imu]`.
    let vio_out = folder.join("vio");
    let vio_sensors = "[[sensors.odometry]]\nkind = 'visual'\n[sensors.imu]\nmodel = 'icm42688p'\n[sensors.lidar]\n";
    run(&drive_with(vio_sensors, &vio_out).unwrap()).unwrap();
    let vio_log = vio_out.join("drive.mcap");

    let vio_cfg = folder.join("vio-replay.toml");
    let vio_replayed = folder.join("replayed-vio");
    fs::write(
        &vio_cfg,
        format!(
            "[source]\nkind = \"recording\"\npath = {vio_log:?}\n\n[sensors.imu]\nmodel = \"icm42688p\"\n\n[output]\nfolder = {vio_replayed:?}\n"
        ),
    )
    .unwrap();
    let done = brant_drive(&[vio_cfg.to_str().unwrap()]);
    assert!(done.status.success(), "{}", String::from_utf8_lossy(&done.stderr));
    let original_vio = scan_poses(&vio_log);
    let replayed_vio = scan_poses(&vio_replayed.join("replay.mcap"));
    assert!(original_vio.len() > 20);
    assert_eq!(format!("{original_vio:?}"), format!("{replayed_vio:?}"));

    // 3. Refuses overwriting the input log itself.
    let before_bytes = fs::read(replayed_out.join("replay.mcap")).unwrap();
    for name in ["replay.mcap", "track.svg", "map.yaml", "map.pgm"] {
        let input_replay = replayed_out.join(name);
        if name != "replay.mcap" {
            fs::write(&input_replay, &before_bytes).unwrap();
        }
        let refused = brant_drive(&[
            "--replay",
            input_replay.to_str().unwrap(),
            "-o",
            replayed_out.to_str().unwrap(),
        ]);
        assert_eq!(refused.status.code(), Some(1), "{name}");
        assert!(String::from_utf8_lossy(&refused.stderr).contains("input log"));
        assert!(fs::read(&input_replay).unwrap() == before_bytes);
    }

    // 4. Refuses simulation-only flags when replaying.
    for extra in [&["--seed", "2"][..], &["--to", "1,1"], &["--rooms", "rooms.toml"]] {
        let mut args = vec!["--replay", wheels_log.to_str().unwrap()];
        args.extend_from_slice(extra);
        let refused = brant_drive(&args);
        assert_eq!(refused.status.code(), Some(1), "{extra:?}");
        assert!(
            String::from_utf8_lossy(&refused.stderr).contains(extra[0]),
            "{extra:?}: {}",
            String::from_utf8_lossy(&refused.stderr)
        );
    }

    // 5. Refuses a log with no lidar scans (such as a flight log).
    let flight_log = folder.join("no-scans.mcap");
    let mut writer =
        strapdown_cli::log::LogWriter::start_local(&flight_log, fs::File::create(&flight_log).unwrap()).unwrap();
    for record in LogReader::open(&wheels_log).unwrap() {
        let record = record.unwrap();
        if matches!(record.item, LogItem::Start(_) | LogItem::Event(_)) {
            writer.write(record.vehicle, &record.item).unwrap();
        }
    }
    writer.finish().unwrap();
    let no_scans_out = folder.join("no-scans-out");
    let refused = brant_drive(&[
        "--replay",
        flight_log.to_str().unwrap(),
        "-o",
        no_scans_out.to_str().unwrap(),
    ]);
    assert_eq!(refused.status.code(), Some(1));
    assert!(String::from_utf8_lossy(&refused.stderr).contains("no lidar scans"));
}
