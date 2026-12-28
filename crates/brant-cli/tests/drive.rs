//! `brant drive`: a robot maps rooms and drives through them, and what it says if it can't.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use std::collections::BTreeSet;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::{self, Command};

use brant_cli::config::{DriveFile, DriveRouteConfig, Output, PlaceConfig};
use brant_cli::drive::{DriveConfig, DriveError, ScanRecord, run};
use brant_map::{Mapper, MapperConfig, PoseHistory};
use brant_route::Reason;
use brant_world::{FloorPlan, LidarConfig, MotionSensors, navigator, plane};
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::length::{centimeter, meter};
use strapdown::{Estimator, Micros, SensorSample};
use strapdown_cli::log::{LogItem, LogReader};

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
        plan: FloorPlan::from_toml(plan).unwrap(),
        goals: goals.iter().copied().map(Vector2::from).collect(),
        zones: Vec::new(),
        motion: MotionSensors::wheels(),
        lidar: LidarConfig::small(),
        seed: 1,
        output: Output::new(output.to_owned()),
    }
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
    for record in LogReader::open(&folder.join("drive.mcap")).unwrap() {
        match record.unwrap().item {
            LogItem::Start(state) => {
                assert_eq!(state.position, wheels.solution().position);
                assert!((state.sigmas.position.get::<centimeter>() - 1.0).abs() < 1e-9);
            }
            LogItem::Event(event) => {
                wheels.handle(&event, &mut |_| {}).unwrap();
                history.push(event.available_at, wheels.pose()).unwrap();
            }
            LogItem::Solution { name, solution } => {
                assert_eq!((name.as_str(), solution), ("wheels", wheels.solution()));
                solutions += 1;
            }
            LogItem::Truth(truth) => {
                last_truth = Some(plane().unwrap().to_local(&truth.state.position));
                truths += 1;
            }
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
    // It sees into the closet through a gap of 20 cm, but is wider than that.
    let wall = "[[0.0, 6.4], [1.6, 6.4], [1.6, 8.0]]";
    let gap = "[[0.0, 6.4], [1.6, 6.4], [1.6, 7.1]], [[1.6, 7.3], [1.6, 8.0]]";
    let plan = TWO_ROOMS.replace(wall, gap).replace("[3.0, 6.0]]", "[2.0, 7.5]]");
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
    assert_eq!(error, "error: the robot gave a goal up or touched a wall\n");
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
                other => panic!("{other:?}"),
            },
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
            format!("{wheels}{lidar}[sensors.gnss]\n"),
            "[sensors]: gnss: a robot in rooms can't use one yet",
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
    let replayed_poses = scan_poses(&replayed_out.join("replay.mcap"));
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
    let mut writer = strapdown_cli::log::LogWriter::start(&flight_log, fs::File::create(&flight_log).unwrap()).unwrap();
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
