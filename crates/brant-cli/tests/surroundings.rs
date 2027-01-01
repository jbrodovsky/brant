//! What stands around a vehicle: a flight, a drive and a trip take the same file, and each meets what is in its way.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use std::fs;
use std::path::{Path, PathBuf};

use brant::world::{Body, Footprint, Surroundings};
use brant_cli::config::{
    CameraSensorConfig, CurrentConfig, DriveFile, DriveSource, FlightConfig, FlightSource, MissionSource, SailConfig,
    SailSource, WavesConfig, WindConfig,
};
use brant_cli::drive::{self, DriveConfig, DriveError, DriveSummary};
use brant_cli::fly::{self, BadEnd, FlightError, FlightPart, FlightSummary};
use brant_cli::sail;
use brant_cli::scene::Environment;
use brant_cli::scene::{SceneRecord, TakenPicture};
use strapdown::Geodetic;
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::angle::degree;
use strapdown::uom::si::f64::Length;
use strapdown::uom::si::length::meter;
use strapdown_cli::log::{LogItem, LogReader};

/// 40 m to the north and back, 10 m above the start.
const NORTH: &str = r#"
[[item]]
kind = "take-off"
height_m = 10.0
[[item]]
kind = "waypoint"
north_m = 40.0
east_m = 0.0
height_m = 10.0
[[item]]
kind = "land"
"#;

/// Two rooms of 4 by 4 m with a door of 1 m between them.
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

/// A new folder with the mission, the rooms and these `surroundings`.
fn folder(name: &str, surroundings: &str) -> PathBuf {
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join("surroundings").join(name);
    if folder.exists() {
        fs::remove_dir_all(&folder).unwrap();
    }
    fs::create_dir_all(&folder).unwrap();
    for (file, text) in [
        ("mission.toml", NORTH),
        ("rooms.toml", TWO_ROOMS),
        ("around.toml", surroundings),
    ] {
        fs::write(folder.join(file), text).unwrap();
    }
    folder
}

fn example(name: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples").join(name)
}

/// Puts what is in this file around the vehicle.
fn put_around(source: &mut FlightSource, file: PathBuf) {
    let FlightSource::Simulator { surroundings, .. } = source else {
        panic!("not simulated");
    };
    *surroundings = Some(file);
}

/// The multirotor in still air, on the Earth.
fn flight(folder: &Path) -> FlightConfig {
    let mut config = FlightConfig::read(&example("multirotor.toml")).unwrap();
    config.leg = Vec::new();
    config.mission = Some(MissionSource {
        file: folder.join("mission.toml"),
    });
    config.sensors = None;
    if let FlightSource::Simulator { wind, .. } = &mut config.source {
        *wind = WindConfig::None {};
    }
    put_around(&mut config.source, folder.join("around.toml"));
    config.output.folder = folder.join("out");
    config
}

fn trip(folder: &Path) -> SailConfig {
    let mut config = SailConfig::new(folder.join("mission.toml"), folder.join("out"));
    config.estimator.baro = true;
    config.estimator.mag = true;
    let (surroundings, _, _) = water_of(&mut config);
    *surroundings = Some(folder.join("around.toml"));
    config
}

/// What a trip says about its surroundings, its current and its waves.
const fn water_of(
    config: &mut SailConfig,
) -> (
    &mut Option<PathBuf>,
    &mut Option<CurrentConfig>,
    &mut Option<WavesConfig>,
) {
    let SailSource::Simulator {
        surroundings,
        current,
        waves,
        ..
    } = &mut config.source
    else {
        panic!("not simulated");
    };
    (surroundings, current, waves)
}

fn drive_through(folder: &Path) -> Result<DriveSummary, DriveError> {
    let mut file = DriveFile::new(folder.join("out"));
    file.source = DriveSource::Simulator {
        seed: 1,
        date: None,
        rooms: Some(folder.join("rooms.toml")),
        surroundings: Some(folder.join("around.toml")),
        gnss_outage: None,
    };
    file.goal = vec![brant_cli::config::PlaceConfig {
        north_m: 1.0,
        east_m: 1.0,
    }];
    drive::run(&DriveConfig::try_from(&file)?)
}

/// What the vehicle ran into, and on which item of its mission.
fn ran_into(result: Result<FlightSummary, FlightError>) -> (String, FlightPart) {
    match result {
        Err(FlightError::EndedBadly {
            cause: BadEnd::RanInto(touched),
            part,
            time,
            log,
            ..
        }) => {
            // The moment in which it touches is part of the log.
            let truths = LogReader::open(&log.unwrap())
                .unwrap()
                .filter_map(|item| match item.unwrap().item {
                    LogItem::Truth(truth) => Some(truth.time),
                    _ => None,
                });
            assert_eq!(truths.last(), Some(time));
            (touched.to_string(), part)
        }
        Err(error) => panic!("{error}"),
        Ok(summary) => panic!("{summary}"),
    }
}

/// Heights that go up to the north by `rise` for every 5 m, starting `rows` times 5 m south of the map's northern edge, which is 100 m
/// north of the start. The northern half of the picture is white.
fn slope(folder: &Path, rows: u32, rise: u16) -> &'static str {
    let height = |x: u32, y: u32| {
        assert!(x < 40);
        let steps = u16::try_from(rows.saturating_sub(y)).unwrap();
        image::Luma([steps.saturating_mul(rise)])
    };
    let half = |_: u32, y: u32| image::Rgb([if y < 20 { 255_u8 } else { 0 }; 3]);
    image::ImageBuffer::from_fn(40, 40, height)
        .save(folder.join("heights.png"))
        .unwrap();
    image::ImageBuffer::from_fn(40, 40, half)
        .save(folder.join("picture.png"))
        .unwrap();
    r#"
[terrain]
heights = "heights.png"
picture = "picture.png"
south_west_m = [-100, -100]
size_m = [200, 200]
height_step_m = 0.01
credit = "nobody"
"#
}

/// The mission that ends 25 m to the north.
const AWAY: &str = r#"
[[item]]
kind = "take-off"
height_m = 15.0
[[item]]
kind = "waypoint"
north_m = 25.0
east_m = 0.0
height_m = 15.0
[[item]]
kind = "land"
"#;

/// How much farther the vehicle truly was from the middle of the Earth at the end than at the beginning, and how far its nose was up in
/// degrees at the end.
fn climb_and_pitch(log: &Path) -> (f64, f64) {
    let states: Vec<_> = LogReader::open(log)
        .unwrap()
        .filter_map(|record| match record.unwrap().item {
            LogItem::Truth(truth) => Some(truth.state),
            _ => None,
        })
        .collect();
    let (first, last) = (states[0], states.last().unwrap());
    let north_east_down = Geodetic::from_ecef(&last.position).unwrap().ned_to_ecef();
    let angles = (north_east_down.inverse() * last.attitude).roll_pitch_heading();
    let climb = last.position.get::<meter>().norm() - first.position.get::<meter>().norm();
    (climb, angles.pitch.get::<degree>())
}

#[test]
fn a_multirotor_lands_on_real_ground() {
    let folder = folder("slope", "");
    fs::write(folder.join("around.toml"), slope(&folder, 40, 100)).unwrap();
    fs::write(folder.join("mission.toml"), AWAY).unwrap();
    let config = flight(&folder);
    let summary = fly::run(&config).unwrap();
    assert!(summary.mission.unwrap().touchdown.is_some());
    let (climb, pitch) = climb_and_pitch(&folder.join("out/flight.mcap"));
    assert!((4.0..6.0).contains(&climb), "it stands {climb} m above the start");
    // A fifth is 11.3 degrees.
    assert!((10.8..11.8).contains(&pitch), "its nose is {pitch} degrees up");
}

/// The pictures of a flight, as the log has them.
fn pictures(log: &Path) -> Vec<TakenPicture> {
    LogReader::open(log)
        .unwrap()
        .filter_map(|record| match SceneRecord::from_item(&record.unwrap().item).unwrap() {
            Some((_, SceneRecord::Camera(taken))) => Some(taken),
            _ => None,
        })
        .collect()
}

#[test]
fn a_camera_takes_pictures_of_the_ground_below() {
    let folder = folder("camera", "");
    fs::write(folder.join("around.toml"), slope(&folder, 40, 100)).unwrap();
    fs::write(folder.join("mission.toml"), AWAY).unwrap();
    // One of an older flight, and something that isn't ours.
    fs::create_dir_all(folder.join("out/camera")).unwrap();
    for file in ["900000.jpg", "notes.jpg"] {
        fs::write(folder.join("out/camera").join(file), "").unwrap();
    }
    let mut config = flight(&folder);
    let mut sensors = config.sensors_on_board();
    sensors.camera = Some(CameraSensorConfig {
        width_px: 160,
        height_px: 120,
        interval_s: 2.0,
        ..CameraSensorConfig::default()
    });
    config.sensors = Some(sensors);
    fly::run(&config).unwrap();

    let out = folder.join("out");
    let taken = pictures(&out.join("flight.mcap"));
    let list = fs::read_to_string(out.join("camera/pictures.csv")).unwrap();
    assert_eq!(list.lines().count(), taken.len() + 1);
    assert!(!out.join("camera/900000.jpg").exists() && out.join("camera/notes.jpg").exists());
    let about = fs::read_to_string(out.join("camera/camera.toml")).unwrap();
    let about: toml::Table = about.parse().unwrap();
    assert_eq!(about["credit"].as_str(), Some("nobody"));
    assert!((about["focal_px"].as_float().unwrap() - 114.25).abs() < 0.01);

    // The ground is white from the start on to the north. High above it, the camera sees both halves, and the white one is on top
    // because the vehicle points there. That is during the climb: once it speeds up, it leans, and the camera looks back.
    let high = taken.iter().find(|taken| taken.place_m[2] > 12.0).unwrap();
    let picture = image::open(out.join("camera").join(&high.file)).unwrap().into_luma8();
    assert_eq!(picture.dimensions(), (160, 120));
    assert!(high.place_m[0].abs() < 3.0, "{high:?}");
    let (top, bottom) = (picture.get_pixel(80, 5).0[0], picture.get_pixel(80, 114).0[0]);
    assert!(top > 200 && bottom < 50, "{top} above {bottom}");
}

/// The pictures of the last flight that went well belong to its log, which a flight that fails leaves alone as well.
#[test]
fn a_flight_that_fails_leaves_the_older_pictures_alone() {
    let folder = folder("failed_camera", "");
    fs::write(folder.join("around.toml"), slope(&folder, 18, 300)).unwrap();
    let out = folder.join("out");
    fs::create_dir_all(out.join("camera")).unwrap();
    for file in ["000001.jpg", "900000.jpg", "pictures.csv", "camera.toml"] {
        fs::write(out.join("camera").join(file), "older").unwrap();
    }
    let mut config = flight(&folder);
    let mut sensors = config.sensors_on_board();
    sensors.camera = Some(CameraSensorConfig {
        width_px: 16,
        height_px: 12,
        interval_s: 2.0,
        ..CameraSensorConfig::default()
    });
    config.sensors = Some(sensors);
    let Err(FlightError::EndedBadly { log, .. }) = fly::run(&config) else {
        panic!()
    };
    for file in ["000001.jpg", "900000.jpg", "pictures.csv", "camera.toml"] {
        assert_eq!(
            fs::read_to_string(out.join("camera").join(file)).unwrap(),
            "older",
            "{file}"
        );
    }
    let taken = pictures(&log.unwrap());
    assert_ne!(taken.len(), 0);
    for taken in taken {
        let picture = image::open(out.join("failed-camera").join(&taken.file)).unwrap();
        assert_eq!(picture.width(), 16);
    }
    let names = fs::read_dir(&out)
        .unwrap()
        .map(|entry| entry.unwrap().file_name().into_string().unwrap());
    assert!(!names.into_iter().any(|name| name.contains("unfinished")));
}

#[test]
fn a_camera_that_nothing_can_use_is_refused() {
    let folder = folder("no_camera", "");
    let camera = Some(CameraSensorConfig::default());
    let mut on_legs = FlightConfig::read(&example("multirotor.toml")).unwrap();
    on_legs.sensors.as_mut().unwrap().camera = camera;
    let mut wrong = flight(&folder);
    let mut sensors = wrong.sensors_on_board();
    sensors.camera = Some(CameraSensorConfig {
        field_of_view_deg: 190.0,
        ..CameraSensorConfig::default()
    });
    wrong.sensors = Some(sensors);
    for (config, why) in [(on_legs, "camera"), (wrong, "field_of_view_deg")] {
        let refused = fly::check(&config).unwrap_err().to_string();
        assert!(refused.contains(why), "{refused}");
    }
    let mut afloat = trip(&folder);
    let mut sensors = afloat.sensors_on_board();
    sensors.camera = camera;
    afloat.sensors = Some(sensors);
    let refused = sail::run(&afloat).unwrap_err().to_string();
    assert!(refused.contains("camera"), "{refused}");
}

/// What is drawn of a hill is where the vehicle touches it: on the slope, and not in it.
#[test]
fn a_hill_on_real_ground_is_drawn_on_it() {
    let folder = folder("hill_on_slope", "");
    let hill = "[[hill]]\nnorth_m = 20\neast_m = 0\nheight_m = 6\nwidth_m = 40\n";
    let path = folder.join("around.toml");
    fs::write(&path, format!("{hill}{}", slope(&folder, 40, 100))).unwrap();
    let surroundings = Surroundings::load(&path).unwrap();
    let body = Body {
        footprint: Footprint::Round(Length::new::<meter>(0.2)),
        below: Length::new::<meter>(0.1),
        above: Length::new::<meter>(0.1),
    };
    let environment = Environment::new(&surroundings, None, &body);
    let [mesh] = &environment.hills[..] else { panic!() };
    for (row, heights) in mesh.heights_m.iter().enumerate() {
        for (column, height) in heights.iter().enumerate() {
            let place = Vector2::from(mesh.south_west_m) + Vector2::new(row as f64, column as f64) * mesh.step_m;
            assert!(
                (height - surroundings.ground_at(place)).abs() < 1e-3,
                "{height} at {place}"
            );
        }
    }
    // The slope alone is 4 m up there.
    assert!(
        (mesh.heights_m[12][12] - 10.0).abs() < 0.3,
        "{}",
        mesh.heights_m[12][12]
    );
}

#[test]
fn a_multirotor_runs_into_real_ground_that_it_does_not_fly_over() {
    let folder = folder("steep", "");
    fs::write(folder.join("around.toml"), slope(&folder, 18, 300)).unwrap();
    let Err(FlightError::EndedBadly { cause, part, .. }) = fly::run(&flight(&folder)) else {
        panic!()
    };
    assert!(matches!(cause, BadEnd::HitTheGround { .. }), "{cause}");
    assert_eq!(part, FlightPart::Item(2));
}

#[test]
fn only_a_flight_on_the_earth_has_real_ground() {
    let folder = folder("no_slope", "");
    fs::write(folder.join("around.toml"), slope(&folder, 40, 100)).unwrap();
    let why = "[terrain]";
    let refused = sail::run(&trip(&folder)).unwrap_err().to_string();
    assert!(refused.contains(why), "{refused}");
    let refused = drive_through(&folder).unwrap_err().to_string();
    assert!(refused.contains(why), "{refused}");
}

#[test]
fn a_multirotor_runs_into_a_building_or_a_hill_that_it_does_not_fly_over() {
    let building = |top: f64| {
        format!("[[block]]\nname = \"hangar\"\ncorners_m = [[20, -9], [30, -9], [30, 9], [20, 9]]\ntop_m = {top}\n")
    };
    let hill = |height: f64| format!("[[hill]]\nnorth_m = 20\neast_m = 0\nheight_m = {height}\nwidth_m = 30\n");
    for (name, around, expected) in [
        ("high_building", building(12.0), Some("block 1 (hangar)")),
        ("low_building", building(8.0), None),
        ("high_hill", hill(12.0), Some("hill 1")),
        ("low_hill", hill(8.0), None),
    ] {
        let config = flight(&folder(name, &around));
        fly::check(&config).unwrap();
        let result = fly::run(&config);
        match expected {
            Some(thing) => assert_eq!(ran_into(result), (thing.to_owned(), FlightPart::Item(2)), "{name}"),
            None => assert!(result.unwrap().mission.unwrap().touchdown.is_some(), "{name}"),
        }
    }
}

/// In a local frame, everything is measured from the origin of that, and not from where the vehicle starts.
#[test]
fn a_multirotor_in_a_room_flies_round_the_pillar_and_not_through_a_wall() {
    let folder = folder("room", "[[wall]]\nname = \"glass\"\ncorners_m = [[5, 0], [5, 8]]\n");
    let mut config = FlightConfig::read(&example("room.toml")).unwrap();
    config.output.folder = folder.join("out");
    config.mission = Some(MissionSource {
        file: example("room-mission.toml"),
    });
    put_around(&mut config.source, example("hall.toml"));
    assert!(fly::run(&config).unwrap().mission.unwrap().touchdown.is_some());
    put_around(&mut config.source, folder.join("around.toml"));
    assert_eq!(
        ran_into(fly::run(&config)),
        ("wall 1 (glass)".to_owned(), FlightPart::Item(2))
    );
}

#[test]
fn a_boat_runs_into_a_quay() {
    let config = trip(&folder(
        "quay",
        "[[block]]\nname = \"quay\"\ncorners_m = [[20, -9], [25, -9], [25, 9], [20, 9]]\ntop_m = 1.5\n",
    ));
    assert_eq!(
        ran_into(sail::run(&config)),
        ("block 1 (quay)".to_owned(), FlightPart::Item(2))
    );
}

/// It doesn't matter which of the two files says how the water moves, but only one may.
#[test]
fn water_can_be_in_either_file() {
    let water = "[water]\ncurrent = { to_north_m_s = 0.1, to_east_m_s = 0.3 }\n\
                 waves = { height_m = 0.2, period_s = 2.5, towards_deg = 90 }\n";
    let folder = folder("water", water);
    let around = trip(&folder);
    let mut source = around.clone();
    source.output.folder = folder.join("other");
    let (surroundings, current, waves) = water_of(&mut source);
    let file = surroundings.take();
    *current = Some(CurrentConfig {
        to_north_m_s: 0.1,
        to_east_m_s: 0.3,
    });
    *waves = Some(WavesConfig {
        height_m: 0.2,
        period_s: 2.5,
        towards_deg: 90.0,
    });
    assert_eq!(sail::run(&around).unwrap(), sail::run(&source).unwrap());
    let log = |config: &SailConfig| fs::read(config.output.folder.join("sail.mcap")).unwrap();
    assert!(log(&around) == log(&source));
    *water_of(&mut source).0 = file;
    let error = sail::check(&source).unwrap_err().to_string();
    assert!(error.contains("leave out `current` and `waves`"), "{error}");
    // Still water is said, too.
    let (_, current, waves) = water_of(&mut source);
    (*current, *waves) = (Some(CurrentConfig::default()), None);
    let error = sail::check(&source).unwrap_err().to_string();
    assert!(error.contains("leave out `current` and `waves`"), "{error}");
}

/// Its config has no section for the water, so nobody would find the mistake there.
#[test]
fn water_that_cannot_be_is_blamed_on_its_file() {
    for (name, water, part) in [
        ("fast", "current = { to_north_m_s = -1.4, to_east_m_s = 0 }", "current"),
        (
            "turned",
            "waves = { height_m = 0.2, period_s = 2.5, towards_deg = 400 }",
            "waves",
        ),
    ] {
        let error = sail::check(&trip(&folder(name, &format!("[water]\n{water}\n")))).unwrap_err();
        let error = error.to_string();
        assert!(
            error.contains(&format!("{part} in [water] of ")) && error.contains("around.toml"),
            "{error}"
        );
        assert!(!error.contains("[source"), "{error}");
    }
}

/// Hills mean nothing in a building, whose floor is level.
#[test]
fn a_robot_drives_through_a_hill_and_never_starts_in_a_block() {
    let hill = "[[hill]]\nnorth_m = 2\neast_m = 3\nheight_m = 1\nwidth_m = 20\n";
    let summary = drive_through(&folder("hill", hill)).unwrap();
    assert!(summary.is_success(), "{summary}");
    let block = "[[block]]\ncorners_m = [[0.2, 0.2], [1.8, 0.2], [1.8, 1.8], [0.2, 1.8]]\n";
    let error = drive_through(&folder("in_a_block", block)).unwrap_err().to_string();
    assert!(error.contains("[source]") && error.contains("surroundings"), "{error}");
}

/// The lidar doesn't see what is lower than itself, and the robot passes under a table.
#[test]
fn a_robot_touches_what_is_low_and_passes_under_a_table() {
    let door = "corners_m = [[1.5, 3.8], [2.5, 3.8], [2.5, 4.3], [1.5, 4.3]]";
    let step = drive_through(&folder(
        "step",
        &format!("[[block]]\nname = \"step\"\n{door}\ntop_m = 0.05\n"),
    ));
    let step = step.unwrap();
    assert!(!step.is_success(), "{step}");
    assert!(step.to_string().contains("It touched block 1 (step)."), "{step}");
    let table = drive_through(&folder("table", &format!("[[block]]\n{door}\nbottom_m = 0.6\n"))).unwrap();
    assert!(table.is_success(), "{table}");
}

/// The robot maps a box that stands in the room, and keeps away from it on its way.
#[test]
fn a_robot_goes_round_a_pillar_that_its_lidar_sees() {
    let folder = folder("pillar", "[[pillar]]\nnorth_m = 2.8\neast_m = 2.5\nradius_m = 0.3\n");
    let summary = drive_through(&folder).unwrap();
    assert!(summary.is_success(), "{summary}");
    let map = fs::read(folder.join("out/map.pgm")).unwrap();
    let without = self::folder("no_pillar", "");
    drive_through(&without).unwrap();
    assert!(map != fs::read(without.join("out/map.pgm")).unwrap());
}

#[test]
fn what_cannot_be_is_refused_before_anything_is_written() {
    let refused = |name: &str, around: &str, parts: &[&str]| {
        let folder = folder(name, around);
        let errors = [
            fly::check(&flight(&folder)).unwrap_err().to_string(),
            fly::run(&flight(&folder)).unwrap_err().to_string(),
            sail::check(&trip(&folder)).unwrap_err().to_string(),
            drive_through(&folder).map(drop).unwrap_err().to_string(),
        ];
        assert!(!folder.join("out").exists());
        for (error, part) in errors
            .iter()
            .flat_map(|error| parts.iter().map(move |part| (error, part)))
        {
            assert!(error.contains(part), "no {part} in {error}");
        }
    };
    refused(
        "no_radius",
        "[[pillar]]\nnorth_m = 0\neast_m = 0\nradius_m = -1",
        &["`[[pillar]] number 1`", "radius"],
    );
    refused("unknown", "[[tree]]\nnorth_m = 0", &["tree"]);

    let on_the_start = folder(
        "start",
        "[[wall]]\nname = \"fence\"\ncorners_m = [[0.1, -5], [0.1, 5]]\n",
    );
    for error in [fly::check(&flight(&on_the_start)), sail::check(&trip(&on_the_start))] {
        let error = error.unwrap_err().to_string();
        assert!(
            error.contains("the vehicle would touch wall 1 (fence) at its start"),
            "{error}"
        );
    }
    let mut legs = FlightConfig::read(&example("multirotor.toml")).unwrap();
    put_around(&mut legs.source, on_the_start.join("around.toml"));
    let error = fly::check(&legs).unwrap_err().to_string();
    assert!(error.contains("legs begin in the air"), "{error}");
}
