//! `brant drive`: a robot maps rooms and drives through them, and what it says if it can't.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use std::fs;
use std::path::{Path, PathBuf};

use brant_cli::drive::{DriveConfig, DriveError, run};
use brant_route::Reason;
use brant_world::FloorPlan;
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::length::{centimeter, meter};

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
        plan: FloorPlan::from_toml(plan).unwrap(),
        goals: goals.iter().copied().map(Vector2::from).collect(),
        seed: 1,
        output: output.to_owned(),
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
    let plot = fs::read_to_string(folder.join("drive.svg")).unwrap();
    assert_eq!(plot.matches("<circle").count(), 2);
    assert!(folder.join("map.yaml").exists() && folder.join("map.pgm").exists());
}

#[test]
fn a_second_run_gives_the_same_bytes() {
    let folders = ["once", "twice"].map(folder);
    let summaries = folders
        .each_ref()
        .map(|folder| run(&drive(TWO_ROOMS, &[[3.0, 7.0]], folder)).unwrap());
    assert_eq!(summaries[0], summaries[1]);
    for file in ["drive.svg", "map.yaml", "map.pgm"] {
        let [once, twice] = folders.each_ref().map(|folder| fs::read(folder.join(file)).unwrap());
        assert!(once == twice, "{file}");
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
    assert!(summary.to_string().contains("gave up: there is no way"), "{summary}");
}

#[test]
fn it_says_what_is_wrong_with_the_settings() {
    let no_way = TWO_ROOMS.split("way = ").next().unwrap();
    let error = run(&drive(no_way, &[[1.0, 1.0]], &folder("no-way"))).unwrap_err();
    assert!(matches!(error, DriveError::NoWay), "{error}");
    let error = run(&drive(TWO_ROOMS, &[], &folder("no-goal"))).unwrap_err();
    assert!(matches!(error, DriveError::NoGoal), "{error}");
    let error = run(&drive(TWO_ROOMS, &[[1.0, 4.05]], &folder("in-a-wall"))).unwrap_err();
    assert_eq!(
        error.to_string(),
        "can't go to 1,4.05: the robot doesn't fit where the goal is"
    );
}
