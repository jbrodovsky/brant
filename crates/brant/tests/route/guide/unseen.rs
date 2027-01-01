//! Whether a robot gets over ground of which its map says nothing.

use brant::map::{GridConfig, MapError, OccupancyGrid};
use brant::route::{Guide, GuideConfig, Progress, Reason, RouteError, Rule, Speeds, Unseen, Zone};
use brant::world::{FloorPlan, LidarConfig, LidarRobot, position};
use std::sync::Arc;
use strapdown::nalgebra::Vector2;
use strapdown_physics::Seed;

use super::{Drive, config};

/// A long wall in a field, with a hut behind it.
fn field() -> FloorPlan {
    let plan = "name = \"field\"\nstart = { north = 0.0, east = 0.0 }\n\
                walls = [[[8.0, -6.0], [8.0, 9.0]], [[14.0, -1.0], [14.0, 1.0], [17.0, 1.0], [17.0, -1.0], [14.0, -1.0]]]";
    FloorPlan::from_toml(plan).unwrap()
}

/// A robot in the field that has seen nothing yet.
fn drive(unseen: Unseen, zones: Vec<Zone>) -> Drive {
    let map = OccupancyGrid::new(GridConfig::default()).unwrap();
    let config = GuideConfig { unseen, ..config() };
    let layers = zones.into_iter().map(|zone| Arc::new(zone) as _).collect();
    Drive {
        robot: LidarRobot::new(field(), LidarConfig::small(), Seed::single(1)).unwrap(),
        guide: Guide::new(&map, config).unwrap().with_layers(layers),
        speeds: Speeds::default(),
    }
}

/// How far the robot is from a place.
fn off(drive: &Drive, goal: [f64; 2]) -> f64 {
    (position(&drive.robot.pose()) - Vector2::from(goal)).norm()
}

#[test]
fn it_goes_far_beyond_its_map_and_around_what_it_sees() {
    let mut drive = drive(Unseen::Open, Vec::new());
    for goal in [[25.0, 0.0], [-3.0, -4.0]] {
        assert_eq!(drive.go_to(goal, None), Progress::Arrived);
        assert!(off(&drive, goal) < 0.06, "{}", off(&drive, goal));
    }
}

#[test]
fn it_does_not_go_there_unless_it_may() {
    let mut drive = drive(Unseen::Closed, Vec::new());
    let refused = drive.guide.go_to([25.0, 0.0].into(), None);
    assert!(matches!(refused, Err(RouteError::GoalTaken)), "{refused:?}");
}

#[test]
fn a_closed_zone_holds_on_unseen_ground() {
    let zone = |[south, west]: [f64; 2], [north, east]: [f64; 2]| {
        let corners = [[south, west], [south, east], [north, east], [north, west]];
        Zone::new(corners.map(Vector2::from).to_vec(), Rule::Closed).unwrap()
    };
    // A ditch from one end of the cells to the other, and beyond.
    let mut drive = drive(Unseen::Open, vec![zone([3.0, -60.0], [4.0, 60.0])]);
    assert_eq!(drive.go_to([6.0, 0.0], None), Progress::GaveUp(Reason::NoWay));
    let refused = drive.guide.go_to([3.5, 0.0].into(), None);
    assert!(matches!(refused, Err(RouteError::GoalTaken)), "{refused:?}");
}

#[test]
fn a_goal_that_is_too_far_is_refused_and_the_old_one_stays() {
    let mut drive = drive(Unseen::Open, Vec::new());
    drive.guide.go_to([2.0, 0.0].into(), None).unwrap();
    for far in [1e6, 1e300, f64::NAN] {
        let refused = drive.guide.go_to([far, 0.0].into(), None);
        assert!(
            matches!(refused, Err(RouteError::Map(MapError::TooLarge { .. }))),
            "{refused:?}"
        );
    }
    let end = (0..2_000).find_map(|_| drive.tick().filter(|progress| *progress == Progress::Arrived));
    assert!(end.is_some() && off(&drive, [2.0, 0.0]) < 0.06);
}
