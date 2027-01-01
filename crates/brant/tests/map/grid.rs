//! Maps of simulated rooms from true poses, compared with the floor plans.
// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use std::fs;

use brant::map::{Cell, GridConfig, LaserScan, MapError, OccupancyGrid, ScanPoints};
use brant::world::{FloorPlan, LidarConfig, LidarRobot, Seen, Wall};
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::angle::radian;
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length::meter;
use strapdown::{Micros, PlanarPose};
use strapdown_physics::Seed;

fn metres(number: f64) -> Length {
    Length::new::<meter>(number)
}

/// Its lidar is neither in the middle nor straight ahead.
fn robot(plan: FloorPlan) -> LidarRobot {
    let lidar = LidarConfig {
        mounting: mounting(),
        ..LidarConfig::small()
    };
    LidarRobot::new(plan, lidar, Seed::single(1)).unwrap()
}

fn mounting() -> PlanarPose {
    PlanarPose {
        north: metres(0.05),
        east: metres(-0.04),
        heading: Angle::new::<radian>(0.5),
    }
}

/// Adds the scans among what the robot saw, from where it truly was.
fn add(map: &mut OccupancyGrid, robot: &LidarRobot, seen: Vec<Seen>) {
    for seen in seen {
        if let Seen::Scan(scan) = seen {
            let points = ScanPoints::straighten(&scan.view(), &mounting(), |time| robot.pose_at(time)).unwrap();
            map.add(&points, &robot.pose_at(points.taken_at())).unwrap();
        }
    }
}

fn map() -> OccupancyGrid {
    OccupancyGrid::new(GridConfig::default()).unwrap()
}

fn map_of_the_office() -> (FloorPlan, OccupancyGrid) {
    let plan = FloorPlan::office().unwrap();
    let mut map = map();
    let mut robot = robot(plan.clone());
    for place in plan.way() {
        let seen = robot.drive_to(*place).unwrap();
        add(&mut map, &robot, seen);
    }
    (plan, map)
}

fn distance_to(wall: &Wall, point: Vector2<f64>) -> f64 {
    let along = wall.to - wall.from;
    let part = ((point - wall.from).dot(&along) / along.norm_squared()).clamp(0.0, 1.0);
    (wall.from + along * part - point).norm()
}

/// Whether a cell of this kind is this one or one of the eight around it.
fn is_beside(map: &OccupancyGrid, point: Vector2<f64>, kind: Cell) -> bool {
    let steps = [-0.05, 0.0, 0.05];
    let mut around = steps
        .iter()
        .flat_map(|north| steps.map(|east| Vector2::new(*north, east)));
    around.any(|step| map.cell_at(point + step) == kind)
}

#[test]
fn the_map_of_the_office_is_its_plan() {
    let (plan, map) = map_of_the_office();
    // What is taken in the map is a wall of the plan.
    let taken: Vec<_> = map.cells().filter(|(_, cell)| *cell == Cell::Taken).collect();
    assert!(taken.len() > 2000, "{}", taken.len());
    for (middle, _) in taken {
        let distance = plan
            .walls()
            .iter()
            .map(|wall| distance_to(wall, middle))
            .fold(f64::INFINITY, f64::min);
        assert!(distance < 0.05, "{middle:?} is {distance} m from a wall");
    }
    // And the walls that the robot passed are in the map.
    let (mut there, mut missing) = (0.0, 0.0);
    for wall in plan.walls() {
        let along = wall.to - wall.from;
        for step in (0..)
            .map(|step| f64::from(step) * 0.02)
            .take_while(|way| *way < along.norm())
        {
            let point = wall.from + along.normalize() * step;
            if is_beside(&map, point, Cell::Taken) {
                there += 1.0;
            } else if is_beside(&map, point, Cell::Free) {
                missing += 1.0;
            }
        }
    }
    // Some were only seen from so flat an angle that no beam ended there.
    assert!(missing < 0.04 * there, "{there} there, {missing} missing");
}

/// Reads the image back as other tools do.
#[test]
fn a_saved_map_has_north_at_the_top() {
    let (_, map) = map_of_the_office();
    let folder = std::env::temp_dir().join(format!("brant-map-{}", std::process::id()));
    fs::create_dir_all(&folder).unwrap();
    map.save(folder.join("office.yaml")).unwrap();
    let text = fs::read_to_string(folder.join("office.yaml")).unwrap();
    // The YAML file would replace the image.
    for image in ["office.pgm", "office.PGM"] {
        assert!(matches!(map.save(folder.join(image)), Err(MapError::Unsaved(_))));
    }
    let image = fs::read(folder.join("office.pgm")).unwrap();
    fs::remove_dir_all(&folder).unwrap();

    let corner = map.south_west();
    assert!(
        text.contains(&format!("origin: [{}, {}, 0]", corner.y, corner.x)),
        "{text}"
    );
    assert!(
        text.contains("image: \"office.pgm\"\n") && text.contains("resolution: 0.05\n"),
        "{text}"
    );
    let header = format!("P5\n{} {}\n255\n", map.width(), map.height());
    let pixels = image.strip_prefix(header.as_bytes()).unwrap();
    assert_eq!(pixels.len(), map.width() * map.height());
    // The image goes from north to south, and the cells from south to north.
    let rows = pixels.chunks(map.width()).rev().flatten();
    for ((_, cell), pixel) in map.cells().zip(rows) {
        let expected = match cell {
            Cell::Free => 254,
            Cell::Unknown => 205,
            Cell::Taken => 0,
        };
        assert_eq!(*pixel, expected);
    }
    let empty = self::map().save(folder.join("empty.yaml"));
    assert!(matches!(empty, Err(MapError::Unsaved(_))));
}

#[test]
fn a_saved_map_is_the_same_when_it_is_loaded() {
    let (_, map) = map_of_the_office();
    let folder = std::env::temp_dir().join(format!("brant-map-load-{}", std::process::id()));
    fs::create_dir_all(&folder).unwrap();
    let path = folder.join("the \"office\" #1.yaml");
    map.save(&path).unwrap();
    let mut loaded = OccupancyGrid::load(&path).unwrap();
    let same = |map: &OccupancyGrid| (map.south_west(), map.width(), map.height());
    assert_eq!(same(&loaded), same(&map));
    for ((one, cell), (other, expected)) in loaded.cells().zip(map.cells()) {
        assert!((one - other).norm() < 1e-9 && cell == expected, "{one} {cell:?}");
    }
    // It can go on growing.
    let mut robot = robot(FloorPlan::office().unwrap());
    let seen = robot.drive_to(Vector2::new(5.5, 3.0)).unwrap();
    add(&mut loaded, &robot, seen);
    assert_eq!(loaded.cell_at(Vector2::new(5.5, 3.0)), Cell::Free);

    let text = fs::read_to_string(&path).unwrap();
    let image = path.with_extension("pgm");
    let bytes = fs::read(&image).unwrap();
    for (from, to) in [
        ("origin: [", "origin: [x"),
        (", 0]", ", 0.5]"),
        ("trinary", "raw"),
        ("trinary", "\"raw\""),
        ("trinary", "'raw' # as it is"),
        ("trinary", "raw # as it is"),
        ("trinary", "\"raw"),
        ("resolution: ", "resolution: -"),
        ("negate: 0", ""),
    ] {
        fs::write(&path, text.replace(from, to)).unwrap();
        assert!(
            matches!(
                OccupancyGrid::load(&path),
                Err(MapError::Unreadable { .. } | MapError::Number(_))
            ),
            "{to}"
        );
    }
    fs::write(&path, &text).unwrap();
    for bytes in [
        &bytes[..bytes.len() - 1],
        b"P2 1 1 255 0",
        b"P5 0 0 255 ",
        b"P5 99999999999 99999999999 255 x",
        b"",
    ] {
        fs::write(&image, bytes).unwrap();
        assert!(matches!(OccupancyGrid::load(&path), Err(MapError::Unreadable { .. })));
    }
    fs::remove_dir_all(&folder).unwrap();
    assert!(matches!(OccupancyGrid::load(&path), Err(MapError::File { .. })));
}

/// A box stands in the corridor while the robot sees it. Then it is gone, and the robot drives along.
#[test]
fn what_has_gone_fades_from_the_map() {
    let plan = FloorPlan::office().unwrap();
    let mut walls = plan.walls().to_vec();
    walls.push(Wall {
        from: Vector2::new(5.3, 7.0),
        to: Vector2::new(5.7, 7.0),
    });
    let with_box = FloorPlan::new("with a box", plan.start(), walls).unwrap();
    let mut map = map();
    let is_there = |map: &OccupancyGrid| is_beside(map, Vector2::new(5.5, 7.0), Cell::Taken);
    let mut waiting = robot(with_box);
    let seen = waiting.wait(1_000).unwrap();
    add(&mut map, &waiting, seen);
    assert!(is_there(&map));
    let mut driving = robot(plan);
    let seen = driving.drive_to(Vector2::new(5.5, 8.0)).unwrap();
    add(&mut map, &driving, seen);
    assert!(!is_there(&map));
}

#[test]
fn a_scan_that_saw_nothing_adds_nothing() {
    let scan = LaserScan {
        started_at: Micros(0),
        duration: Micros(100_000),
        first_angle: Angle::default(),
        angle_step: Angle::default(),
        smallest_range: metres(0.1),
        largest_range: metres(12.0),
        ranges: &[None, None],
    };
    let still = |_| PlanarPose::default();
    let points = ScanPoints::straighten(&scan, &PlanarPose::default(), still).unwrap();
    let mut map = map();
    map.add(&points, &PlanarPose::default()).unwrap();
    assert_eq!(map.cells().count(), 0);

    let turned = PlanarPose {
        heading: Angle::new::<radian>(f64::NAN),
        ..PlanarPose::default()
    };
    assert!(ScanPoints::straighten(&scan, &turned, still).is_err());
}
