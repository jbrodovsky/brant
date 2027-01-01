//! How a robot goes on with a map of another day, and how two maps are joined.
// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use brant::map::{
    Cell, GridConfig, Localizer, LocalizerConfig, Located, MapError, MapRecord, Mapper, MapperConfig, PoseHistory,
};
use brant::world::{FloorPlan, LidarConfig, LidarRobot, Seen, Wall, navigator, position, seen_from};
use strapdown::nalgebra::{Matrix3, Vector2};
use strapdown::uom::si::angle::degree;
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length::meter;
use strapdown::{Estimator, Micros, PlanarPose};
use strapdown_physics::Seed;

const AROUND: [[f64; 2]; 4] = [[12.0, 12.0], [12.0, 1.0], [1.0, 1.0], [1.0, 12.0]];

fn pose(north: f64, east: f64, heading: f64) -> PlanarPose {
    PlanarPose {
        north: Length::new::<meter>(north),
        east: Length::new::<meter>(east),
        heading: Angle::new::<degree>(heading),
    }
}

/// About where the robot is.
fn located(pose: PlanarPose) -> Located {
    Located {
        pose,
        covariance: Matrix3::from_diagonal(&[0.01, 0.01, 0.001].into()),
    }
}

/// A box of 60 cm in the ring's western corridor, with its south-west corner there.
fn with_shelf(plan: &FloorPlan, north: f64, east: f64) -> FloorPlan {
    let corners = [[0.0, 0.0], [0.6, 0.0], [0.6, 0.6], [0.0, 0.6], [0.0, 0.0]];
    let corners = corners.map(|corner| Vector2::new(north, east) + Vector2::from(corner));
    let mut walls = plan.walls().to_vec();
    walls.extend(corners.windows(2).map(|pair| Wall {
        from: pair[0],
        to: pair[1],
    }));
    FloorPlan::new("with a shelf", plan.start(), walls).unwrap()
}

/// Drives, and gives each scan to the mapper that `begin` made. Returns it with how far off it was after each scan, in metres,
/// if `origin` is where the origin of the map is in the building.
fn drive(
    plan: &FloorPlan,
    seed: u64,
    way: &[[f64; 2]],
    origin: &PlanarPose,
    begin: impl Fn(&PlanarPose) -> Mapper,
) -> (Mapper, Vec<f64>) {
    let mut robot = LidarRobot::new(plan.clone(), LidarConfig::small(), Seed::single(seed)).unwrap();
    let mut seen = robot.wait(20).unwrap();
    for place in way {
        seen.extend(robot.drive_to((*place).into()).unwrap());
    }
    let mut wheels = navigator(PlanarPose::default()).unwrap();
    let mut history = PoseHistory::new(Micros(500_000));
    let mut mapper = begin(&seen_from(origin, &plan.start()));
    let mut errors = Vec::new();
    for seen in seen {
        match seen {
            Seen::Sensor(event) => {
                wheels.handle(&event, &mut |_| {}).unwrap();
                history.push(event.available_at, wheels.pose()).unwrap();
            }
            Seen::Scan(scan) => {
                mapper.step(&scan.view(), |time| history.at(time).unwrap()).unwrap();
                let truth = robot.pose_at(scan.view().beams().last().unwrap().time);
                let truth = position(&seen_from(origin, &truth));
                errors.push((position(&mapper.pose()) - truth).norm());
            }
        }
    }
    (mapper, errors)
}

fn first(plan: &FloorPlan, way: &[[f64; 2]], origin: &PlanarPose) -> MapRecord {
    let begin = |start: &PlanarPose| Mapper::new(start, MapperConfig::default()).unwrap();
    drive(plan, 1, way, origin, begin).0.record().unwrap()
}

fn again(record: &MapRecord, plan: &FloorPlan, seed: u64) -> (Mapper, Vec<f64>) {
    let begin = |start: &PlanarPose| Mapper::go_on(record.clone(), &located(*start), MapperConfig::default()).unwrap();
    drive(plan, seed, &AROUND, &PlanarPose::default(), begin)
}

/// How many loops of earlier drives a mapper has that goes on with this record.
fn loops(record: &MapRecord) -> usize {
    let start = located(PlanarPose::default());
    let mapper = Mapper::go_on(record.clone(), &start, MapperConfig::default()).unwrap();
    mapper.loops()
}

fn worst(errors: &[f64]) -> f64 {
    errors.iter().copied().fold(0.0, f64::max)
}

fn ring() -> FloorPlan {
    FloorPlan::ring().unwrap()
}

/// How many cells of a square of 60 cm are taken.
fn taken(record: &MapRecord, north: f64, east: f64) -> usize {
    let map = record.map(GridConfig::default()).unwrap();
    let cells = map.cells().filter(|(_, cell)| *cell == Cell::Taken);
    cells
        .filter(|(middle, _)| {
            let inside = middle - Vector2::new(north, east);
            // Without its edge, which may be off by a cell.
            (-0.06..0.66).contains(&inside.x) && (-0.06..0.66).contains(&inside.y)
        })
        .count()
}

#[test]
fn a_shelf_that_was_moved_is_moved_on_the_map() {
    let (before, after) = ([6.0, 1.3], [1.3, 5.0]);
    let place = |[north, east]: [f64; 2]| with_shelf(&ring(), north, east);
    let old = first(&place(before), &AROUND, &PlanarPose::default());
    assert!(taken(&old, before[0], before[1]) > 10);
    let (mapper, errors) = again(&old, &place(after), 2);
    assert!(worst(&errors) < 0.06, "{}", worst(&errors));
    let mut record = mapper.record().unwrap();
    record.thin();
    assert_eq!(taken(&record, before[0], before[1]), 0);
    assert!(taken(&record, after[0], after[1]) > 10);
}

/// Every wall that was seen is seen again, so nothing is lost but the views that are double.
#[test]
fn a_record_does_not_grow_with_every_drive() {
    let plan = ring();
    let mut record = first(&plan, &AROUND, &PlanarPose::default());
    record.thin();
    let once = (record.places(), record.scans());
    let map = record.map(GridConfig::default()).unwrap();
    for day in 0..6_u32 {
        // Something is always moved, from one side of the corridor to the other and back.
        let shelf = if day % 2 == 0 { [6.0, 1.3] } else { [1.3, 5.0] };
        let before = loops(&record);
        let (mapper, errors) = again(&record, &with_shelf(&plan, shelf[0], shelf[1]), 10 + u64::from(day));
        assert!(mapper.loops() > before + 10, "{day}: {before} {}", mapper.loops());
        assert!(worst(&errors) < 0.06, "{day}: {}", worst(&errors));
        record = mapper.record().unwrap();
        record.thin();
        assert!(
            record.places() * 2 < once.0 * 3,
            "{day}: {} {}",
            record.places(),
            once.0
        );
        assert!(record.scans() * 2 < once.1 * 3, "{day}: {} {}", record.scans(), once.1);
    }
    let later = record.map(GridConfig::default()).unwrap();
    let walls: Vec<_> = later.cells().filter(|(_, cell)| *cell == Cell::Taken).collect();
    let is_there = |point: &Vector2<f64>| walls.iter().any(|(wall, _)| (wall - point).norm() < 0.12);
    let before: Vec<_> = map.cells().filter(|(_, cell)| *cell == Cell::Taken).collect();
    let kept = before.iter().filter(|(wall, _)| is_there(wall)).count();
    assert!(kept * 100 > before.len() * 98, "{kept} of {}", before.len());
}

#[test]
fn a_robot_finds_itself_and_goes_on_with_a_file() {
    let plan = FloorPlan::office().unwrap();
    let way: Vec<_> = plan.way().iter().map(|place| [place.x, place.y]).collect();
    let record = first(&plan, &way, &PlanarPose::default());
    let path = std::env::temp_dir().join(format!("brant-map-{}.record", std::process::id()));
    record.save(&path).unwrap();
    let loaded = MapRecord::load(&path).unwrap();
    std::fs::remove_file(&path).unwrap();
    let is_same = loaded == record;
    assert!(is_same);
    let before = loops(&loaded);

    let map = loaded.map(GridConfig::default()).unwrap();
    let mut robot = LidarRobot::new(plan, LidarConfig::small(), Seed::single(3)).unwrap();
    let mut seen = robot.wait(5).unwrap();
    for place in way.iter().take(6) {
        seen.extend(robot.drive_to((*place).into()).unwrap());
    }
    let mut wheels = navigator(PlanarPose::default()).unwrap();
    let mut history = PoseHistory::new(Micros(500_000));
    let mut localizer = Localizer::new(&map, LocalizerConfig::default()).unwrap();
    let mut mapper = None;
    for seen in seen {
        match seen {
            Seen::Sensor(event) => {
                wheels.handle(&event, &mut |_| {}).unwrap();
                history.push(event.available_at, wheels.pose()).unwrap();
            }
            Seen::Scan(scan) => {
                let pose_at = |time| history.at(time).unwrap();
                if mapper.is_none() {
                    let found = localizer.step(&scan.view(), pose_at).unwrap().located();
                    mapper = found.map(|at| Mapper::go_on(loaded.clone(), &at, MapperConfig::default()).unwrap());
                }
                if let Some(mapper) = &mut mapper {
                    mapper.step(&scan.view(), pose_at).unwrap();
                }
            }
        }
    }
    let mapper = mapper.unwrap();
    assert!(mapper.loops() > before + 10, "{before} {}", mapper.loops());
    let off = position(&mapper.pose()) - position(&robot.pose());
    assert!(off.norm() < 0.05, "{off}");
}

/// Two robots map one half of a floor each, and neither knows where the other began.
#[test]
fn two_halves_of_a_floor_are_joined() {
    let plan = FloorPlan::floor().unwrap();
    let west = [[1.0, 20.0], [23.0, 20.0], [23.0, 1.0], [1.0, 1.0], [1.0, 20.0]];
    let east = [[23.0, 39.0], [23.0, 20.0], [1.0, 20.0], [1.0, 39.0]];
    let there = plan.clone().with_start(pose(1.0, 39.0, 0.0)).unwrap();
    let origin = pose(1.0, 39.0, 0.0);
    let (mut joined, other) = std::thread::scope(|scope| {
        let other = scope.spawn(|| first(&there, &east, &origin));
        (first(&plan, &west, &PlanarPose::default()), other.join().unwrap())
    });
    let half = joined.places();
    let config = MapperConfig::default();
    let about = Located {
        pose: pose(2.0, 37.5, 5.0),
        covariance: Matrix3::from_diagonal(&[1.0, 1.0, 0.01].into()),
    };
    joined.join(&other, &about, &config).unwrap();
    assert_eq!(joined.places(), half + other.places());
    let map = joined.map(GridConfig::default()).unwrap();
    let far = map.cells().filter(|(_, cell)| *cell == Cell::Taken).map(|(middle, _)| {
        let walls = plan.walls().iter().map(|wall| distance(middle, wall));
        walls.fold(f64::INFINITY, f64::min)
    });
    let thickest = far.fold(0.0, f64::max);
    assert!(thickest < 0.2, "{thickest}");
    let north_east = Vector2::new(23.0, 39.0);
    assert_eq!(map.cell_at(north_east), Cell::Free);
}

fn distance(point: Vector2<f64>, wall: &Wall) -> f64 {
    let along = wall.to - wall.from;
    let part = (point - wall.from).dot(&along) / along.norm_squared();
    (point - wall.from - along * part.clamp(0.0, 1.0)).norm()
}

#[test]
fn maps_of_other_buildings_are_not_joined() {
    let mut record = first(&ring(), &AROUND, &PlanarPose::default());
    let before = record.clone();
    let office = FloorPlan::office().unwrap();
    let way: Vec<_> = office.way().iter().map(|place| [place.x, place.y]).collect();
    let other = first(&office, &way, &PlanarPose::default());
    let joined = record.join(&other, &located(PlanarPose::default()), &MapperConfig::default());
    assert!(matches!(joined, Err(MapError::Apart)), "{joined:?}");
    let is_same = record == before;
    assert!(is_same);
}

#[test]
fn a_broken_file_is_refused() {
    let record = first(&ring(), &[[1.0, 3.7]], &PlanarPose::default());
    let path = std::env::temp_dir().join(format!("brant-map-{}.broken", std::process::id()));
    record.save(&path).unwrap();
    let whole = std::fs::read(&path).unwrap();
    let is_refused = |bytes: &[u8]| {
        std::fs::write(&path, bytes).unwrap();
        matches!(MapRecord::load(&path), Err(MapError::Unreadable { .. }))
    };
    for length in (0..whole.len()).step_by(997).chain([7, 8, 11, 12, 19, whole.len() - 1]) {
        assert!(is_refused(&whole[..length]), "{length}");
    }
    // A longer one, another version, a count that no file has, and a place that isn't a number.
    let mut longer = whole.clone();
    longer.push(0);
    assert!(is_refused(&longer));
    for (at, byte) in [(0, 0), (8, 2), (18, 0xFF), (26, 0xFF)] {
        let mut wrong = whole.clone();
        wrong[at] = byte;
        if at == 26 {
            wrong[27] = 0xFF;
        }
        assert!(is_refused(&wrong), "{at}");
    }
    std::fs::remove_file(&path).unwrap();
}

#[test]
fn saving_leaves_nothing_else_behind() {
    let record = first(&ring(), &[[1.0, 3.7]], &PlanarPose::default());
    let folder = std::env::temp_dir().join(format!("brant-map-{}-folder", std::process::id()));
    // A folder is where the file should go, so the last step fails.
    let path = folder.join("taken.record");
    std::fs::create_dir_all(path.join("inside")).unwrap();
    let failed = record.save(&path);
    assert!(
        matches!(&failed, Err(MapError::File { path: at, .. }) if *at == path),
        "{failed:?}"
    );
    record.save(folder.join("office.record")).unwrap();
    record.save(folder.join("office.record")).unwrap();
    assert_eq!(std::fs::read_dir(&folder).unwrap().count(), 2);
    std::fs::remove_dir_all(&folder).unwrap();
}

#[test]
fn a_mapper_without_a_scan_has_no_record() {
    let mapper = Mapper::new(&PlanarPose::default(), MapperConfig::default()).unwrap();
    assert!(mapper.record().is_none());
    let record = first(&ring(), &[[1.0, 3.7]], &PlanarPose::default());
    let start = located(pose(1.0, 3.0, 90.0));
    let mapper = Mapper::go_on(record.clone(), &start, MapperConfig::default()).unwrap();
    let is_same = mapper.record().unwrap() == record;
    assert!(is_same);
    for covariance in [Matrix3::zeros(), Matrix3::from_diagonal_element(f64::NAN)] {
        let start = Located { covariance, ..start };
        assert!(Mapper::go_on(record.clone(), &start, MapperConfig::default()).is_err());
    }
}
