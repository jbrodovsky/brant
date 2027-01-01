//! What a log has to draw: the world around a vehicle, its fences, its mission, the water, and what a lidar has mapped.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use std::f64::consts::SQRT_2;
use std::fs;
use std::path::{Path, PathBuf};

use brant::world::{Body, FloorPlan, Footprint, Surroundings};
use brant_cli::config::{
    DriveFile, DriveRouteConfig, FlightConfig, FlightSource, MissionSource, PlaceConfig, SailConfig, SailSource,
    WavesConfig,
};
use brant_cli::drive::{self, DriveConfig};
use brant_cli::scene::{Environment, FenceVolumes, Frame, ItemKind, PlannedPath, SceneRecord, WaterSurface};
use brant_cli::{fly, sail};
use strapdown::Micros;
use strapdown::nalgebra::{Quaternion, UnitQuaternion, Vector3};
use strapdown::uom::si::f64::Length;
use strapdown::uom::si::length::meter;
use strapdown_cli::log::{LogItem, LogReader};

/// 40 m to the north and back 10 m above the start, past a crane.
const MISSION: &str = r#"
[heights]
ceiling_m = 120.0

[[fence]]
kind = "keep-out"
corners_m = [[10, 10], [20, 10], [20, 20], [10, 20]]
bottom_m = 15.0

[[item]]
kind = "take-off"
height_m = 10.0
[[item]]
kind = "waypoint"
north_m = 40.0
east_m = 0.0
height_m = 10.0
[[item]]
kind = "return"
[[item]]
kind = "land"
"#;

fn new_folder(name: &str) -> PathBuf {
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join("scene").join(name);
    if folder.exists() {
        fs::remove_dir_all(&folder).unwrap();
    }
    fs::create_dir_all(&folder).unwrap();
    folder
}

fn example(name: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples").join(name)
}

/// All records that are for drawing, and where the vehicle truly was, in the coordinates of the log.
struct Drawn {
    records: Vec<(Micros, Frame, SceneRecord)>,
    way: Vec<(Micros, Vector3<f64>)>,
}

impl Drawn {
    fn read(log: &Path) -> Self {
        let (mut records, mut way) = (Vec::new(), Vec::new());
        for record in LogReader::open(log).unwrap() {
            let item = record.unwrap().item;
            if let Some((frame, record)) = SceneRecord::from_item(&item).unwrap() {
                let LogItem::Extra { time, .. } = item else { panic!() };
                records.push((time, frame, record));
            } else if let LogItem::Truth(truth) = item {
                way.push((truth.time, truth.state.position.get::<meter>()));
            }
        }
        Self { records, way }
    }

    /// The only record of a kind.
    fn one<T>(&self, of: impl Fn(&SceneRecord) -> Option<T>) -> (Frame, T) {
        let mut found: Vec<_> = self
            .records
            .iter()
            .filter_map(|(_, frame, record)| Some((*frame, of(record)?)))
            .collect();
        assert_eq!(found.len(), 1);
        found.remove(0)
    }

    fn environment(&self) -> (Frame, Environment) {
        self.one(|record| match record {
            SceneRecord::Environment(environment) => Some(environment.clone()),
            _ => None,
        })
    }

    fn mission(&self) -> (Frame, PlannedPath) {
        self.one(|record| match record {
            SceneRecord::Mission(path) => Some(path.clone()),
            _ => None,
        })
    }

    /// Where the vehicle was closest to a place of the `frame`, as metres from there.
    fn nearest(&self, frame: &Frame, place: Vector3<f64>) -> f64 {
        let place = in_the_log(frame, place);
        self.way
            .iter()
            .map(|(_, at)| (at - place).norm())
            .fold(f64::INFINITY, f64::min)
    }
}

/// Metres north, east and up from the origin of the `frame`, as the log counts positions.
fn in_the_log(frame: &Frame, place: Vector3<f64>) -> Vector3<f64> {
    let [w, x, y, z] = frame.axes_wxyz;
    let axes = UnitQuaternion::from_quaternion(Quaternion::new(w, x, y, z));
    Vector3::from(frame.origin_m) + axes * Vector3::new(place.x, place.y, -place.z)
}

/// Puts what is in this file around the vehicle.
fn put_around(source: &mut FlightSource, file: PathBuf) {
    let FlightSource::Simulator { surroundings, .. } = source else {
        panic!("not simulated");
    };
    *surroundings = Some(file);
}

#[test]
fn a_flight_on_the_earth_has_its_hill_its_fences_and_its_mission_where_it_flew() {
    let folder = new_folder("flight");
    fs::write(folder.join("mission.toml"), MISSION).unwrap();
    let hill = "[[hill]]\nnorth_m = 60\neast_m = 0\nheight_m = 12\nwidth_m = 24\n";
    fs::write(folder.join("around.toml"), hill).unwrap();
    let mut config = FlightConfig::read(&example("multirotor.toml")).unwrap();
    config.leg = Vec::new();
    config.mission = Some(MissionSource {
        file: folder.join("mission.toml"),
    });
    put_around(&mut config.source, folder.join("around.toml"));
    config.output.folder = folder.join("out");
    fly::run(&config).unwrap();

    let drawn = Drawn::read(&folder.join("out/flight.mcap"));
    let (frame, environment) = drawn.environment();
    assert!(Vector3::from(frame.origin_m).norm() > 6.3e6, "it is fixed to the Earth");
    let [hill] = &environment.hills[..] else { panic!() };
    // The top is in the middle of the mesh.
    assert_eq!((hill.south_west_m, hill.step_m), ([48.0, -12.0], 1.0));
    assert_eq!((hill.heights_m[12][12], hill.heights_m[0][12]), (12.0, 0.0));
    assert!(environment.body.outline_m.len() >= 4 && environment.water_level_m.is_none());

    let (_, fences) = drawn.one(|record| match record {
        SceneRecord::Fences(fences) => Some(fences.clone()),
        _ => None,
    });
    assert_eq!((fences.floor_m, fences.ceiling_m), (None, Some(120.0)));
    let [crane] = &fences.fences[..] else { panic!() };
    assert_eq!(
        (crane.is_keep_in, crane.bottom_m, crane.top_m),
        (false, Some(15.0), None)
    );
    assert_eq!(crane.corners_m[1], [20.0, 10.0]);

    let (frame, path) = drawn.mission();
    let kinds: Vec<_> = path.items.iter().map(|item| item.kind).collect();
    assert_eq!(
        kinds,
        [ItemKind::TakeOff, ItemKind::Waypoint, ItemKind::Return, ItemKind::Land]
    );
    for item in &path.items[..2] {
        let off = drawn.nearest(&frame, Vector3::new(item.north_m, item.east_m, item.height_m));
        assert!(off < 3.0, "{item:?}: {off} m");
    }
}

/// Local coordinates are those of the frame, with nothing added: the origin is a corner of the room.
#[test]
fn a_flight_in_a_room_has_the_room_and_its_mission_in_the_same_metres() {
    let folder = new_folder("room");
    let mut config = FlightConfig::read(&example("room.toml")).unwrap();
    config.mission = Some(MissionSource {
        file: example("room-mission.toml"),
    });
    put_around(&mut config.source, example("hall.toml"));
    config.output.folder = folder.clone();
    fly::run(&config).unwrap();
    let drawn = Drawn::read(&folder.join("flight.mcap"));
    let (frame, environment) = drawn.environment();
    assert_eq!((frame.origin_m, frame.axes_wxyz), ([0.0; 3], [1.0, 0.0, 0.0, 0.0]));
    assert_eq!(
        environment.surroundings,
        serde_json::to_value(Surroundings::load(example("hall.toml")).unwrap()).unwrap()
    );
    let (frame, path) = drawn.mission();
    assert!(
        (Vector3::from(frame.origin_m) - Vector3::new(2.0, 2.0, 0.0)).norm() < 0.3,
        "it is armed there: {frame:?}"
    );
    for item in &path.items[..2] {
        let off = drawn.nearest(&frame, Vector3::new(item.north_m, item.east_m, item.height_m));
        assert!(off < 0.5, "{item:?}: {off} m");
    }
}

#[test]
fn a_trip_on_waves_has_the_water_that_the_boat_floats_on() {
    let folder = new_folder("trip");
    let short = MISSION.split("[[item]]").skip(1).collect::<Vec<_>>().join("[[item]]");
    fs::write(folder.join("mission.toml"), format!("[[item]]{short}")).unwrap();
    let mut config = SailConfig::new(folder.join("mission.toml"), folder.join("out"));
    config.estimator.baro = true;
    config.estimator.mag = true;
    let SailSource::Simulator { waves, .. } = &mut config.source else {
        panic!("not simulated");
    };
    *waves = Some(WavesConfig {
        height_m: 0.4,
        period_s: 4.0,
        towards_deg: 90.0,
    });
    sail::run(&config).unwrap();
    let drawn = Drawn::read(&folder.join("out/sail.mcap"));
    assert_eq!(drawn.environment().1.water_level_m, Some(0.0));
    assert!(drawn.mission().1.items.iter().all(|item| item.height_m == 0.0));

    let waters: Vec<_> = drawn
        .records
        .iter()
        .filter_map(|(time, frame, record)| match record {
            SceneRecord::Water(water) => Some((*time, frame, water)),
            _ => None,
        })
        .collect();
    assert!(waters.len() > 100, "{}", waters.len());
    // A boat of 2 m follows waves of 25 m, so it stays as high above the water as when that is flat.
    let mut above = Vec::new();
    for (time, frame, water) in waters {
        let Some((_, boat)) = drawn.way.iter().find(|(at, _)| *at == time) else {
            continue;
        };
        let middle = water.heights_m.len() / 2;
        let along = |corner: f64| corner + water.step_m * f64::from(u32::try_from(middle).unwrap());
        let [north, east] = water.south_west_m.map(along);
        let surface = in_the_log(frame, Vector3::new(north, east, water.heights_m[middle][middle]));
        let up = Vector3::from(frame.origin_m).normalize();
        let away = boat - surface;
        assert!(
            (away - up * away.dot(&up)).norm() <= SQRT_2 + 0.01,
            "it is at the middle"
        );
        above.push(away.dot(&up));
    }
    assert!(above.len() > 20, "{}", above.len());
    let mean = above.iter().sum::<f64>() / f64::from(u32::try_from(above.len()).unwrap());
    let spread = above.iter().map(|height| (height - mean).abs()).fold(0.0, f64::max);
    // The middle of the grid is up to 1.4 m from the boat, where such a wave is up to 7 cm higher.
    assert!(spread < 0.15, "{spread} m around {mean} m");
}

#[test]
fn a_drive_has_the_way_that_the_robot_had_in_mind_to_each_goal() {
    let folder = new_folder("planned-way");
    let mut file = DriveFile::new(folder.clone());
    let goals = [[5.5, 4.0], [3.0, 2.5]];
    file.goal = goals.map(|[north_m, east_m]| PlaceConfig { north_m, east_m }).to_vec();
    file.route = Some(DriveRouteConfig {
        margin_m: Some(0.3),
        ..DriveRouteConfig::default()
    });
    drive::run(&DriveConfig::try_from(&file).unwrap()).unwrap();
    let drawn = Drawn::read(&folder.join("drive.mcap"));
    let ways = drawn.records.iter().filter_map(|(_, _, record)| match record {
        SceneRecord::Way(way) => Some(way),
        _ => None,
    });
    let mut ends = Vec::new();
    for way in ways {
        assert_eq!((way.clearance_m, way.margin_m), (0.05, 0.3));
        if ends.last() != Some(&way.way_m.last().copied()) {
            ends.push(way.way_m.last().copied());
        }
    }
    // One to each goal, and none once it is there.
    assert_eq!(ends, [Some(goals[0]), None, Some(goals[1]), None]);
}

#[test]
fn a_drive_has_the_walls_its_goal_and_a_map_that_agrees_with_both() {
    let folder = new_folder("drive");
    let mut file = DriveFile::new(folder.clone());
    file.goal = vec![PlaceConfig {
        north_m: 7.5,
        east_m: 9.5,
    }];
    let config = DriveConfig::try_from(&file).unwrap();
    drive::run(&config).unwrap();
    let drawn = Drawn::read(&folder.join("drive.mcap"));
    let walls = FloorPlan::office().unwrap().walls().len();
    assert_eq!(
        drawn.environment().1.surroundings["wall"].as_array().unwrap().len(),
        walls
    );
    let [goal] = drawn.mission().1.items[..] else { panic!() };
    assert_eq!((goal.north_m, goal.east_m), (7.5, 9.5));

    let maps: Vec<_> = drawn
        .records
        .iter()
        .filter_map(|(_, _, record)| match record {
            SceneRecord::Map(map) => Some(map),
            _ => None,
        })
        .collect();
    assert!(maps.len() > 10, "{}", maps.len());
    let map = maps.last().unwrap();
    let along = |start: f64, cells: u32| start + map.cell_m * (f64::from(cells) + 0.5);
    let taken: Vec<[f64; 2]> = (0..)
        .zip(&map.rows)
        .flat_map(|(up, row)| {
            let is_taken = (0..).zip(row.chars()).filter(|&(_, letter)| letter == '#');
            is_taken.map(move |(right, _)| [along(map.south_west_m[0], up), along(map.south_west_m[1], right)])
        })
        .collect();
    // In a taken cell, or in one next to it.
    let is_taken = |[north, east]: [f64; 2]| {
        let is_near = |cell: &[f64; 2]| (north - cell[0]).abs().max((east - cell[1]).abs()) < 1.5 * map.cell_m;
        taken.iter().any(is_near)
    };
    let last_scan = drawn.records.iter().rev().find_map(|(_, _, record)| match record {
        SceneRecord::Points(seen) => Some(&seen.points_m),
        _ => None,
    });
    let points = last_scan.unwrap();
    let on_a_wall = points.iter().filter(|point| is_taken(**point)).count();
    assert!(
        points.len() > 100 && on_a_wall * 10 > points.len() * 9,
        "{on_a_wall} of {}",
        points.len()
    );
}

fn a_frame() -> Frame {
    Frame {
        origin_m: [0.0; 3],
        axes_wxyz: [1.0, 0.0, 0.0, 0.0],
    }
}

#[test]
fn a_record_of_another_version_or_with_a_number_that_is_none_is_refused() {
    let fences = |ceiling_m| {
        SceneRecord::Fences(FenceVolumes {
            fences: Vec::new(),
            floor_m: None,
            ceiling_m: Some(ceiling_m),
        })
    };
    assert!(fences(f64::NAN).to_item(Micros(1), a_frame()).is_err());
    let mut item = fences(3.0).to_item(Micros(1), a_frame()).unwrap();
    assert_eq!(SceneRecord::from_item(&item).unwrap(), Some((a_frame(), fences(3.0))));
    if let LogItem::Extra { fields, .. } = &mut item {
        fields.insert("version".into(), 2.into());
    }
    let error = SceneRecord::from_item(&item).unwrap_err().to_string();
    assert!(error.contains("version 2"), "{error}");
    if let LogItem::Extra { fields, .. } = &mut item {
        fields.remove("version");
    }
    let error = SceneRecord::from_item(&item).unwrap_err().to_string();
    assert!(error.contains("doesn't say its version"), "{error}");
}

/// The next Brant may know more things that stand around.
#[test]
fn new_keys_of_the_surroundings_are_passed_over() {
    let mut surroundings = Surroundings::from_toml("[[pillar]]\nnorth_m = 1\neast_m = 2\nradius_m = 0.5").unwrap();
    let body = Body {
        footprint: Footprint::Round(Length::new::<meter>(0.2)),
        below: Length::new::<meter>(0.1),
        above: Length::new::<meter>(0.1),
    };
    let record = |surroundings: &Surroundings| {
        SceneRecord::Environment(Environment::new(surroundings, None, &body)).to_item(Micros(1), a_frame())
    };
    let mut item = record(&surroundings).unwrap();
    if let LogItem::Extra { fields, .. } = &mut item {
        fields["surroundings"]["pillar"][0]["colour"] = "red".into();
        fields["surroundings"]["tree"] = 3.into();
    }
    let Some((_, SceneRecord::Environment(read))) = SceneRecord::from_item(&item).unwrap() else {
        panic!()
    };
    assert_eq!(read.surroundings["pillar"][0]["radius_m"], 0.5);

    surroundings.pillar[0].radius_m = f64::NAN;
    assert!(record(&surroundings).is_err());
}

#[test]
fn a_vehicle_is_as_large_as_its_body() {
    let metres = Length::new::<meter>;
    let of = |footprint| {
        let body = Body {
            footprint,
            below: metres(0.2),
            above: metres(0.3),
        };
        Environment::new(&Surroundings::default(), None, &body).body
    };
    let boat = of(Footprint::Box {
        ahead: metres(1.0),
        aside: metres(0.5),
    });
    assert_eq!(boat.outline_m, [[1.0, 0.5], [-1.0, 0.5], [-1.0, -0.5], [1.0, -0.5]]);
    assert_eq!((boat.below_m, boat.above_m), (0.2, 0.3));
    let round = of(Footprint::Round(metres(0.4)));
    assert!(
        round
            .outline_m
            .iter()
            .all(|[ahead, right]| (ahead.hypot(*right) - 0.4).abs() < 1e-3)
    );
    assert_eq!((round.outline_m[0], round.outline_m[4]), ([0.4, 0.0], [0.0, 0.4]));
}

#[test]
fn the_grid_of_the_water_moves_by_whole_steps() {
    let slope = |place: strapdown::nalgebra::Vector2<f64>| Ok::<_, ()>(place.y / 10.0);
    let at = |east| WaterSurface::around([0.4, east].into(), slope).unwrap();
    assert_eq!(at(0.9), at(-0.9));
    assert_eq!(at(1.1).south_west_m, [-20.0, -18.0]);
    assert_eq!((at(0.0).heights_m[0][0], at(0.0).heights_m[20][20]), (-2.0, 2.0));
}
