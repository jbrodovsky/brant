//! Planned routes, flown in the simulator with the errors of its sensors and in wind.

use std::fs;
use std::path::Path;

use brant_cli::config::{
    ArmingConfig, ControllerConfig, Date, EstimatorConfig, EstimatorKind, FailsafeConfig, FlightConfig, FlightSource,
    FlightVehicleConfig, GuidanceConfig, LegConfig, Output, StartConfig, VehicleKind, WindConfig,
};
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::{angle, length};
use strapdown::{Geodetic, LatitudeLongitude, TangentPlane};
use strapdown_cli::log::{LogItem, LogReader};

use crate::checker::{check, highest_ground, room, room_to_the_fences};
use crate::common::{Fence, Map, Mound, rectangle};
use crate::random::Random;

const LATITUDE: f64 = 45.0;
const LONGITUDE: f64 = 10.0;

/// The flight along `route`, with the wind of `map` to this `bearing` in degrees. A flight counts north and east from its
/// start, and a map doesn't.
fn flight(map: &Map, route: &[[f64; 3]], bearing: f64, guidance: GuidanceConfig, folder: &Path) -> FlightConfig {
    let first_leg = [0, 1].map(|axis| route[1][axis] - route[0][axis]);
    let bearing = bearing.to_radians();
    let line = |place: &[f64; 3]| LegConfig::Line {
        north_m: place[0] - map.start[0],
        east_m: place[1] - map.start[1],
        height_m: place[2],
        speed_m_s: map.speed,
    };
    FlightConfig {
        route: None,
        source: FlightSource::Simulator {
            seed: 11,
            date: Some(Date {
                year: 2026,
                month: 6,
                day: 21,
            }),
            start: Some(StartConfig {
                latitude_deg: LATITUDE,
                longitude_deg: LONGITUDE,
                height_m: map.start[2],
                course_deg: first_leg[1].atan2(first_leg[0]).to_degrees(),
                speed_m_s: Some(map.speed),
            }),
            surroundings: None,
            wind: WindConfig::Steady {
                to_north_m_s: map.wind * bearing.cos(),
                to_east_m_s: map.wind * bearing.sin(),
            },
            gnss_outage: None,
            mag_outage: None,
            imu_failure: Vec::new(),
            gnss_drift: None,
        },
        sensors: None,
        vehicle: FlightVehicleConfig::of(map.vehicle),
        estimator: EstimatorConfig {
            baro: true,
            mag: true,
            ..EstimatorConfig::new(EstimatorKind::Ekf)
        },
        for_every_imu: Vec::new(),
        guidance,
        controller: ControllerConfig::GEOMETRIC,
        leg: route[1..].iter().map(line).collect(),
        mission: None,
        mavlink: None,
        arming: ArmingConfig::default(),
        failsafe: FailsafeConfig::default(),
        start_uncertainty: brant_cli::config::StartUncertaintyConfig::default(),
        local_frame: None,
        signals: None,
        output: Output::new(folder.to_owned()),
    }
}

/// Where on `map` the vehicle truly was at each moment, and its height.
fn true_track(map: &Map, config: &FlightConfig) -> Vec<[f64; 3]> {
    let start = LatitudeLongitude {
        latitude: Angle::new::<angle::degree>(LATITUDE),
        longitude: Angle::new::<angle::degree>(LONGITUDE),
    };
    let FlightSource::Simulator {
        start: start_config, ..
    } = &config.source
    else {
        panic!("expected simulator source");
    };
    let height = Length::new::<length::meter>(start_config.unwrap().height_m);
    let plane = TangentPlane::new(Geodetic::new(start, height).unwrap());
    let log = LogReader::open(&config.output.folder.join("flight.mcap")).unwrap();
    log.filter_map(|record| match record.unwrap().item {
        LogItem::Truth(truth) => {
            let position = truth.state.position;
            let local = *plane.to_local(&position).si();
            let height = Geodetic::from_ecef(&position).unwrap().height();
            Some([
                map.start[0] + local.x,
                map.start[1] + local.y,
                height.get::<length::meter>(),
            ])
        }
        _ => None,
    })
    .collect()
}

/// How close the vehicle truly comes to a fence, and to the ground below it, when it flies along `route`.
fn margins(map: &Map, route: &[[f64; 3]], bearing: f64, guidance: &GuidanceConfig, name: &str) -> [f64; 2] {
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join("plan").join(name);
    let config = flight(map, route, bearing, *guidance, &folder);
    let summary = brant_cli::fly::run(&config).unwrap();
    assert!(summary.failures.is_empty(), "{summary}");
    let track = true_track(map, &config);
    fs::remove_dir_all(&folder).unwrap();
    let to_the_fences = track.iter().map(|place| room_to_the_fences(map, [place[0], place[1]]));
    let above_ground = track
        .iter()
        .map(|place| place[2] - highest_ground(&map.hills, [place[0], place[1]], 0.0));
    let margins = [
        to_the_fences.fold(f64::INFINITY, f64::min),
        above_ground.fold(f64::INFINITY, f64::min),
    ];
    println!(
        "{name}: {:.1} m from the fences, {:.1} m above the ground",
        margins[0], margins[1]
    );
    margins
}

/// The four path laws, with the settings that fit the vehicle.
fn path_laws() -> [GuidanceConfig; 4] {
    [
        GuidanceConfig::VectorField {
            approach_angle_deg: None,
            gain_per_m: None,
        },
        GuidanceConfig::LineOfSight { lookahead_m: None },
        GuidanceConfig::IntegralLineOfSight {
            lookahead_m: None,
            integral_gain_m_s: None,
        },
        GuidanceConfig::PurePursuit { lookahead_m: None },
    ]
}

/// A map on which the vehicle has to turn round the end of a wall, through a gap that is just wide enough for it and one or
/// two steps of the search. When it swings out behind a corner, it gets closer to the fence on the other side of the gap.
/// Then it has to climb over a hill.
fn hairpin(vehicle: VehicleKind) -> Map {
    let mut map = Map::empty(vehicle);
    let room = room(&map);
    map.fences = vec![
        Fence::keep_out(&rectangle([1_000.0, -2_600.0], [1_050.0, 0.0])),
        Fence::keep_in(&rectangle([-450.0, -2_450.0], [4_450.0, 2.0 * room + 120.0])),
    ];
    map.start = [1_000.0 - 1.1 * room, -1_500.0, 100.0];
    map.goal = [1_050.0 + 1.1 * room, -2_000.0, 200.0];
    map.hills = vec![Mound {
        top: [1_600.0, -800.0],
        height: 250.0,
        width: 1_400.0,
    }];
    map
}

/// The vehicle has to stay outside the forbidden areas and above the ground, whichever way the wind blows and whichever law
/// steers it. More than that, it keeps the clearance, but for the errors of its navigation and what it is off its height on
/// a slope.
#[test]
fn both_vehicles_keep_the_clearance_round_a_wall() {
    for vehicle in [VehicleKind::Multirotor, VehicleKind::FixedWing] {
        let map = hairpin(vehicle);
        let route = map.plan().unwrap();
        check(&map, &route);
        println!("{route:?}");
        for (guidance, bearing) in path_laws().iter().zip([20.0, 110.0, 200.0, 290.0]) {
            let name = format!("{vehicle:?}, wind to {bearing} degrees");
            let [to_the_fences, above_ground] = margins(&map, &route, bearing, guidance, &name);
            assert!(to_the_fences > 0.9 * map.clearance && above_ground > 0.7 * map.clearance);
        }
    }
}

#[test]
fn both_vehicles_keep_the_clearance_on_random_maps() {
    let mut random = Random::new(2);
    let laws = path_laws();
    let mut flights = 0;
    for number in 0.. {
        let vehicle = [VehicleKind::Multirotor, VehicleKind::FixedWing][number % 2];
        let map = random.map(vehicle);
        let bearing = random.between(0.0, 360.0);
        let Ok(route) = map.plan() else { continue };
        // The others are straight.
        if route.len() < 4 {
            continue;
        }
        let name = format!("map {number}, {vehicle:?} on {} legs", route.len() - 1);
        let [to_the_fences, above_ground] = margins(&map, &route, bearing, &laws[flights % 4], &name);
        assert!(to_the_fences > 0.9 * map.clearance && above_ground > 0.7 * map.clearance);
        flights += 1;
        if flights == 8 {
            break;
        }
    }
}
