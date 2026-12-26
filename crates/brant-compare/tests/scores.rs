//! The scores of flights that are made up, so that it is known what is right.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use brant_cli::config::MissionConfig;
use brant_compare::flight::{Contact, Contender, EstimateError, Flight, TruePoint};
use brant_compare::report::{ScoredFlight, csv, summary};
use brant_compare::route::Route;
use num_traits::ToPrimitive;
use strapdown::Micros;
use strapdown::nalgebra::Vector3;

/// The speed of the made-up flights, in m/s, and the time from one point to the next, in seconds.
const SPEED: f64 = 5.0;
const STEP: f64 = 0.02;

/// Up, 60 m to the north, 40 m to the east while it climbs, a stop, and down.
const MISSION: &str = r#"
item = [
    { kind = "take-off", height_m = 20 },
    { kind = "waypoint", north_m = 60, east_m = 0, height_m = 20 },
    { kind = "waypoint", north_m = 60, east_m = 40, height_m = 30 },
    { kind = "loiter", seconds = 20, radius_m = 50 },
    { kind = "land" },
]
"#;

fn mission(text: &str) -> MissionConfig {
    toml::from_str(text).unwrap()
}

fn route() -> Route {
    Route::new(&mission(MISSION)).unwrap()
}

/// A flight through `corners` at a steady speed, with a stop at the last but one, all of it `off` its way.
fn flight(corners: &[Vector3<f64>], off: Vector3<f64>) -> Flight {
    let mut truth = Vec::new();
    let mut time = 0.0;
    let mut add = |place: Vector3<f64>, velocity| {
        truth.push(TruePoint {
            time: Micros::from_seconds(time).unwrap(),
            place: place + off,
            velocity,
        });
        time += STEP;
    };
    for (index, pair) in corners.windows(2).enumerate() {
        let way = pair[1] - pair[0];
        let steps = (way.norm() / SPEED / STEP).round();
        let direction = way.normalize() * SPEED;
        for step in 0..steps.to_u32().unwrap() {
            add(pair[0] + way * (f64::from(step) / steps), direction);
        }
        if index.saturating_add(3) == corners.len() {
            (0..1_000).for_each(|_| add(pair[1], Vector3::zeros()));
        }
    }
    let end = truth.last().unwrap().time;
    Flight {
        contender: Contender::Brant,
        seed: 1,
        truth,
        estimates: Vec::new(),
        contact: Some(Contact {
            time: end,
            sink_rate: 0.5,
        }),
        problems: Vec::new(),
        warnings: Vec::new(),
    }
}

fn corners() -> Vec<Vector3<f64>> {
    let ground = Vector3::new(60.0, 40.0, 0.0);
    [&[Vector3::zeros()], route().points(), &[ground]].concat()
}

/// `flight`, whose autopilot is wrong by `error` everywhere and says that it may be wrong by `deviation`.
fn believing(mut flight: Flight, error: Vector3<f64>, deviation: Vector3<f64>) -> Flight {
    let estimate = |point: &TruePoint| EstimateError {
        time: point.time,
        position: error,
        position_deviation: deviation,
        velocity: error,
        velocity_deviation: deviation,
    };
    flight.estimates = flight.truth.iter().map(estimate).collect();
    flight
}

fn assert_close(one: f64, other: f64, tolerance: f64) {
    assert!((one - other).abs() < tolerance, "{one} isn't {other}");
}

#[test]
fn a_flight_along_the_route_has_no_error() {
    let scored = ScoredFlight::new(&route(), flight(&corners(), Vector3::zeros()));
    assert!(scored.is_good());
    let score = scored.score;
    assert_close(score.beside_route.unwrap().largest, 0.0, 1e-6);
    assert_close(score.height_off_route.unwrap().largest, 0.0, 1e-6);
    assert_close(score.hover.unwrap().largest, 0.0, 1e-6);
    assert_close(score.landing_distance.unwrap(), 0.0, 1e-6);
    // Every metre of the route from the fifth on counts once, and the stop doesn't add to them.
    assert_eq!(scored.passages.len(), route().length().to_usize().unwrap() - 4);
}

#[test]
fn a_flight_beside_the_route_is_off_by_as_much() {
    let off = Vector3::new(0.0, 1.0, 2.0);
    let score = ScoredFlight::new(&route(), flight(&corners(), off)).score;
    assert!(score.is_finished);
    // On the first leg it is 1 m to the side. On the second, it is that much ahead.
    assert_close(score.beside_route.unwrap().largest, 1.0, 0.1);
    assert_close(score.hover.unwrap().rms, 1.0, 1e-6);
    assert_close(score.landing_distance.unwrap(), 1.0, 1e-6);
    assert_close(score.height_off_route.unwrap().largest, 2.0, 1e-6);
}

#[test]
fn a_flight_that_is_too_low_has_only_a_wrong_height() {
    // A receiver that drifts by this much does that, and the vehicle can't know.
    let score = ScoredFlight::new(&route(), flight(&corners(), Vector3::new(0.0, 0.0, -2.5))).score;
    assert!(score.is_finished);
    assert_close(score.beside_route.unwrap().largest, 0.0, 1e-6);
    assert_close(score.height_off_route.unwrap().largest, 2.5, 1e-6);
}

#[test]
fn a_vehicle_that_climbs_first_is_not_wrong() {
    let mut steep = corners();
    // Straight up at the first waypoint, and then level.
    steep.insert(3, Vector3::new(60.0, 0.0, 30.0));
    let score = ScoredFlight::new(&route(), flight(&steep, Vector3::zeros())).score;
    assert!(score.is_finished);
    assert_close(score.height_off_route.unwrap().largest, 0.0, 0.2);
}

#[test]
fn a_corner_that_is_cut_counts() {
    let mut cut = corners();
    // It turns 4 m before the first waypoint.
    cut[2].x -= 4.0;
    let score = ScoredFlight::new(&route(), flight(&cut, Vector3::zeros())).score;
    assert!(score.is_finished);
    assert!(score.beside_route.unwrap().largest > 3.0);
}

#[test]
fn a_flight_that_ends_on_the_way_is_not_finished() {
    let mut short = flight(&corners(), Vector3::zeros());
    short.truth.truncate(short.truth.len() / 4);
    short.contact = None;
    let scored = ScoredFlight::new(&route(), short);
    assert!(!scored.is_good());
    assert_eq!(scored.score.landing_distance, None);
}

#[test]
fn a_hard_landing_is_not_good() {
    let mut hard = flight(&corners(), Vector3::zeros());
    hard.contact.as_mut().unwrap().sink_rate = 4.0;
    assert!(!ScoredFlight::new(&route(), hard).is_good());
}

/// It flies the whole route and comes down softly, but to the side of its place.
#[test]
fn a_landing_far_from_its_place_is_not_good() {
    for (to_the_side, is_finished) in [(9.0, true), (11.0, false), (20.0, false)] {
        let mut flight = flight(&corners(), Vector3::zeros());
        flight.truth.last_mut().unwrap().place.x += to_the_side;
        let scored = ScoredFlight::new(&route(), flight);
        assert_close(scored.score.landing_distance.unwrap(), to_the_side, 1e-6);
        assert_eq!(scored.score.is_finished, is_finished, "{to_the_side} m");
        assert_eq!(scored.is_good(), is_finished, "{to_the_side} m");
    }
}

#[test]
fn an_autopilot_that_says_how_wrong_it_is_has_a_nees_of_one() {
    let error = Vector3::new(1.0, -2.0, 3.0);
    let honest = believing(flight(&corners(), Vector3::zeros()), error, error.abs());
    let honest = ScoredFlight::new(&route(), honest).honesty;
    assert_close(honest.position_nees.unwrap(), 1.0, 1e-9);
    assert_close(honest.velocity_nees.unwrap(), 1.0, 1e-9);
    assert_close(honest.level.unwrap().rms, 5.0_f64.sqrt(), 1e-9);
    assert_close(honest.height.unwrap().rms, 3.0, 1e-9);

    // Too sure and too cautious both cost.
    for factor in [0.5, 2.0] {
        let other = believing(flight(&corners(), Vector3::zeros()), error, error.abs() * factor);
        let other = ScoredFlight::new(&route(), other).honesty;
        assert_close(other.position_nees.unwrap(), 1.0 / (factor * factor), 1e-9);
        assert!(other.position_log_score > honest.position_log_score);
    }
}

#[test]
fn the_distance_of_wasserstein_compares_stated_and_made_errors() {
    use brant_compare::uncertainty::Wasserstein;
    // Two flights that are 1 m off to either side have a deviation of sqrt(2) m, and a mean of 0.
    let route = route();
    let made = 2.0_f64.sqrt();
    let both = |stated: f64, mean: f64| {
        let scored = [-1.0, 1.0].map(|side| {
            let error = Vector3::new(mean + side, mean + side, mean + side);
            let flown = flight(&corners(), Vector3::zeros());
            ScoredFlight::new(&route, believing(flown, error, Vector3::repeat(stated)))
        });
        Wasserstein::new(&scored.each_ref().map(|one| (&one.flight, one.passages.as_slice()))).unwrap()
    };
    assert_close(both(made, 0.0).height, 0.0, 1e-9);
    assert_close(both(made + 0.5, 0.0).height, 0.5, 1e-9);
    assert_close(both(made, 2.0).height, 2.0, 1e-9);
    assert_close(both(made, 2.0).level, 8.0_f64.sqrt(), 1e-9);
}

#[test]
fn a_flight_that_failed_stays_in_both_tables() {
    let route = route();
    let mut failed = flight(&corners(), Vector3::zeros());
    failed.contender = Contender::Px4;
    failed.contact = None;
    failed.problems.push("it \"fell\", down".to_owned());
    let flights = [
        ScoredFlight::new(&route, flight(&corners(), Vector3::zeros())),
        ScoredFlight::new(&route, failed),
    ];
    let text = csv("all-sensors", &flights);
    let lines: Vec<_> = text.lines().collect();
    assert_eq!(lines.len(), 3);
    assert!(lines[2].starts_with("PX4,all-sensors,1,false,"));
    assert!(lines[2].ends_with("\"it 'fell', down\",\"\""));
    let summary = summary("all-sensors", &flights);
    assert!(summary.contains("| flew the whole mission | 1 of 1 | | 0 of 1 | |"));
    assert!(summary.contains("| and never left it for a failsafe | 1 of 1 | | 0 of 1 | |"));
}

/// An autopilot that says that a sensor is gone and flies on has done well.
#[test]
fn a_warning_is_no_problem() {
    let mut warned = flight(&corners(), Vector3::zeros());
    warned.warnings.push("no magnetometer".to_owned());
    let flights = [ScoredFlight::new(&route(), warned)];
    assert!(flights[0].is_good());
    assert!(csv("no-mag", &flights).ends_with("\"\",\"no magnetometer\"\n"));
}

#[test]
fn missions_that_the_two_would_fly_differently_are_refused() {
    for (from, to) in [
        (
            r#"{ kind = "land" }"#,
            r#"{ kind = "waypoint", north_m = 0, east_m = 0, height_m = 20 }"#,
        ),
        (
            r#"{ kind = "loiter", seconds = 20, radius_m = 50 }"#,
            r#"{ kind = "return" }"#,
        ),
        (
            r#"{ kind = "loiter", seconds = 20, radius_m = 50 }"#,
            r#"{ kind = "waypoint", north_m = 60, east_m = 40, height_m = 90 }"#,
        ),
    ] {
        assert!(MISSION.contains(from));
        assert!(Route::new(&mission(&MISSION.replace(from, to))).is_err(), "{to}");
    }
}

/// Only Brant would know of the fence.
#[test]
fn a_mission_with_a_fence_is_refused() {
    let fence = r#"
[[fence]]
kind = "keep-in"
corners_m = [[-50, -50], [200, -50], [200, 200], [-50, 200]]
"#;
    let error = Route::new(&mission(&format!("{MISSION}{fence}"))).unwrap_err();
    assert!(error.to_string().contains("fence"), "{error}");
}
