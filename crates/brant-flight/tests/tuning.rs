//! Which gains a vehicle can fly with.

#![cfg(test)]

use brant_flight::otter::SteeringTuning;
use brant_flight::strapdown::uom::si::f64::Time;
use brant_flight::strapdown::uom::si::time::second;
use brant_flight::{AttitudeTuning, ControlFault, aerosonde, otter, x500};

fn problem(result: Result<(), ControlFault>) -> String {
    result.unwrap_err().to_string()
}

#[test]
fn the_usual_gains_are_quick_enough() {
    let response = x500::response().velocity_time;
    x500::TUNING.check(&x500::inertia_kg_m2(), response).unwrap();
    let response = aerosonde::response().course_time;
    aerosonde::TUNING.check(&aerosonde::inertia_kg_m2(), response).unwrap();
}

/// The bound is `0.0217 * (2 / 0.2)^2 = 2.17` N m/rad for an x500 with its usual response.
#[test]
fn an_attitude_that_is_slower_than_the_position_is_refused() {
    let check = |attitude, seconds| {
        let tuning = AttitudeTuning {
            attitude,
            ..x500::TUNING
        };
        tuning.check(&x500::inertia_kg_m2(), Time::new::<second>(seconds))
    };
    check(2.18, 0.2).unwrap();
    let reason = "setting: the attitude gain is too low for how quickly the vehicle should respond";
    assert_eq!(problem(check(2.16, 0.2)), reason);
    check(2.16, 0.3).unwrap();
    assert_eq!(problem(check(3.0, 0.15)), reason);
}

/// The rate gain damps, and the integral gain takes some of that away. With no integral it is `rate / (2 * sqrt(J * attitude))`.
#[test]
fn a_multirotor_needs_damping() {
    let inertia = x500::inertia_kg_m2();
    let tuning = |rate, integral| AttitudeTuning {
        rate,
        integral,
        ..x500::TUNING
    };
    x500::TUNING.check_damping(&inertia).unwrap();
    let expected = 0.5 / (2.0 * (0.0217_f64 * 3.0).sqrt());
    assert!((tuning(0.5, 0.0).damping(&inertia) - expected).abs() < 1e-12);
    tuning(0.21, 0.0).check_damping(&inertia).unwrap();
    for bad in [
        tuning(0.2, 0.0),
        tuning(0.21, 2.0),
        tuning(0.01, 0.5),
        tuning(f64::NAN, 0.5),
    ] {
        assert!(problem(bad.check_damping(&inertia)).contains("rate gain is too low"));
    }
}

#[test]
fn a_gain_that_is_no_gain_is_refused_by_its_name() {
    let usual = x500::TUNING;
    for (tuning, name) in [
        (AttitudeTuning { attitude: 0.0, ..usual }, "attitude gain"),
        (
            AttitudeTuning {
                rate: f64::NAN,
                ..usual
            },
            "rate gain",
        ),
        (
            AttitudeTuning {
                integral: -0.1,
                ..usual
            },
            "integral gain",
        ),
    ] {
        let problem = problem(tuning.check(&x500::inertia_kg_m2(), x500::response().velocity_time));
        assert!(problem.contains(name), "{problem}");
    }
    let usual = otter::tuning();
    for (tuning, name) in [
        (
            SteeringTuning {
                heading_time: Time::new::<second>(0.0),
                ..usual
            },
            "heading",
        ),
        (SteeringTuning { turn: -1.0, ..usual }, "gain of the turn"),
        (
            SteeringTuning {
                turn_integral: f64::INFINITY,
                ..usual
            },
            "integral gain of the turn",
        ),
        (SteeringTuning { speed: 0.0, ..usual }, "gain of the speed"),
        (
            SteeringTuning {
                speed_integral: 0.0,
                ..usual
            },
            "integral gain of the speed",
        ),
    ] {
        let problem = problem(otter::steering_with(&tuning).map(|_| ()));
        assert!(problem.contains(name), "{problem}");
    }
}
