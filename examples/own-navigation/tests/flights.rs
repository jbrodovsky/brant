//! Either kind of navigation has to arm, fly and notice what it lacks, as Brant's own does.

use brant_examples::x500::navigation_config;
use brant_flight::strapdown::{Micros, NavError, NavQuantity, StartState};
use brant_flight::{Failsafe, Mode};
use own_navigation::beacons::{Radio, WithBeacons};
use own_navigation::flight::{Flight, Losses, fly};
use own_navigation::observer::Observer;

const LOSS: Micros = Micros(30_000_000);
const WITHOUT_GNSS: Losses = Losses {
    gnss: LOSS,
    ..Losses::NONE
};
const WITHOUT_BOTH: Losses = Losses {
    gnss: LOSS,
    beacons: LOSS,
};
const SEEDS: std::ops::RangeInclusive<u64> = 1..=8;

fn observer(start: &StartState) -> Result<Observer, NavError> {
    let field = navigation_config().magnetic_field;
    Ok(Observer::new(start, field.unwrap()))
}

fn with_observer(seed: u64, losses: Losses) -> Flight {
    fly(seed, losses, &Radio::default(), observer).unwrap()
}

fn with_beacons(seed: u64, losses: Losses) -> Flight {
    let radio = Radio::default();
    fly(seed, losses, &radio, |start| WithBeacons::new(start, &radio)).unwrap()
}

/// It flew the whole mission and landed where it should.
fn assert_as_planned(flight: &Flight, largest_error: f64) {
    println!("{flight:?}");
    assert_eq!((flight.last_mode, flight.failsafe), (Mode::Land, None));
    assert!(flight.largest_error < largest_error && flight.landed_off < largest_error + 1.0);
}

/// It came down level, because it knew that it had lost its position.
fn assert_lost(flight: &Flight) {
    println!("{flight:?}");
    let Some((at, Failsafe::NavigationLost(doubted))) = flight.failsafe else {
        panic!("{flight:?}");
    };
    assert_eq!(flight.last_mode, Mode::Descend);
    assert!(matches!(
        doubted.quantity,
        NavQuantity::Position | NavQuantity::Velocity
    ));
    assert!(at > LOSS);
}

#[test]
fn an_estimator_from_scratch_flies_the_mission() {
    for seed in SEEDS {
        assert_as_planned(&with_observer(seed, Losses::NONE), 3.0);
    }
}

#[test]
fn it_notices_that_gnss_is_lost() {
    for seed in SEEDS {
        assert_lost(&with_observer(seed, WITHOUT_GNSS));
    }
}

#[test]
fn beacons_take_the_place_of_gnss() {
    for seed in SEEDS {
        assert_as_planned(&with_beacons(seed, Losses::NONE), 1.0);
        assert_as_planned(&with_beacons(seed, WITHOUT_GNSS), 1.0);
    }
}

#[test]
fn it_notices_that_the_beacons_are_lost_too() {
    for seed in SEEDS {
        assert_lost(&with_beacons(seed, WITHOUT_BOTH));
    }
}
