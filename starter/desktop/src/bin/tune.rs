//! `just tune`: the same flights with several values of `VELOCITY_TIME_S`.

use std::panic::resume_unwind;
use std::thread;

use vehicle::autopilot::navigation;
use vehicle::flight::{FlightError, Summary, fly};
use vehicle::numbers::VELOCITY_TIME_S;

/// Each value flies with the same sensor errors, so that only the value differs.
const SEEDS: std::ops::RangeInclusive<u64> = 1..=8;
const FACTORS: [f64; 6] = [0.5, 0.75, 1.0, 1.5, 2.0, 3.0];

fn main() {
    println!("The worst of {} flights with each value:", SEEDS.count());
    println!("velocity time   landed   off the lines   touchdown   motor at its limit");
    for factor in FACTORS {
        let value = factor * VELOCITY_TIME_S;
        let (landed, failed): (Vec<_>, Vec<_>) = flights(value).into_iter().partition(Result::is_ok);
        if let Some(Err(error)) = failed.first() {
            println!("{value:11.3} s {:4} of {}   {error}", landed.len(), SEEDS.count());
            continue;
        }
        let landed: Vec<_> = landed.into_iter().flatten().collect();
        let worst = |number: fn(&Summary) -> f64| landed.iter().map(number).fold(0.0, f64::max);
        println!(
            "{value:11.3} s {:4} of {} {:13.2} m {:7.2} m/s {:18.1} %",
            landed.len(),
            SEEDS.count(),
            worst(|summary| summary.off_the_lines_m),
            worst(|summary| summary.touchdown_m_s),
            worst(|summary| summary.at_the_limit_percent),
        );
    }
}

/// All flights with this value. If one panics, so does this.
fn flights(velocity_time: f64) -> Vec<Result<Summary, FlightError>> {
    thread::scope(|scope| {
        let flights: Vec<_> = SEEDS
            .map(|seed| scope.spawn(move || fly(seed, velocity_time, navigation, |_| {})))
            .collect();
        flights
            .into_iter()
            .map(|flight| flight.join().unwrap_or_else(|panic| resume_unwind(panic)))
            .collect()
    })
}
