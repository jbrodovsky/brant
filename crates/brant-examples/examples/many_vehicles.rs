//! Two vehicles in one process, with missions from code outside of the autopilot. With a number, so many fly at once.

use std::io::{Write, stdout};
use std::num::NonZeroUsize;
use std::thread;
use std::time::Instant;

use brant_examples::fleet::{FleetError, Vehicle, advance};
use brant_examples::setup::{meters, place};
use brant_flight::{CommanderStatus, Disarmed, Fences, Geofence, Mission, MissionItem, Place, Request};
use strapdown::uom::si::length;

/// Steps in a second.
const SECOND: usize = 250;

fn main() -> Result<(), FleetError> {
    let threads = thread::available_parallelism()?;
    let arguments: Vec<_> = std::env::args().skip(1).collect();
    count_of(&arguments)?.map_or_else(|| two(threads), |count| many(count, threads))
}

/// How many vehicles these `arguments` ask for. `None` without any.
fn count_of(arguments: &[String]) -> Result<Option<u32>, FleetError> {
    match arguments {
        [] => Ok(None),
        [count] if let Ok(count @ 1..) = count.parse() => Ok(Some(count)),
        _ => Err(format!(
            "`{}` isn't a number of vehicles. Call it as `many_vehicles`, or as `many_vehicles 50`",
            arguments.join(" ")
        )
        .into()),
    }
}

// --8<-- [start:mission]
/// Up to 10 m, to a place so many metres to the north and to the east of the start, back and down.
fn trip(north: f64, east: f64) -> Result<Mission, FleetError> {
    let height = meters(10.0);
    Ok(Mission::new(&[
        MissionItem::TakeOff { height },
        MissionItem::Waypoint {
            north: meters(north),
            east: meters(east),
            height,
        },
        MissionItem::Return,
        MissionItem::Land,
    ])?)
}
// --8<-- [end:mission]

/// A fence round the strip from 40 m to 60 m east, which nobody may enter.
fn no_entry() -> Result<Fences, FleetError> {
    let corners = [(-100.0, 40.0), (100.0, 40.0), (100.0, 60.0), (-100.0, 60.0)].map(|(north, east)| Place {
        north: meters(north),
        east: meters(east),
    });
    Ok(Fences::new(place()?, &[Geofence::keep_out(&corners)?])?)
}

fn two(threads: NonZeroUsize) -> Result<(), FleetError> {
    let mut out = stdout().lock();
    // --8<-- [start:two]
    let mut vehicles = [(1, 0.0), (2, 20.0)]
        .into_iter()
        .map(|(number, east)| Vehicle::new(number, 0.0, east))
        .collect::<Result<Vec<_>, _>>()?;
    for (vehicle, mission) in vehicles.iter_mut().zip([trip(50.0, 0.0)?, trip(0.0, 50.0)?]) {
        vehicle.give(mission, no_entry()?)?;
    }
    advance(&mut vehicles, 20 * SECOND, threads)?;

    for (number, vehicle) in (1..).zip(&mut vehicles) {
        if let Some(CommanderStatus::Disarmed(Disarmed { ready: Err(why), .. })) = vehicle.status() {
            writeln!(out, "vehicle {number} refuses: {why}")?;
            vehicle.give(trip(50.0, 10.0)?, no_entry()?)?;
        }
    }
    advance(&mut vehicles, 1, threads)?;
    for vehicle in &mut vehicles {
        vehicle.request(Request::Arm)?;
    }
    // --8<-- [end:two]
    for _ in 0..5 {
        advance(&mut vehicles, 10 * SECOND, threads)?;
        for (number, vehicle) in (1..).zip(&vehicles) {
            let place = vehicle.place()?;
            let [north, east] = [place.north, place.east].map(|way| way.get::<length::meter>());
            writeln!(
                out,
                "{:3.0} s: vehicle {number} is {}, {north:4.1} m north and {east:4.1} m east",
                vehicle.time().as_seconds(),
                doing(vehicle),
            )?;
        }
    }
    Ok(())
}

fn doing(vehicle: &Vehicle) -> String {
    match vehicle.status() {
        Some(CommanderStatus::Armed(armed)) => armed.stage.mode.to_string(),
        _ => "disarmed".to_owned(),
    }
}

/// Lets `count` vehicles fly for a minute, 20 m from each other, and says how fast that was.
fn many(count: u32, threads: NonZeroUsize) -> Result<(), FleetError> {
    let mut vehicles = (0..count)
        .map(|number| Vehicle::new(number.into(), 0.0, 20.0 * f64::from(number)))
        .collect::<Result<Vec<_>, _>>()?;
    for vehicle in &mut vehicles {
        vehicle.give(trip(50.0, 0.0)?, Fences::default())?;
    }
    let begin = Instant::now();
    advance(&mut vehicles, 20 * SECOND, threads)?;
    for vehicle in &mut vehicles {
        vehicle.request(Request::Arm)?;
    }
    advance(&mut vehicles, 40 * SECOND, threads)?;
    let took = begin.elapsed().as_secs_f64();
    writeln!(
        stdout(),
        "{count} vehicles, 60 s: {took:.1} s on {threads} threads, {:.0} times as fast as real time",
        60.0 / took
    )?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::count_of;

    fn asked(arguments: &[&str]) -> Option<Option<u32>> {
        let arguments: Vec<_> = arguments.iter().map(ToString::to_string).collect();
        count_of(&arguments).ok()
    }

    #[test]
    fn what_is_not_a_number_of_vehicles_is_an_error() {
        assert_eq!(asked(&[]), Some(None));
        assert_eq!(asked(&["50"]), Some(Some(50)));
        for wrong in [&["50x"][..], &["-1"], &["0"], &["many"], &["50", "2"]] {
            assert_eq!(asked(wrong), None, "{wrong:?}");
        }
    }
}
