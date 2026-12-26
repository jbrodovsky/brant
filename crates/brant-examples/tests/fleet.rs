//! Many vehicles in one process are the same as each one alone.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use std::num::NonZeroUsize;

use brant_examples::fleet::{Vehicle, advance};
use brant_examples::setup::{meters, place};
use brant_flight::{CommanderStatus, Fences, Geofence, Mission, MissionItem, Place, Refusal, Request};

/// 20 s to find out where they are.
const UNTIL_READY: usize = 5_000;
/// A minute.
const FLIGHT: usize = 15_000;

fn there_and_back(north: f64) -> Mission {
    let height = meters(10.0);
    Mission::new(&[
        MissionItem::TakeOff { height },
        MissionItem::Waypoint {
            north: meters(north),
            east: meters(0.0),
            height,
        },
        MissionItem::Return,
        MissionItem::Land,
    ])
    .unwrap()
}

/// In a row, 20 m from each other.
fn vehicles(count: u8) -> Vec<Vehicle> {
    (0..count)
        .map(|number| {
            let mut vehicle = Vehicle::new(number.into(), 0.0, 20.0 * f64::from(number)).unwrap();
            vehicle.give(there_and_back(30.0), Fences::default()).unwrap();
            vehicle
        })
        .collect()
}

/// Everything that can be told of a vehicle, to the last digit.
fn all_of(vehicle: &Vehicle) -> String {
    format!("{:?} {:?}", vehicle.place().unwrap(), vehicle.status())
}

fn fly(mut vehicles: Vec<Vehicle>, threads: usize) -> Vec<String> {
    let threads = NonZeroUsize::new(threads).unwrap();
    advance(&mut vehicles, UNTIL_READY, threads).unwrap();
    for vehicle in &mut vehicles {
        vehicle.request(Request::Arm).unwrap();
    }
    let mut seen = Vec::new();
    for _ in 0..4 {
        advance(&mut vehicles, FLIGHT / 4, threads).unwrap();
        seen.extend(vehicles.iter().map(all_of));
    }
    assert!(
        vehicles.iter().all(|vehicle| !vehicle.is_armed()),
        "they should be down"
    );
    seen
}

#[test]
fn the_number_of_threads_changes_nothing() {
    let alone = fly(vehicles(5), 1);
    for threads in [2, 3, 16] {
        assert_eq!(fly(vehicles(5), threads), alone, "{threads} threads");
    }
}

#[test]
fn a_vehicle_refuses_what_it_cannot_do() {
    let one = NonZeroUsize::MIN;
    let mut vehicles = vec![Vehicle::new(1, 0.0, 0.0).unwrap()];
    // To the east and to the west of the vehicle, and 20 m north of it.
    let corners = [(20.0, -50.0), (20.0, 50.0), (40.0, 50.0), (40.0, -50.0)].map(|(north, east)| Place {
        north: meters(north),
        east: meters(east),
    });
    let fences = Fences::new(place().unwrap(), &[Geofence::keep_out(&corners).unwrap()]).unwrap();
    vehicles[0].give(there_and_back(30.0), fences).unwrap();
    advance(&mut vehicles, UNTIL_READY, one).unwrap();
    assert!(!vehicles[0].is_ready());
    assert!(matches!(vehicles[0].request(Request::Arm), Err(Refusal::NotReady(_))));

    vehicles[0].give(there_and_back(10.0), fences).unwrap();
    advance(&mut vehicles, 1, one).unwrap();
    vehicles[0].request(Request::Arm).unwrap();
    advance(&mut vehicles, 1, one).unwrap();
    assert!(matches!(vehicles[0].status(), Some(CommanderStatus::Armed(_))));
    assert_eq!(vehicles[0].give(there_and_back(30.0), fences), Err(Refusal::Armed));
}
