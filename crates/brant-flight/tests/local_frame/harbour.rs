//! Whole trips of an Otter in a basin, from arming to disarming. Nothing in here knows of the Earth.

use brant_flight::{
    Failsafe, Fences, Geofence, HeadingSpeed, MissionItem, Mode, Place, PositionSource, PropellerSpeeds, Request,
};
use strapdown::uom::si::f64::{Angle, AngularVelocity, Velocity};
use strapdown::uom::si::velocity;
use strapdown::{Micros, NavQuantity, SensorEvent, SensorSample};

use crate::boat::{BY_CAMERAS, BY_LOG, EYES, Setup, Trip};
use crate::rover::meters;

/// Around a square, in metres from the start.
const CORNERS: [[f64; 2]; 3] = [[20.0, 0.0], [20.0, 20.0], [0.0, 20.0]];

const BY_BOTH: Setup = Setup {
    has_log: true,
    ..BY_CAMERAS
};

fn waypoint(north: f64, east: f64) -> MissionItem {
    MissionItem::Waypoint {
        north: meters(north),
        east: meters(east),
        height: meters(1.0),
    }
}

fn mission() -> Vec<MissionItem> {
    let mut items = vec![MissionItem::TakeOff { height: meters(1.0) }];
    items.extend(CORNERS.map(|[north, east]| waypoint(north, east)));
    items.extend([MissionItem::Return, MissionItem::Land]);
    items
}

fn far_away() -> [MissionItem; 3] {
    [
        MissionItem::TakeOff { height: meters(1.0) },
        waypoint(300.0, 0.0),
        MissionItem::Land,
    ]
}

const fn is_from_eyes(event: &SensorEvent) -> bool {
    matches!(event.sample, SensorSample::Position(_) | SensorSample::Heading(_))
}

const fn is_no_imu(event: &SensorEvent) -> bool {
    !matches!(event.sample, SensorSample::Imu(_))
}

const fn is_anything(_: &SensorEvent) -> bool {
    true
}

/// By a log alone from a place that it was told, and by cameras alone that find it: at the origin and elsewhere, in still water,
/// against a current and in waves.
#[test]
fn a_boat_sails_a_mission_in_a_basin() {
    for (setup, most_off) in [
        (BY_LOG, 2.0),
        (BY_CAMERAS, 0.3),
        (
            Setup {
                there: [5.0, -3.0, 120.0],
                current: [0.0, 0.3],
                ..BY_LOG
            },
            2.0,
        ),
        (
            Setup {
                there: [5.0, -3.0, 120.0],
                current: [0.0, 0.3],
                ..BY_CAMERAS
            },
            0.3,
        ),
        (Setup { waves: 0.3, ..BY_LOG }, 4.0),
        (
            Setup {
                waves: 0.3,
                ..BY_CAMERAS
            },
            0.3,
        ),
        (Setup { waves: 0.3, ..BY_BOTH }, 0.3),
    ] {
        let mut trip = setup.moor(&mission());
        let ready_after = trip.cast_off();
        // Whoever was told where it is has nothing to wait for.
        assert_eq!(ready_after < 0.1, setup.is_assigned, "{setup:?}: {ready_after} s");
        let end = trip.finish();
        assert_eq!((end.failed, end.gave_up), (None, None), "{setup:?}");
        let source = (!setup.is_assigned).then_some(PositionSource::Outside(EYES));
        assert_eq!(end.starts_from, source, "{setup:?}");

        let modes = [Mode::TakeOff, Mode::Mission, Mode::Return, Mode::Land];
        assert_eq!(trip.modes(), modes, "{setup:?}");
        let [north, east, _] = setup.there;
        let corners = CORNERS.map(|corner| trip.nearest_to([north + corner[0], east + corner[1]]));
        let end = trip.last().place;
        let from_start = (end.x - north).hypot(end.y - east);
        let off = trip.most_off();
        println!("{setup:?}: {corners:.2?} m from the corners, {from_start:.2} m from the start, {off:.2} m off");
        assert!(off < most_off, "{setup:?}: {off} m");
        // It arrives within 1 m, and lies within 1.5 m of its place, plus what a current needs to turn it.
        assert!(
            corners.iter().all(|way| *way < 1.0 + most_off),
            "{setup:?}: {corners:?}"
        );
        assert!(from_start < 2.5 + most_off, "{setup:?}: {from_start} m");
    }
}

/// How far the boat came from where it was lost, along its line and beside it, in metres.
fn strayed(trip: &Trip) -> [f64; 2] {
    let beside = trip.moments.iter().map(|now| now.place.y.abs()).fold(0.0, f64::max);
    [trip.last().place.x - 10.0, beside]
}

/// Sails until `is_lost` begins 10 m from the start, and on until a failsafe. Gives the time in between in seconds.
fn lose(setup: Setup, is_lost: fn(&SensorEvent) -> bool) -> (Trip, f64) {
    let mut trip = setup.moor(&far_away());
    trip.cast_off();
    trip.until(|now| now.place.x > 10.0);
    trip.is_lost = is_lost;
    let lost_at = trip.last().time;
    trip.until(|now| now.armed.failsafe.is_some());
    let after = trip.last().time - lost_at;
    println!(
        "{setup:?}: {:?} after {after:.1} s, {:.1} m off",
        trip.last().armed.failsafe,
        trip.last().off
    );
    (trip, after)
}

fn assert_stopped(trip: &mut Trip, quantity: NavQuantity) {
    let failsafe = trip.last().armed.failsafe;
    assert!(
        matches!(failsafe, Some(Failsafe::NavigationLost(doubted)) if doubted.quantity == quantity),
        "{failsafe:?}"
    );
    let stopped = trip.last().time;
    trip.until(|now| now.time > stopped + 1.0);
    assert_eq!(trip.last().propellers, PropellerSpeeds::default());
}

/// It doesn't take long without anything that shows how fast it is, in still water or in waves.
#[test]
fn with_its_imu_alone_a_boat_stops_its_propellers_within_seconds() {
    for waves in [0.0, 0.3] {
        for (setup, is_lost) in [
            (BY_CAMERAS, is_from_eyes as fn(&SensorEvent) -> bool),
            (BY_BOTH, is_no_imu),
        ] {
            for seed in 1..=3 {
                let (mut trip, after) = lose(Setup { waves, seed, ..setup }, is_lost);
                assert!((2.0..3.5).contains(&after), "{setup:?}: {after} s");
                let off = trip.last().off;
                assert_stopped(&mut trip, NavQuantity::Velocity);
                // It glides on for a while.
                let stopped = trip.last().time;
                trip.until(|now| now.time > stopped + 30.0);
                let [ahead, beside] = strayed(&trip);
                println!("waves {waves}, seed {seed}: {off:.1} m off, {ahead:.1} m ahead, {beside:.1} m beside");
                assert!(
                    off < 3.0 && ahead < 6.5 && beside < 4.5,
                    "{setup:?}: {off} m, {ahead} m, {beside} m"
                );
            }
        }
    }
}

/// The log carries it on, until it has come so far that its place is uncertain by 2 m.
#[test]
fn with_its_log_a_boat_goes_on_for_two_minutes_without_its_cameras() {
    for (waves, most_off) in [(0.0, 5.0), (0.3, 16.0)] {
        for seed in 1..=3 {
            let setup = Setup { waves, seed, ..BY_BOTH };
            let (mut trip, after) = lose(setup, is_from_eyes);
            assert!((100.0..150.0).contains(&after), "{setup:?}: {after} s");
            let (off, [_, beside]) = (trip.last().off, strayed(&trip));
            println!("waves {waves}, seed {seed}: {off:.1} m off, {beside:.1} m beside");
            assert!(off < most_off && beside < most_off, "{setup:?}: {off} m, {beside} m");
            assert_stopped(&mut trip, NavQuantity::Position);
        }
    }
}

/// Something hides it from the cameras again and again.
#[test]
fn short_gaps_in_the_fixes_don_t_stop_a_boat() {
    for waves in [0.0, 0.3] {
        for gap in [1.0, 2.0] {
            for seed in 1..=3 {
                let setup = Setup {
                    waves,
                    seed,
                    ..BY_CAMERAS
                };
                let mut trip = setup.moor(&far_away());
                trip.cast_off();
                trip.until(|now| now.place.x > 10.0);
                let mut is_on_its_way = true;
                while is_on_its_way {
                    let now = trip.last().time;
                    trip.is_lost = is_from_eyes;
                    trip.until(|later| later.time > now + gap);
                    trip.is_lost = |_| false;
                    trip.until(|later| later.time > now + gap + 1.0);
                    is_on_its_way = trip.last().place.x < 80.0;
                }
                assert_eq!(
                    trip.modes(),
                    [Mode::TakeOff, Mode::Mission],
                    "{setup:?}, gaps of {gap} s"
                );
            }
        }
    }
}

#[test]
fn a_boat_that_cameras_see_needs_no_imu() {
    let mut trip = BY_CAMERAS.moor(&far_away());
    trip.cast_off();
    trip.until(|now| now.place.x > 10.0);
    trip.is_lost = |event| matches!(event.sample, SensorSample::Imu(_));
    assert_eq!(trip.finish().failed, None);
    assert!(trip.moments.iter().all(|now| now.armed.failsafe.is_none()));
    assert!(trip.nearest_to([300.0, 0.0]) < 1.3);
}

/// Nobody knows how it moves then, so there is no state to steer by.
#[test]
fn without_any_sensor_its_propellers_stop_within_half_a_second() {
    let mut trip = BY_BOTH.moor(&far_away());
    trip.cast_off();
    trip.until(|now| now.place.x > 10.0);
    trip.is_lost = is_anything;
    let lost_at = trip.last().time;
    let end = trip.finish();
    assert!(end.failed.is_some());
    let after = trip.last().time - lost_at;
    assert!((0.35..0.5).contains(&after), "{after} s");
}

#[test]
fn a_boat_goes_on_when_the_cameras_see_it_again_and_gives_up_after_two_minutes() {
    let drifting = Setup {
        current: [0.0, 0.1],
        ..BY_CAMERAS
    };
    let (mut trip, _) = lose(drifting, is_from_eyes);
    let stopped = trip.last().time;
    trip.until(|now| now.time > stopped + 20.0);
    trip.is_lost = |_| false;
    trip.until(|now| now.armed.stage.mode == Mode::Mission);
    let last = trip.last();
    assert!(last.time - stopped < 25.0 && last.off < 0.3, "{last:?}");
    trip.finish();
    assert!(trip.nearest_to([300.0, 0.0]) < 1.3);

    let (mut trip, _) = lose(drifting, is_from_eyes);
    let stopped = trip.last().time;
    trip.finish();
    let waited = trip.last().time - stopped;
    assert!((waited - 120.0).abs() < 0.1, "{waited} s");
}

/// Another program steers it to the north at 1 m/s, over a fence that it doesn't know of. The cameras go blind 2 m before that,
/// and the boat still knows for long enough where it is.
#[test]
fn a_fence_in_a_basin_holds_until_the_place_is_lost() {
    let corner = |north, east| Place {
        north: meters(north),
        east: meters(east),
    };
    let corners = [
        corner(-10.0, -10.0),
        corner(12.0, -10.0),
        corner(12.0, 10.0),
        corner(-10.0, 10.0),
    ];
    for seed in 1..=3 {
        let within = [far_away()[0], waypoint(8.0, 0.0), MissionItem::Land];
        let mut trip = Setup { seed, ..BY_CAMERAS }.moor(&within);
        let fences = Fences::local(&[Geofence::keep_in(&corners).unwrap()]).unwrap();
        trip.commander.set_fences(fences).unwrap();
        trip.cast_off();
        trip.until(|now| now.place.x > 2.0);
        trip.commander.request(Request::Hold).unwrap();
        while trip.last().armed.failsafe.is_none() {
            let now = *trip.last();
            if now.place.x > 10.0 {
                trip.is_lost = is_from_eyes;
            }
            let north = HeadingSpeed {
                heading: Angle::default(),
                rate: AngularVelocity::default(),
                speed: Velocity::new::<velocity::meter_per_second>(1.0),
            };
            let until = Micros::from_seconds(now.time + 0.5).unwrap();
            trip.commander.steer(north, until).unwrap();
            trip.until(|later| later.time > now.time + 0.2);
        }
        let last = *trip.last();
        assert_eq!(
            last.armed.failsafe,
            Some(Failsafe::OutsideFence { fence: 1 }),
            "seed {seed}"
        );
        assert!((11.0..13.0).contains(&last.place.x), "seed {seed}: {:?}", last.place);
        // On its way back, it is lost and stops.
        assert_eq!(last.armed.stage.mode, Mode::Return, "seed {seed}");
        trip.until(|now| now.armed.stage.mode == Mode::Descend);
        let farthest = trip.moments.iter().map(|now| now.place.x).fold(0.0, f64::max);
        println!("seed {seed}: it turned back at {farthest:.1} m");
        // It needs 4 to 6 m to turn round, also if the cameras still see it.
        assert!(farthest < 18.0, "seed {seed}: {farthest} m");
    }
}
