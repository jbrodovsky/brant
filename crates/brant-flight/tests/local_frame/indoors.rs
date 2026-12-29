//! Whole flights of an x500 in a room, from arming to disarming. Nothing in here knows of the Earth.

use brant_flight::strapdown::uom::si::f64::Angle;
use brant_flight::{
    Failsafe, Fences, Geofence, MissionItem, Mode, MultirotorCommand, Place, PositionSource, Request, TrajectoryPoint,
};
use strapdown::uom::si::{length, velocity};
use strapdown::{Doubt, Micros, NavQuantity, SensorEvent, SensorSample, Vec3};

use crate::copter::{Copter, EYES, STANDING, Setup, WITH_CAMERAS, WITH_LIDAR};
use crate::rover::meters;

/// How high it flies above its start, in metres.
const HEIGHT: f64 = 1.5;
/// Around a square, in metres from the start.
const CORNERS: [[f64; 2]; 3] = [[3.0, 0.0], [3.0, 3.0], [0.0, 3.0]];
const SEEDS: std::ops::RangeInclusive<u64> = 1..=6;

fn mission() -> Vec<MissionItem> {
    let corners = CORNERS.map(|[north, east]| MissionItem::Waypoint {
        north: meters(north),
        east: meters(east),
        height: meters(HEIGHT),
    });
    let mut items = vec![MissionItem::TakeOff { height: meters(HEIGHT) }];
    items.extend(corners);
    items.extend([MissionItem::Return, MissionItem::Land]);
    items
}

const fn is_from_eyes(event: &SensorEvent) -> bool {
    matches!(event.sample, SensorSample::Position(_) | SensorSample::Heading(_))
}

const fn is_height(event: &SensorEvent) -> bool {
    is_range(event) || is_pressure(event)
}

const fn is_range(event: &SensorEvent) -> bool {
    matches!(event.sample, SensorSample::Range(_))
}

const fn is_pressure(event: &SensorEvent) -> bool {
    matches!(event.sample, SensorSample::Baro(_))
}

const fn is_no_imu(event: &SensorEvent) -> bool {
    !is_imu(event)
}

const fn is_imu(event: &SensorEvent) -> bool {
    matches!(event.sample, SensorSample::Imu(_))
}

/// Checks a flight without a fault: it went to every corner and back, and it knew where it was.
fn assert_flown(copter: &Copter, setup: &Setup) {
    let modes = [Mode::TakeOff, Mode::Mission, Mode::Return, Mode::Land];
    assert_eq!(copter.modes(), modes, "{setup:?}");
    let [north, east, _] = setup.there;
    let corners = CORNERS.map(|corner| copter.nearest_to([north + corner[0], east + corner[1], HEIGHT]));
    let end = copter.last().place;
    let from_start = (end.x - north).hypot(end.y - east);
    let off = [0, 1].map(|axis| copter.most(|moment| moment.off[axis]));
    let sink = copter.touched_down_at.unwrap();
    println!(
        "{setup:?}: {corners:.2?} m from the corners, {from_start:.2} m from the start, {off:.3?} m off, {sink:.2} m/s \
         down, after {:.1} s",
        copter.last().time
    );
    assert!(corners.iter().all(|way| *way < 0.3), "{setup:?}: {corners:?}");
    assert!(from_start < 0.3 && end.z.abs() < 0.02, "{setup:?}: {end:?}");
    assert!(off[0] < 0.2 && off[1] < 0.25, "{setup:?}: {off:?}");
    assert!(sink < 0.8, "{setup:?}: {sink} m/s");
    assert!(
        copter.moments.iter().all(|now| now.armed.failsafe.is_none()),
        "{setup:?}"
    );
}

/// From the origin of the frame, which is where the vehicle stands or on the floor, and from a place that was told or found.
#[test]
fn it_flies_a_mission_and_lands_with_every_source_and_height_sensor() {
    let elsewhere = [4.0, -2.0, 120.0];
    for setup in [
        WITH_CAMERAS,
        // It stands at (0, 0, 0), so the floor is lower than that.
        Setup {
            is_assigned: true,
            floor: -STANDING,
            ..WITH_CAMERAS
        },
        Setup {
            has_range_finder: false,
            has_barometer: false,
            there: elsewhere,
            ..WITH_CAMERAS
        },
        Setup {
            floor: -STANDING,
            ..WITH_LIDAR
        },
        Setup {
            there: elsewhere,
            is_assigned: false,
            ..WITH_LIDAR
        },
        Setup {
            has_barometer: false,
            there: elsewhere,
            ..WITH_LIDAR
        },
        Setup {
            has_range_finder: false,
            ..WITH_LIDAR
        },
    ] {
        let mut copter = setup.stand(&mission());
        let ready_after = copter.arm();
        assert!((11.9..13.0).contains(&ready_after), "{setup:?}: {ready_after} s");
        let end = copter.finish();
        assert_eq!((end.failed, end.gave_up), (None, None), "{setup:?}");
        let source = (!setup.is_assigned).then_some(PositionSource::Outside(EYES));
        assert_eq!(end.starts_from, source, "{setup:?}");
        assert_flown(&copter, &setup);
    }
}

/// Nobody would see it in the air. If it was told where it stands, that is no reason to take off.
#[test]
fn it_stays_on_the_floor_until_something_shows_its_place_and_its_height() {
    let sees_no_height = Setup {
        has_range_finder: false,
        has_barometer: false,
        ..WITH_LIDAR
    };
    let told = Setup {
        is_assigned: true,
        ..WITH_CAMERAS
    };
    let blind: fn(&SensorEvent) -> bool = is_from_eyes;
    for (setup, is_lost, missing) in [
        (sees_no_height, None, NavQuantity::Height),
        (told, Some(blind), NavQuantity::Position),
    ] {
        let mut copter = setup.stand(&mission());
        copter.is_lost = is_lost.unwrap_or(|_| false);
        copter.arm();
        let armed_at = copter.time();
        let end = copter.finish();
        let doubts = end.gave_up.unwrap();
        let doubted = doubts.iter().next().unwrap();
        assert_eq!(doubted.quantity, missing, "{setup:?}");
        assert!(matches!(doubted.doubt, Doubt::NotMeasured { .. }), "{doubted}");
        let waited = copter.last().time - armed_at;
        assert!((4.9..5.1).contains(&waited), "{setup:?}: {waited} s");
        assert!(copter.most(|moment| moment.place.z) < 0.01, "{setup:?}");
    }
    // One that has to be found first isn't even ready.
    let mut copter = WITH_CAMERAS.stand(&mission());
    copter.is_lost = is_from_eyes;
    let why = copter.not_ready_after(20.0);
    assert!(why.contains("nothing from position source 3"), "{why}");
}

/// What is lost on the way to the first corner, what the vehicle then says that it can't trust, and in which times, in seconds, it
/// says so and stands on the floor.
struct Loss {
    setup: Setup,
    is_lost: fn(&SensorEvent) -> bool,
    quantity: NavQuantity,
    comes_down_after: [f64; 2],
    stands_after: [f64; 2],
}

/// The failsafe comes 5 s after the navigation has become more uncertain than the limits for a room.
#[test]
fn it_comes_down_when_it_loses_its_place_or_its_height() {
    let losses = [WITH_CAMERAS, WITH_LIDAR].map(|setup| {
        let place = Loss {
            setup,
            is_lost: is_from_eyes,
            quantity: NavQuantity::Position,
            comes_down_after: [7.5, 9.5],
            stands_after: [10.5, 13.0],
        };
        let all_but_the_imu = Loss {
            is_lost: is_no_imu,
            stands_after: [10.5, 15.0],
            ..place
        };
        [place, all_but_the_imu]
    });
    let height = Loss {
        setup: WITH_LIDAR,
        is_lost: is_height,
        quantity: NavQuantity::Height,
        comes_down_after: [12.0, 15.0],
        stands_after: [15.0, 21.0],
    };
    for loss in losses.iter().flatten().chain([&height]) {
        let worst = SEEDS.map(|seed| lose(loss, seed)).reduce(f64::max);
        println!(
            "{:?}, {}: up to {:.1} m off",
            loss.setup.eyes,
            loss.quantity,
            worst.unwrap()
        );
    }
}

/// How far from its line it touched the floor, in metres.
fn lose(loss: &Loss, seed: u64) -> f64 {
    let mut copter = Setup { seed, ..loss.setup }.stand(&far_away());
    copter.arm();
    copter.until(|now| now.place.x > 1.0);
    copter.is_lost = loss.is_lost;
    let lost_at = copter.last().time;
    copter.until(|now| now.armed.failsafe.is_some());
    let context = format!("{:?}, seed {seed}", loss.setup.eyes);
    let Some(Failsafe::NavigationLost(doubted)) = copter.last().armed.failsafe else {
        panic!("{context}: {:?}", copter.last().armed.failsafe)
    };
    assert_eq!(
        (doubted.quantity, doubted.doubt),
        (loss.quantity, Doubt::TooUncertain),
        "{context}"
    );
    let decided = copter.last().time - lost_at;
    let end = copter.finish();
    let last = copter.last();
    let stands = last.time - lost_at;
    println!(
        "{context}, {}: comes down after {decided:.1} s, stands after {stands:.1} s, {:.2} m/s down",
        loss.quantity,
        copter.touched_down_at.unwrap()
    );
    assert_eq!(end.failed, None, "{context}");
    let is_in = |[from, to]: [f64; 2], time| (from..to).contains(&time);
    assert!(is_in(loss.comes_down_after, decided), "{context}: {decided} s");
    assert!(is_in(loss.stands_after, stands), "{context}: {stands} s");
    assert!(
        last.place.z.abs() < 0.02 && copter.touched_down_at.unwrap() < 1.0,
        "{context}"
    );
    assert_eq!(copter.modes().last(), Some(&Mode::Descend), "{context}");
    last.off[0].max(last.place.y.abs())
}

/// Straight on for half a minute, so that no loss has to do with a corner.
fn far_away() -> [MissionItem; 3] {
    [
        MissionItem::TakeOff { height: meters(HEIGHT) },
        MissionItem::Waypoint {
            north: meters(30.0),
            east: meters(0.0),
            height: meters(HEIGHT),
        },
        MissionItem::Land,
    ]
}

/// Cameras show the height as well, and a range finder and a barometer can each do without the other.
#[test]
fn it_flies_on_if_another_sensor_shows_the_height() {
    for (setup, is_lost) in [
        (WITH_CAMERAS, is_height as fn(&SensorEvent) -> bool),
        (WITH_LIDAR, is_range),
        (WITH_LIDAR, is_pressure),
    ] {
        let mut copter = setup.stand(&mission());
        copter.arm();
        copter.until(|now| now.place.x > 1.0);
        copter.is_lost = is_lost;
        copter.finish();
        assert_flown(&copter, &setup);
    }
}

/// Without its IMU it can't stay level, in a room or elsewhere.
#[test]
fn its_motors_go_off_if_the_imu_is_lost() {
    let mut copter = WITH_CAMERAS.stand(&mission());
    copter.arm();
    copter.until(|now| now.place.x > 1.0);
    let lost_at = copter.last().time;
    copter.is_lost = is_imu;
    let end = copter.finish();
    assert!(end.failed.is_some());
    let after = copter.last().time - lost_at;
    assert!((0.13..0.16).contains(&after), "{after} s");
}

/// It climbs back to its line, and flies the rest of its mission.
#[test]
fn it_goes_on_if_the_cameras_see_it_again() {
    for seed in SEEDS {
        let setup = Setup { seed, ..WITH_CAMERAS };
        let mut copter = setup.stand(&far_away());
        copter.arm();
        copter.until(|now| now.place.x > 1.0);
        copter.is_lost = is_from_eyes;
        copter.until(|now| now.armed.stage.mode == Mode::Descend);
        copter.go_on(1.0);
        copter.is_lost = |_| false;
        let back_at = copter.last().time;
        copter.until(|now| now.armed.stage.mode != Mode::Descend);
        let last = copter.last();
        assert_eq!(
            (last.armed.stage.mode, last.armed.failsafe),
            (Mode::Mission, None),
            "seed {seed}"
        );
        println!(
            "seed {seed}: it goes on after {:.2} s, {:.2} m off",
            last.time - back_at,
            last.off[0]
        );
        assert!(last.off[0] < 0.1, "seed {seed}: {} m", last.off[0]);
        copter.finish();
        let modes = [Mode::TakeOff, Mode::Mission, Mode::Descend, Mode::Mission, Mode::Land];
        assert_eq!(copter.modes(), modes, "seed {seed}");
        let end = copter.last().place;
        assert!((end.x - 30.0).hypot(end.y) < 0.3, "seed {seed}: {end:?}");
    }
}

/// Another program steers it to the north at 0.5 m/s, and doesn't know of the fence 2 m from the origin.
fn steer_north(copter: &mut Copter) {
    let last = copter.last();
    let (now, north) = (last.time, last.place.x);
    let command = MultirotorCommand::Fly(TrajectoryPoint {
        // Its places count from the start, which is half a metre south of the origin.
        position: Vec3::north_east_down::<length::meter>(north + 0.5, 0.0, -HEIGHT),
        velocity: Vec3::north_east_down::<velocity::meter_per_second>(0.5, 0.0, 0.0),
        acceleration: Vec3::zeros(),
        heading: Angle::default(),
    });
    let until = Micros::from_seconds(now + 0.5).unwrap();
    copter.commander.steer(command, until).unwrap();
}

/// The cameras go blind 1 m before the fence, and the vehicle still turns back there, because it knows for long enough where it is.
/// Then it doesn't any more, and comes down.
#[test]
fn a_fence_holds_until_the_place_is_lost() {
    let corner = |north, east| Place {
        north: meters(north),
        east: meters(east),
    };
    let corners = [
        corner(-3.0, -3.0),
        corner(2.0, -3.0),
        corner(2.0, 3.0),
        corner(-3.0, 3.0),
    ];
    for seed in SEEDS {
        let setup = Setup {
            seed,
            there: [-0.5, 0.0, 0.0],
            ..WITH_CAMERAS
        };
        let up = [MissionItem::TakeOff { height: meters(HEIGHT) }, MissionItem::Land];
        let mut copter = setup.stand(&up);
        let fences = Fences::local(&[Geofence::keep_in(&corners).unwrap()]).unwrap();
        copter.commander.set_fences(fences).unwrap();
        copter.arm();
        copter.until(|now| now.place.z > 1.0);
        copter.commander.request(Request::Hold).unwrap();
        copter.go_on(2.0);
        while copter.last().armed.failsafe.is_none() {
            if copter.last().place.x > 1.0 {
                copter.is_lost = is_from_eyes;
            }
            steer_north(&mut copter);
            copter.go_on(0.1);
        }
        let last = *copter.last();
        assert_eq!(
            last.armed.failsafe,
            Some(Failsafe::OutsideFence { fence: 1 }),
            "seed {seed}"
        );
        // On its way to no waypoint, it lands where it started.
        assert_eq!(last.armed.stage.mode, Mode::Land, "seed {seed}");
        assert!((1.8..2.3).contains(&last.place.x), "seed {seed}: {:?}", last.place);
        copter.finish();
        let farthest = copter.most(|now| now.place.x);
        println!(
            "seed {seed}: it turned back at {farthest:.2} m, and ended in {:?}",
            copter.modes().last()
        );
        assert!(farthest < 2.7, "seed {seed}: {farthest} m");
    }
}
