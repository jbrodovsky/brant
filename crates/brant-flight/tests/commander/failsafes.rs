//! What a vehicle does by itself when something goes wrong, and how it finds back.

use brant_flight::{
    CommanderConfig, Failsafe, Fences, Geofence, HeightLimits, LASTING_DOUBT, LASTING_FAILURE, LostLimits, Manoeuvre,
    Mode, Obstacle, Place, Progress, Refusal, Request, StickInput, lost_limits,
};
use strapdown::uom::si::length;
use strapdown::{Geodetic, Micros, NavQuantity, TangentPlane, Vec3};

use crate::bench::{Belief, Bench, SAMPLE, after, armed, config, disarmed, in_words, is_disarmed, meters, place};
use crate::listener::{listen, listen_by};
use crate::stand_in::Word;

/// How uncertain a position is that is lost, in metres.
const LOST: f64 = 60.0;

/// Forbids all places that are from 100 to 200 m to the north and close to the start.
fn fences() -> Fences {
    let corners = [[100.0, -500.0], [200.0, -500.0], [200.0, 10.0], [100.0, 10.0]].map(|[north, east]| Place {
        north: meters(north),
        east: meters(east),
    });
    Fences::new(place(), &[Geofence::keep_out(&corners).unwrap()]).unwrap()
}

fn believe(bench: &Bench<impl brant_flight::Manoeuvres>, change: impl FnOnce(&mut Belief)) {
    let mut belief = bench.belief.get();
    change(&mut belief);
    bench.belief.set(belief);
}

#[test]
fn without_imu_data_the_actuators_go_off_after_140_ms() {
    let (mut bench, script) = listen();
    script.progress.set(Some(Progress::InTheAir));
    bench.go_on(3.0);
    bench.without_imu = true;
    let output = bench.step();
    let failure = armed(&output.status).autopilot.state.unwrap();
    assert_eq!(failure.since, bench.time);
    let end = after(failure.since, LASTING_FAILURE);
    while after(bench.time, SAMPLE) < end {
        assert!(!is_disarmed(&bench.step().status));
    }
    let output = bench.step();
    assert_eq!(output.actuators, Word("off"));
    assert_eq!(
        disarmed(&output.status).failed.map(|failed| failed.since),
        Some(failure.since)
    );
}

#[test]
fn a_shorter_gap_changes_nothing() {
    let (mut bench, script) = listen();
    script.progress.set(Some(Progress::InTheAir));
    let before = in_words(&bench.go_on(3.0).status);
    bench.without_imu = true;
    bench.go_on(0.13);
    bench.without_imu = false;
    let output = bench.go_on(1.0);
    assert_eq!(in_words(&output.status), before);
    assert_eq!(armed(&output.status).failsafe, None);
}

/// It may just have lifted off.
#[test]
fn it_cannot_be_disarmed_while_nobody_knows_where_it_is() {
    let mut bench = Bench::ready();
    bench.commander.request(Request::Arm).unwrap();
    bench.go_on_until(|status| in_words(status) == "TakeOff 1, take off, on the ground");
    bench.without_imu = true;
    let output = bench.step();
    assert!(!armed(&output.status).is_on_the_ground);
    assert_eq!(bench.commander.request(Request::Disarm), Err(Refusal::Committed));
    bench.without_imu = false;
    bench.step();
    assert_eq!(bench.commander.request(Request::Disarm), Ok(()));
}

/// Where there is little room, a vehicle comes down sooner, but not because of a gap that is shorter than its setting.
#[test]
fn how_long_the_navigation_has_to_be_lost_is_a_setting() {
    let lasting = Micros(1_000_000);
    let config = CommanderConfig {
        lost_limits: LostLimits {
            lasting,
            ..lost_limits()
        },
        ..config()
    };
    let (mut bench, script) = listen_by(config);
    bench.go_on_until(|status| in_words(status) == "Mission 2, line, in the air");
    script.progress.set(Some(Progress::InTheAir));

    for _ in 0..3 {
        believe(&bench, |belief| belief.sigma = LOST);
        assert_eq!(armed(&bench.go_on(0.9).status).failsafe, None);
        believe(&bench, |belief| belief.sigma = 0.1);
        assert_eq!(armed(&bench.go_on(0.1).status).failsafe, None);
    }
    believe(&bench, |belief| belief.sigma = LOST);
    let lost_at = after(bench.time, SAMPLE);
    let output = bench.go_on_until(|status| armed(status).failsafe.is_some());
    assert_eq!(bench.time, after(lost_at, lasting));
    assert_eq!(armed(&output.status).stage.mode, Mode::Descend);
}

#[test]
fn without_a_position_it_comes_down_and_goes_on_when_that_is_back() {
    let (mut bench, script) = listen();
    bench.go_on_until(|status| in_words(status) == "Mission 2, line, in the air");
    script.progress.set(Some(Progress::InTheAir));
    bench.go_on(0.25);
    let elapsed = || script.told.borrow().last().unwrap().situation.elapsed;
    let flown = elapsed();

    believe(&bench, |belief| belief.sigma = LOST);
    let lost_at = after(bench.time, SAMPLE);
    let output = bench.go_on_until(|status| armed(status).failsafe.is_some());
    assert_eq!(bench.time, after(lost_at, LASTING_DOUBT));
    assert_eq!(in_words(&output.status), "Descend 2, descend, in the air");
    let Some(Failsafe::NavigationLost(doubted)) = armed(&output.status).failsafe else {
        panic!("{:?}", armed(&output.status).failsafe);
    };
    assert_eq!((doubted.quantity, doubted.since), (NavQuantity::Position, lost_at));
    assert_eq!(
        bench.commander.request(Request::Hold),
        Err(Refusal::Already(Mode::Descend))
    );

    // It is less uncertain again, but not certain enough for a line.
    believe(&bench, |belief| belief.sigma = 10.0);
    assert_eq!(armed(&bench.go_on(3.0).status).stage.mode, Mode::Descend);

    // It has drifted, and climbs where it is.
    believe(&bench, |belief| {
        belief.sigma = 0.1;
        belief.north = 40.0;
    });
    let output = bench.go_on_until(|status| armed(status).stage.mode != Mode::Descend);
    let stage = armed(&output.status).stage;
    assert_eq!(in_words(&output.status), "Mission 2, climb, in the air");
    let Manoeuvre::Climb { to } = stage.manoeuvre else {
        panic!("{stage:?}");
    };
    // The waypoint is 100 m above the start.
    assert!((to.height - meters(300.0)).abs() < meters(0.01) && (to.north - meters(40.0)).abs() < meters(0.01));
    assert_eq!(armed(&output.status).failsafe, None);

    // Then it goes on with its line where it was, and with the next item after that.
    script.progress.set(None);
    bench.go_on_until(|status| in_words(status) == "Mission 2, line, in the air");
    bench.step();
    assert!(elapsed() > flown);
    bench.go_on_until(|status| in_words(status) == "Mission 3, loiter, in the air");
}

/// What it holds is still there when it has found back.
#[test]
fn a_hold_goes_on_after_a_descent() {
    let (mut bench, script) = listen();
    bench.go_on_until(|status| in_words(status) == "Mission 2, line, in the air");
    bench.commander.request(Request::Hold).unwrap();
    script.progress.set(Some(Progress::InTheAir));
    believe(&bench, |belief| belief.sigma = LOST);
    bench.go_on_until(|status| armed(status).stage.mode == Mode::Descend);
    believe(&bench, |belief| belief.sigma = 0.1);
    bench.go_on_until(|status| in_words(status) == "Hold 2, climb, in the air");
    script.progress.set(None);
    bench.go_on_until(|status| in_words(status) == "Hold 2, loiter, in the air");
    assert_eq!(bench.commander.request(Request::Continue), Ok(()));
    assert_eq!(in_words(&bench.step().status), "Mission 2, line, in the air");
}

/// Loses the navigation until the vehicle comes down, and finds it again. It then climbs.
fn come_down_and_find_back(bench: &mut Bench<crate::listener::Listener>) {
    believe(bench, |belief| belief.sigma = LOST);
    bench.go_on_until(|status| armed(status).stage.mode == Mode::Descend);
    believe(bench, |belief| belief.sigma = 0.1);
    bench.go_on_until(|status| in_words(status).ends_with("climb, in the air"));
}

/// The climb to where it held isn't needed any more, but one to its line is.
#[test]
fn it_can_be_told_to_continue_while_it_climbs_back_to_a_hold() {
    let (mut bench, script) = listen();
    bench.go_on_until(|status| in_words(status) == "Mission 2, line, in the air");
    bench.commander.request(Request::Hold).unwrap();
    script.progress.set(Some(Progress::InTheAir));
    come_down_and_find_back(&mut bench);

    assert_eq!(bench.commander.request(Request::Continue), Ok(()));
    let output = bench.step();
    assert_eq!(in_words(&output.status), "Mission 2, climb, in the air");
    assert_eq!(armed(&output.status).held, None);
    assert_eq!(bench.commander.request(Request::Continue), Err(Refusal::NothingHeld));
    script.progress.set(None);
    bench.go_on_until(|status| in_words(status) == "Mission 2, line, in the air");
    bench.go_on_until(|status| in_words(status) == "Mission 3, loiter, in the air");
}

/// Somebody has asked it to hold while it climbed back to its mission. It doesn't fly the mission without being asked,
/// however often it has to come down.
#[test]
fn a_hold_in_the_climb_after_a_descent_lasts() {
    let (mut bench, script) = listen();
    bench.go_on_until(|status| in_words(status) == "Mission 2, line, in the air");
    script.progress.set(Some(Progress::InTheAir));
    come_down_and_find_back(&mut bench);
    bench.commander.request(Request::Hold).unwrap();
    let held = armed(&bench.step().status).held.unwrap();
    assert!(matches!(held.manoeuvre, Manoeuvre::Line { .. }), "{held:?}");
    come_down_and_find_back(&mut bench);
    script.progress.set(None);
    bench.go_on_until(|status| in_words(status) == "Hold 2, loiter, in the air");
    let output = bench.go_on(5.0);
    assert_eq!(in_words(&output.status), "Hold 2, loiter, in the air");
    assert_eq!(armed(&output.status).held, Some(held));

    bench.commander.request(Request::Continue).unwrap();
    bench.go_on_until(|status| in_words(status) == "Mission 3, loiter, in the air");
}

/// A hold low down, after a descent: before it goes on, it climbs.
#[test]
fn after_a_hold_in_the_climb_it_climbs_on() {
    let (mut bench, script) = listen();
    bench.go_on_until(|status| in_words(status) == "Mission 2, line, in the air");
    script.progress.set(Some(Progress::InTheAir));
    come_down_and_find_back(&mut bench);
    bench.commander.request(Request::Hold).unwrap();
    bench.go_on(1.0);
    bench.commander.request(Request::Continue).unwrap();
    assert_eq!(in_words(&bench.step().status), "Mission 2, climb, in the air");
}

#[test]
fn a_descent_without_an_end_of_the_trouble_ends_on_the_ground() {
    let (mut bench, script) = listen();
    bench.go_on_until(|status| in_words(status) == "Mission 2, line, in the air");
    script.progress.set(Some(Progress::InTheAir));
    believe(&bench, |belief| belief.sigma = LOST);
    bench.go_on_until(|status| armed(status).stage.mode == Mode::Descend);
    script.progress.set(None);
    let output = bench.go_on_until(is_disarmed);
    assert_eq!(disarmed(&output.status).failed, None);
}

#[test]
fn a_mission_across_a_fence_is_not_flown() {
    let mut bench = Bench::ready();
    let across = Fences::new(
        place(),
        &[Geofence::keep_out(
            &[[300.0, 0.0], [500.0, 0.0], [500.0, 300.0], [300.0, 300.0]].map(|[north, east]| Place {
                north: meters(north),
                east: meters(east),
            }),
        )
        .unwrap()],
    )
    .unwrap();
    bench.commander.set_fences(across).unwrap();
    let not_ready = disarmed(&bench.step().status).ready.unwrap_err();
    let reasons: Vec<_> = not_ready.reasons().collect();
    assert_eq!(reasons, [Obstacle::CrossesFence { item: 2, fence: 1 }]);
    assert_eq!(not_ready.to_string(), "item 2 of the mission leads across fence 1");

    bench.commander.set_fences(fences()).unwrap();
    assert_eq!(disarmed(&bench.step().status).ready, Ok(()));
    bench.commander.request(Request::Arm).unwrap();
    assert_eq!(bench.commander.set_fences(Fences::default()), Err(Refusal::Armed));
}

/// The fence is beside the line of the mission. If the vehicle is carried 100 m to the west, its line leads across it.
#[test]
fn a_fence_stays_in_its_place_when_the_vehicle_is_armed_elsewhere() {
    let mut bench = Bench::ready();
    bench.commander.set_fences(fences()).unwrap();
    bench.commander.request(Request::Arm).unwrap();
    bench.go_on_until(is_disarmed);

    let carried = Vec3::north_east_down::<length::meter>(0.0, -100.0, 0.0);
    bench.place = Geodetic::from_ecef(&TangentPlane::new(place()).to_ecef(&carried)).unwrap();
    let crossed = [Obstacle::CrossesFence { item: 2, fence: 1 }];
    let is_crossed = |status: &_| {
        let ready = disarmed(status).ready;
        ready.is_err_and(|not_ready| not_ready.reasons().eq(crossed))
    };
    bench.go_on_until(is_crossed);
    let Err(Refusal::NotReady(not_ready)) = bench.commander.request(Request::Arm) else {
        panic!("it is armed");
    };
    assert!(not_ready.reasons().eq(crossed));

    bench.place = place();
    bench.get_ready();
}

/// A bench whose vehicle has just got across a fence on its line. It flies on until the script says something else.
fn across_a_fence() -> (Bench<crate::listener::Listener>, std::rc::Rc<crate::listener::Script>) {
    let (mut bench, script) = listen();
    bench.commander.request(Request::Disarm).unwrap();
    bench.commander.set_fences(fences()).unwrap();
    bench.get_ready();
    bench.commander.request(Request::Arm).unwrap();
    bench.go_on_until(|status| in_words(status) == "Mission 2, line, in the air");
    script.progress.set(Some(Progress::InTheAir));
    believe(&bench, |belief| {
        belief.north = 150.0;
        belief.up = 90.0;
    });
    (bench, script)
}

#[test]
fn across_a_fence_it_turns_back() {
    let (mut bench, _) = across_a_fence();
    let output = bench.go_on_until(|status| armed(status).stage.mode == Mode::Return);
    assert_eq!(
        armed(&output.status).failsafe,
        Some(Failsafe::OutsideFence { fence: 1 })
    );
    // It can't stay there, but it may land.
    assert_eq!(bench.commander.request(Request::Hold), Err(Refusal::OutsideFence));
    assert_eq!(armed(&bench.go_on(5.0).status).stage.mode, Mode::Return);
    assert_eq!(bench.commander.request(Request::Land), Ok(()));
    let output = bench.go_on(5.0);
    assert_eq!(
        (armed(&output.status).stage.mode, armed(&output.status).failsafe),
        (Mode::Land, None)
    );
}

/// Back on the right side, it still returns until it is asked for something else.
#[test]
fn behind_the_fence_it_can_be_asked_again() {
    let (mut bench, _) = across_a_fence();
    bench.go_on(0.1);
    believe(&bench, |belief| belief.north = 50.0);
    assert_eq!(armed(&bench.go_on(5.0).status).stage.mode, Mode::Return);
    assert_eq!(bench.commander.request(Request::Hold), Ok(()));
    let output = bench.go_on(5.0);
    assert_eq!(
        (armed(&output.status).stage.mode, armed(&output.status).failsafe),
        (Mode::Hold, None)
    );
}

/// The descent wins, and afterwards the vehicle goes on with its return.
#[test]
fn without_a_position_and_across_a_fence_it_comes_down_first() {
    let (mut bench, script) = across_a_fence();
    bench.go_on(0.1);
    believe(&bench, |belief| belief.sigma = LOST);
    bench.go_on_until(|status| armed(status).stage.mode == Mode::Descend);
    believe(&bench, |belief| belief.sigma = 0.1);
    script.progress.set(None);
    let output = bench.go_on_until(|status| armed(status).stage.mode != Mode::Descend);
    assert_eq!(armed(&output.status).stage.mode, Mode::Return);
    bench.go_on_until(is_disarmed);
}

/// While it comes down, nobody knows where it is, so no fence can hold it. It returns as soon as it knows.
#[test]
fn a_descent_that_drifts_across_a_fence_ends_in_a_return() {
    let (mut bench, script) = listen();
    bench.commander.request(Request::Disarm).unwrap();
    bench.commander.set_fences(fences()).unwrap();
    bench.get_ready();
    bench.commander.request(Request::Arm).unwrap();
    bench.go_on_until(|status| in_words(status) == "Mission 2, line, in the air");
    script.progress.set(Some(Progress::InTheAir));
    believe(&bench, |belief| belief.sigma = LOST);
    bench.go_on_until(|status| armed(status).stage.mode == Mode::Descend);
    believe(&bench, |belief| belief.north = 150.0);
    assert_eq!(armed(&bench.go_on(5.0).status).stage.mode, Mode::Descend);
    believe(&bench, |belief| belief.sigma = 0.1);
    bench.go_on_until(|status| armed(status).stage.mode != Mode::Descend);
    let status = *armed(&bench.step().status);
    assert_eq!(
        (status.stage.mode, status.failsafe),
        (Mode::Return, Some(Failsafe::OutsideFence { fence: 1 }))
    );
}

/// The mission leads over a house, and the vehicle sinks into it.
#[test]
fn over_a_house_it_flies_and_in_it_it_turns_back() {
    let (mut bench, script) = listen();
    bench.commander.request(Request::Disarm).unwrap();
    let corners = [[100.0, -500.0], [200.0, -500.0], [200.0, 500.0], [100.0, 500.0]].map(|[north, east]| Place {
        north: meters(north),
        east: meters(east),
    });
    let house = Geofence::keep_out_volume(&corners, None, Some(meters(50.0))).unwrap();
    bench
        .commander
        .set_fences(Fences::new(place(), &[house]).unwrap())
        .unwrap();
    bench.get_ready();
    bench.commander.request(Request::Arm).unwrap();
    bench.go_on_until(|status| in_words(status) == "Mission 2, line, in the air");
    script.progress.set(Some(Progress::InTheAir));
    believe(&bench, |belief| {
        belief.north = 150.0;
        belief.up = 65.0;
    });
    assert_eq!(armed(&bench.go_on(1.0).status).failsafe, None);
    believe(&bench, |belief| belief.up = 49.0);
    let output = bench.go_on_until(|status| armed(status).stage.mode == Mode::Return);
    assert_eq!(
        armed(&output.status).failsafe,
        Some(Failsafe::OutsideFence { fence: 1 })
    );
}

/// A bench whose vehicle has to stay between these heights, and has begun its flight.
fn between(
    floor: Option<f64>,
    ceiling: Option<f64>,
) -> (Bench<crate::listener::Listener>, std::rc::Rc<crate::listener::Script>) {
    let (mut bench, script) = listen();
    bench.commander.request(Request::Disarm).unwrap();
    let heights = HeightLimits::new(floor.map(meters), ceiling.map(meters)).unwrap();
    let fences = Fences::default().with_height_limits(heights);
    bench.commander.set_fences(fences).unwrap();
    bench.get_ready();
    bench.commander.request(Request::Arm).unwrap();
    (bench, script)
}

/// The mission climbs to 60 m first.
#[test]
fn a_mission_above_the_ceiling_is_not_flown() {
    let mut bench = Bench::ready();
    for (floor, ceiling, words) in [
        (Some(70.0), None, "item 1 of the mission isn't above the floor"),
        (None, Some(90.0), "item 2 of the mission isn't below the ceiling"),
    ] {
        let heights = HeightLimits::new(floor.map(meters), ceiling.map(meters)).unwrap();
        let fences = Fences::default().with_height_limits(heights);
        bench.commander.set_fences(fences).unwrap();
        let not_ready = disarmed(&bench.step().status).ready.unwrap_err();
        assert_eq!(not_ready.to_string(), words);
    }
}

#[test]
fn a_way_back_above_the_ceiling_is_not_flown() {
    let (mut bench, _) = listen_by(CommanderConfig {
        return_height: meters(130.0),
        ..config()
    });
    bench.commander.request(Request::Disarm).unwrap();
    let heights = HeightLimits::new(None, Some(meters(120.0))).unwrap();
    let fences = Fences::default().with_height_limits(heights);
    bench.commander.set_fences(fences).unwrap();
    bench.go_on_until(|status| {
        let ready = disarmed(status).ready;
        ready.is_err_and(|not_ready| not_ready.reasons().eq([Obstacle::ReturnsAboveCeiling]))
    });
}

#[test]
fn above_its_ceiling_it_returns() {
    let (mut bench, script) = between(None, Some(120.0));
    bench.go_on_until(|status| in_words(status) == "Mission 2, line, in the air");
    script.progress.set(Some(Progress::InTheAir));
    believe(&bench, |belief| belief.up = 121.0);
    let output = bench.go_on_until(|status| armed(status).stage.mode == Mode::Return);
    assert_eq!(armed(&output.status).failsafe, Some(Failsafe::AboveCeiling));
    assert_eq!(bench.commander.request(Request::Hold), Err(Refusal::OutsideFence));
    believe(&bench, |belief| belief.up = 100.0);
    bench.go_on(0.1);
    assert_eq!(bench.commander.request(Request::Hold), Ok(()));
}

/// It takes off through its floor, and doesn't mind before it is on its way.
#[test]
fn below_its_floor_it_returns_unless_it_climbs() {
    let (mut bench, script) = between(Some(50.0), None);
    script.progress.set(Some(Progress::InTheAir));
    bench.go_on_until(|status| in_words(status) == "TakeOff 1, take off, in the air");
    believe(&bench, |belief| belief.up = 10.0);
    let output = bench.go_on(5.0);
    assert_eq!(in_words(&output.status), "TakeOff 1, take off, in the air");
    // It can't stay there.
    assert_eq!(bench.commander.request(Request::Hold), Err(Refusal::OutsideFence));
    believe(&bench, |belief| belief.up = 60.0);
    script.progress.set(None);
    bench.go_on_until(|status| in_words(status) == "Mission 2, line, in the air");
    script.progress.set(Some(Progress::InTheAir));
    assert_eq!(armed(&bench.step().status).failsafe, None);
    believe(&bench, |belief| belief.up = 49.0);
    let output = bench.go_on_until(|status| armed(status).stage.mode == Mode::Return);
    assert_eq!(armed(&output.status).failsafe, Some(Failsafe::BelowFloor));
}

/// A robot on wheels drives far below what its mission says, and no height is wrong for it.
#[test]
fn a_vehicle_without_a_height_has_no_limits() {
    let (mut bench, script) = listen();
    script.stays_down.set(true);
    bench.commander.request(Request::Disarm).unwrap();
    let heights = HeightLimits::new(Some(meters(20.0)), Some(meters(30.0))).unwrap();
    let fences = Fences::default().with_height_limits(heights);
    bench.commander.set_fences(fences).unwrap();
    bench.get_ready();
    bench.commander.request(Request::Arm).unwrap();
    bench.go_on_until(|status| in_words(status) == "Mission 2, line, in the air");
    script.progress.set(Some(Progress::InTheAir));
    believe(&bench, |belief| belief.up = 0.0);
    assert_eq!(armed(&bench.go_on(5.0).status).failsafe, None);
}

/// It came down because its navigation was lost. To go on with its mission, it has to climb through the floor.
#[test]
fn after_a_descent_it_climbs_back_through_its_floor() {
    let (mut bench, script) = between(Some(50.0), None);
    believe(&bench, |belief| belief.up = 60.0);
    bench.go_on_until(|status| in_words(status) == "Mission 2, line, in the air");
    script.progress.set(Some(Progress::InTheAir));
    believe(&bench, |belief| belief.sigma = LOST);
    bench.go_on_until(|status| armed(status).stage.mode == Mode::Descend);
    believe(&bench, |belief| {
        belief.up = 20.0;
        belief.sigma = 0.1;
    });
    let output = bench.go_on_until(|status| armed(status).stage.mode != Mode::Descend);
    assert_eq!(in_words(&output.status), "Mission 2, climb, in the air");
    let output = bench.go_on(5.0);
    assert_eq!(in_words(&output.status), "Mission 2, climb, in the air");
}

/// Whoever steers it would end the climb, and then it would be below its floor without a reason.
#[test]
fn nobody_steers_it_while_it_climbs_back_through_its_floor() {
    let (mut bench, script) = between(Some(50.0), None);
    believe(&bench, |belief| belief.up = 60.0);
    bench.go_on_until(|status| in_words(status) == "Mission 2, line, in the air");
    script.progress.set(Some(Progress::InTheAir));
    bench.commander.request(Request::Hold).unwrap();
    bench.step();
    believe(&bench, |belief| belief.sigma = LOST);
    bench.go_on_until(|status| armed(status).stage.mode == Mode::Descend);
    believe(&bench, |belief| {
        belief.up = 20.0;
        belief.sigma = 0.1;
    });
    let output = bench.go_on_until(|status| armed(status).stage.mode != Mode::Descend);
    assert_eq!(in_words(&output.status), "Hold 2, climb, in the air");
    let until = after(bench.time, Micros(100_000));
    let refused = bench.commander.steer(Word("left"), until);
    assert_eq!(refused, Err(Refusal::OutsideFence));
    let refused = bench.commander.fly_by_stick(StickInput::default(), until);
    assert_eq!(refused, Err(Refusal::OutsideFence));
    assert_eq!(armed(&bench.go_on(1.0).status).failsafe, None);
    believe(&bench, |belief| belief.up = 60.0);
    bench.go_on(0.1);
    let until = after(bench.time, Micros(100_000));
    assert_eq!(bench.commander.steer(Word("left"), until), Ok(()));
}

/// It has no airspeed sensor that could be wrong.
#[test]
fn far_below_its_line_it_comes_down() {
    let (mut bench, script) = listen();
    bench.go_on_until(|status| in_words(status) == "Mission 2, line, in the air");
    script.progress.set(Some(Progress::InTheAir));
    let asked_at = bench.time;
    let output = bench.go_on_until(|status| armed(status).stage.mode == Mode::Descend);
    assert_eq!(armed(&output.status).failsafe, Some(Failsafe::LosesHeight));
    let waited = bench.time.since(asked_at).unwrap();
    assert!((Micros(10_000_000)..Micros(10_050_000)).contains(&waited), "{waited:?}");
}
