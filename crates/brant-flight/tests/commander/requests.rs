//! What is refused, and that it changes nothing. And who can steer a vehicle that holds.

use brant_flight::strapdown::Micros;
use brant_flight::strapdown::uom::si::f64::Velocity;
use brant_flight::strapdown::uom::si::{length, velocity};
use brant_flight::{CommanderStatus, ControlFault, Manoeuvre, Mode, Refusal, Request, StickInput};

use crate::bench::{Belief, Bench, SAMPLE, after, armed, demo_mission, disarmed, in_words};
use crate::stand_in::{NONSENSE, Word};

/// Two commanders get the same events. One of them is asked for all that it has to refuse, and gives the same output
/// as the other in every step.
#[test]
fn a_refused_request_changes_nothing() {
    use Request::{Arm, Continue, Disarm, Hold, Land, Return};
    let on_the_ground = [Hold, Continue, Return, Land].map(|request| (request, Refusal::OnTheGround));
    let committed = [Disarm, Hold, Continue, Return, Land].map(|request| (request, Refusal::Committed));
    let line = [(Disarm, Refusal::InTheAir), (Continue, Refusal::NothingHeld)];
    let cases = [
        ("TakeOff 1, wait, on the ground", &on_the_ground[..]),
        ("TakeOff 1, take off, on the ground", &on_the_ground),
        ("Mission 2, line, in the air", &line),
        (
            "Return 2, line, in the air",
            &[(Return, Refusal::Already(Mode::Return))],
        ),
        ("Land 1, land, in the air", &[(Land, Refusal::Already(Mode::Land))]),
        ("Land 1, land, committed", &committed),
        ("Land 1, land, on the ground", &on_the_ground),
    ];
    let (mut asked, mut left_alone) = (Bench::ready(), Bench::ready());
    asked.commander.request(Arm).unwrap();
    left_alone.commander.request(Arm).unwrap();
    for (when, refused) in cases {
        loop {
            let output = asked.step();
            assert_eq!(output, left_alone.step());
            if in_words(&output.status) == when {
                break;
            }
            armed(&output.status);
        }
        for (request, refusal) in refused {
            assert_eq!(asked.commander.request(*request), Err(*refusal), "{when}: {request:?}");
        }
        assert_eq!(asked.commander.request(Arm), Err(Refusal::Armed));
        assert_eq!(asked.commander.load(demo_mission()), Err(Refusal::Armed));
    }
    let landed = asked.go_on(1.0);
    assert_eq!(landed, left_alone.go_on(1.0));
    disarmed(&landed.status);
}

#[test]
fn a_disarmed_vehicle_can_only_be_armed() {
    let mut bench = Bench::ready();
    for request in [
        Request::Disarm,
        Request::Hold,
        Request::Continue,
        Request::Return,
        Request::Land,
    ] {
        assert_eq!(bench.commander.request(request), Err(Refusal::Disarmed));
    }
    disarmed(&bench.step().status);
}

#[test]
fn on_the_ground_it_can_be_disarmed_before_and_after_the_flight() {
    for when in [
        "TakeOff 1, wait, on the ground",
        "TakeOff 1, take off, on the ground",
        "Land 1, land, on the ground",
    ] {
        let mut bench = Bench::ready();
        bench.commander.request(Request::Arm).unwrap();
        bench.go_on_until(|status| in_words(status) == when);
        bench.commander.request(Request::Disarm).unwrap();
        let output = bench.step();
        assert_eq!(output.actuators, Word("off"));
        // It aligns again.
        let disarmed = disarmed(&output.status);
        assert!(disarmed.ready.is_err());
        assert_eq!(disarmed.event, None);
    }
}

/// The autopilot looks at its command with every fifth sample, so this is what it makes of the newest one.
fn acts(bench: &mut Bench) -> Word {
    let steps: Vec<_> = (0..5).map(|_| bench.step().actuators).collect();
    steps[4]
}

/// A bench in the air that was asked to hold.
fn holding() -> Bench {
    let mut bench = Bench::ready();
    bench.commander.request(Request::Arm).unwrap();
    bench.go_on_until(|status| in_words(status) == "Mission 2, line, in the air");
    bench.commander.request(Request::Hold).unwrap();
    assert_eq!(acts(&mut bench), Word("stay"));
    bench
}

#[test]
fn whoever_steers_a_vehicle_that_holds_has_it_until_the_time_is_over() {
    let mut bench = holding();
    let until = after(bench.time, Micros(100_000));
    bench.commander.steer(Word("a little to the left"), until).unwrap();
    assert_eq!(acts(&mut bench), Word("a little to the left"));
    while after(bench.time, SAMPLE) < until {
        let output = bench.step();
        assert_eq!(output.actuators, Word("a little to the left"), "{:?}", bench.time);
        assert_eq!(in_words(&output.status), "Hold 2, loiter, in the air");
        assert!(armed(&output.status).held.is_some());
    }
    // Nobody has said any more, so it holds again, and the mission can still go on.
    assert_eq!(acts(&mut bench), Word("stay"));
    bench.commander.request(Request::Continue).unwrap();
    let output = bench.go_on(0.1);
    assert_eq!(in_words(&output.status), "Mission 2, line, in the air");
}

#[test]
fn the_newest_command_counts_and_a_request_ends_all_steering() {
    let mut bench = holding();
    let later = after(bench.time, Micros(10_000_000));
    bench.commander.steer(Word("left"), later).unwrap();
    assert_eq!(acts(&mut bench), Word("left"));
    bench.commander.steer(Word("right"), later).unwrap();
    assert_eq!(acts(&mut bench), Word("right"));
    // One whose time is over already is an end.
    bench.commander.steer(Word("left"), bench.time).unwrap();
    assert_eq!(acts(&mut bench), Word("stay"));
    bench.commander.steer(Word("left"), later).unwrap();
    bench.commander.request(Request::Land).unwrap();
    assert_eq!(acts(&mut bench), Word("land"));
}

/// Whoever wants the vehicle to stand must not wait until the last command is too old.
#[test]
fn a_request_to_hold_ends_the_steering_at_once() {
    let mut bench = holding();
    let held = armed(&bench.step().status).held;
    assert_eq!(
        bench.commander.request(Request::Hold),
        Err(Refusal::Already(Mode::Hold)),
        "nobody steers"
    );
    let later = after(bench.time, Micros(10_000_000));
    bench.commander.steer(Word("left"), later).unwrap();
    assert_eq!(acts(&mut bench), Word("left"));
    bench.commander.request(Request::Hold).unwrap();
    assert_eq!(acts(&mut bench), Word("stay"));
    let output = bench.go_on(1.0);
    assert_eq!(output.actuators, Word("stay"));
    assert_eq!(in_words(&output.status), "Hold 2, loiter, in the air");
    // What it goes on with is still its mission, and not the hold.
    assert_eq!(armed(&output.status).held, held);
    // The commander doesn't know who steers, so the next command counts again.
    bench.commander.steer(Word("right"), later).unwrap();
    assert_eq!(acts(&mut bench), Word("right"));
    bench.commander.request(Request::Continue).unwrap();
    assert_eq!(in_words(&bench.go_on(0.1).status), "Mission 2, line, in the air");
}

/// Otherwise it would fail for so long that the actuators go off, in the air.
#[test]
fn a_command_that_the_vehicle_cannot_use_is_refused() {
    let mut bench = holding();
    let later = after(bench.time, Micros(10_000_000));
    bench.commander.steer(Word("left"), later).unwrap();
    assert_eq!(
        bench.commander.steer(NONSENSE, later),
        Err(Refusal::Fault(ControlFault::Setting("nonsense")))
    );
    // It goes on with the command before.
    let output = bench.go_on(1.0);
    assert_eq!(output.actuators, Word("left"));
    assert_eq!(armed(&output.status).failsafe, None);
}

/// A person has it until the last word of theirs is too old, as after the loss of a radio link.
#[test]
fn a_vehicle_is_flown_by_hand_until_nobody_says_how_any_more() {
    let mut bench = holding();
    let ahead = StickInput {
        ahead: Velocity::new::<velocity::meter_per_second>(1.0),
        ..StickInput::default()
    };
    let until = after(bench.time, Micros(100_000));
    bench.commander.fly_by_stick(StickInput::default(), until).unwrap();
    assert_eq!(acts(&mut bench), Word("by hand"));
    bench.commander.fly_by_stick(ahead, until).unwrap();
    assert_eq!(acts(&mut bench), Word("by hand, ahead"));
    while after(bench.time, SAMPLE) < until {
        let output = bench.step();
        assert_eq!(output.actuators, Word("by hand, ahead"), "{:?}", bench.time);
        assert_eq!(in_words(&output.status), "Hold 2, loiter, in the air");
    }
    assert_eq!(acts(&mut bench), Word("stay"));
    // Another way to steer takes over at once, and so does a request.
    let later = after(bench.time, Micros(10_000_000));
    bench.commander.fly_by_stick(ahead, later).unwrap();
    bench.commander.steer(Word("left"), later).unwrap();
    assert_eq!(acts(&mut bench), Word("left"));
    bench.commander.fly_by_stick(ahead, later).unwrap();
    assert_eq!(acts(&mut bench), Word("by hand, ahead"));
    bench.commander.request(Request::Continue).unwrap();
    assert_eq!(in_words(&bench.go_on(0.1).status), "Mission 2, line, in the air");
    assert_eq!(bench.commander.fly_by_stick(ahead, later), Err(Refusal::NothingHeld));
}

#[test]
fn a_stick_that_says_no_number_changes_nothing() {
    let mut bench = holding();
    let later = after(bench.time, Micros(10_000_000));
    bench.commander.fly_by_stick(StickInput::default(), later).unwrap();
    let broken = StickInput {
        ahead: Velocity::new::<velocity::meter_per_second>(f64::NAN),
        ..StickInput::default()
    };
    let refused = bench.commander.fly_by_stick(broken, later);
    assert!(
        matches!(refused, Err(Refusal::Fault(ControlFault::Setting(_)))),
        "{refused:?}"
    );
    assert_eq!(acts(&mut bench), Word("by hand"));
}

/// It holds where it was steered to, and not where it held at first.
#[test]
fn a_vehicle_holds_where_the_steering_ends() {
    let center = |status: &CommanderStatus| match armed(status).stage.manoeuvre {
        Manoeuvre::Loiter { center, .. } => center.north.get::<length::meter>(),
        other => panic!("{other:?}"),
    };
    let mut bench = holding();
    let first = center(&bench.step().status);
    bench
        .commander
        .steer(Word("ahead"), after(bench.time, Micros(500_000)))
        .unwrap();
    let north = bench.belief.get().north + 7.0;
    bench.belief.set(Belief {
        north,
        ..bench.belief.get()
    });
    let held = center(&bench.go_on(1.0).status);
    assert!((held - first - 7.0).abs() < 1e-6, "{first} m, and then {held} m");
}

#[test]
fn only_a_vehicle_that_holds_can_be_steered() {
    let mut bench = Bench::ready();
    let refused = |bench: &mut Bench| bench.commander.steer(Word("left"), Micros(u64::MAX)).unwrap_err();
    assert_eq!(refused(&mut bench), Refusal::Disarmed);
    bench.commander.request(Request::Arm).unwrap();
    for (when, refusal) in [
        ("TakeOff 1, wait, on the ground", Refusal::OnTheGround),
        ("Mission 2, line, in the air", Refusal::NothingHeld),
        ("Return 2, line, in the air", Refusal::NothingHeld),
        ("Land 1, land, committed", Refusal::Committed),
    ] {
        bench.go_on_until(|status| in_words(status) == when);
        assert_eq!(refused(&mut bench), refusal, "{when}");
        assert_ne!(bench.step().actuators, Word("left"));
    }
}

/// If the navigation state drops out past the steering deadline, the expired command must not run when it recovers.
#[test]
fn steering_expires_even_without_a_state() {
    let mut bench = holding();
    let start = bench.time;
    bench
        .commander
        .steer(Word("left"), after(start, Micros(80_000)))
        .unwrap();
    bench.without_imu = true;
    bench.go_on(0.12);
    bench.without_imu = false;
    let recovered = bench.step();
    assert_eq!(recovered.actuators, Word("stay"));
}
