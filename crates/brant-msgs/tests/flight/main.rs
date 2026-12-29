//! A mission goes over the line to a commander, which flies it. All that is known of the flight comes back over the
//! line. The vehicle is the one of the commander's own tests, which only pretends to fly.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

#[path = "../../../brant-flight/tests/commander/bench.rs"]
mod bench;
mod in_a_room;
#[path = "../../../brant-flight/tests/commander/stand_in.rs"]
mod stand_in;

use brant_flight::{Mission, Mode, NavigationFrame};
use brant_msgs::message::{
    Aid, CommanderStatus, Failsafe, Fault, GnssUse, Missing, MissionAnswer, MissionRefusal, NotReady, Obstacle,
    OutsideFix, OutsideMeasurement, OutsideStatus, OutsideTrouble, Place, PositionSource, Refusal, Request,
    RequestAnswer, Solution, Status,
};
use brant_msgs::{
    FromVehicle, LONGEST_FRAME, Message, Reader, Received, ToVehicle, VehicleEnd, mission_checksum, upload, write,
};
use strapdown::{Estimator, SensorEvent};

use crate::bench::{
    Bench, SAMPLE, after, armed, demo_mission, demo_mission_with_radius, disarmed, in_words, is_disarmed,
};

/// Both ends, with a commander at one of them. Bytes are all that goes from one to the other.
struct Line {
    bench: Bench,
    vehicle: VehicleEnd,
    linux: Reader,
    /// What has come from outside, for the vehicle's next step.
    outside: Vec<SensorEvent>,
}

impl Line {
    fn new(bench: Bench) -> Self {
        Self {
            bench,
            vehicle: VehicleEnd::new(),
            linux: Reader::new(),
            outside: Vec::new(),
        }
    }

    /// Linux sends `message`, and gets this answer.
    fn send(&mut self, message: ToVehicle) -> Option<FromVehicle> {
        let mut buffer = [0; LONGEST_FRAME];
        let bytes = write(&Message::ToVehicle(message), &mut buffer).unwrap();
        let mut answers = Vec::new();
        for byte in bytes {
            answers.extend(
                self.vehicle
                    .receive(*byte, self.bench.time, &mut self.bench.commander)
                    .unwrap(),
            );
        }
        assert!(answers.len() < 2, "{answers:?}");
        match answers.pop()? {
            Received::Answer(answer) => Some(self.bring_back(&answer)),
            Received::Outside(event) => {
                self.outside.push(event);
                None
            }
        }
    }

    /// The vehicle sends `message`, and Linux reads this.
    fn bring_back(&mut self, message: &FromVehicle) -> FromVehicle {
        let mut buffer = [0; LONGEST_FRAME];
        let bytes = write(&Message::FromVehicle(*message), &mut buffer).unwrap();
        let received: Vec<_> = bytes.iter().filter_map(|byte| self.linux.push(*byte)).collect();
        match received[..] {
            [Ok(Message::FromVehicle(message))] => message,
            _ => panic!("{received:?}"),
        }
    }

    fn ask(&mut self, request: Request) -> Option<FromVehicle> {
        self.send(ToVehicle::Request(request))
    }

    /// Sends all items of `mission`, and returns what is said to them.
    fn load(&mut self, mission: &Mission) -> Vec<FromVehicle> {
        upload(mission).filter_map(|item| self.send(item)).collect()
    }

    /// One step of the vehicle, and what Linux hears of it.
    fn step(&mut self) -> Status {
        let next = after(self.bench.time, SAMPLE);
        for event in self.outside.drain(..) {
            let age = next.since(event.measured_at).unwrap();
            self.bench.late.push((event.sample, age));
        }
        let status = self.bench.step().status;
        let sent = Status::new(self.bench.time, &status);
        let FromVehicle::Status(received) = self.bring_back(&FromVehicle::Status(sent)) else {
            panic!("another message");
        };
        assert_eq!(received, sent);
        assert_eq!(received.time_us, self.bench.time.0);
        assert_eq!(words_of(&received), in_words(&status));
        if is_disarmed(&status) {
            let CommanderStatus::Disarmed(received) = received.commander else {
                panic!("{received:?}");
            };
            assert_eq!(received.ready.is_ok(), disarmed(&status).ready.is_ok());
        }
        received
    }
}

const fn answer(request: Request, result: Result<(), Refusal>) -> FromVehicle {
    FromVehicle::RequestAnswer(RequestAnswer { request, result })
}

/// The one answer to all items of `mission`.
fn answer_to(mission: &Mission, result: Result<(), MissionRefusal>) -> [FromVehicle; 1] {
    [FromVehicle::MissionAnswer(MissionAnswer {
        mission: mission_checksum(mission),
        result,
    })]
}

/// What Linux makes of a status, in the words of the commander's tests.
fn words_of(status: &Status) -> String {
    let CommanderStatus::Armed(armed) = status.commander else {
        return "disarmed".to_string();
    };
    let manoeuvre = match armed.stage.manoeuvre {
        brant_msgs::message::Manoeuvre::TakeOff => "take off".to_string(),
        other => format!("{other:?}").to_lowercase(),
    };
    let whereabouts = match (armed.is_on_the_ground, armed.is_committed) {
        (true, _) => "on the ground",
        (false, true) => "committed",
        (false, false) => "in the air",
    };
    format!(
        "{:?} {}, {manoeuvre}, {whereabouts}",
        armed.stage.mode, armed.stage.item
    )
}

/// Linux says nothing more after it has had the vehicle armed, not even that it is there. The vehicle finishes its mission.
#[test]
fn the_demo_mission_is_loaded_and_flown_over_the_line() {
    let mut line = Line::new(Bench::new());
    let not_yet = line.ask(Request::Arm);
    let Some(FromVehicle::RequestAnswer(RequestAnswer {
        result: Err(Refusal::NotReady(reasons)),
        ..
    })) = not_yet
    else {
        panic!("{not_yet:?}");
    };
    assert!(reasons.reasons().any(|reason| *reason == Obstacle::NoMission));
    assert!(
        reasons
            .reasons()
            .any(|reason| matches!(reason, Obstacle::Alignment(Missing::ImuData)))
    );

    assert_eq!(line.load(&demo_mission()), answer_to(&demo_mission(), Ok(())));
    line.bench.get_ready();
    assert_eq!(line.ask(Request::Arm), Some(answer(Request::Arm, Ok(()))));
    let armed_at = line.bench.time;

    let mut said: Vec<String> = Vec::new();
    loop {
        let words = words_of(&line.step());
        if said.last() != Some(&words) {
            said.push(words);
        }
        if said.last().unwrap() == "disarmed" {
            break;
        }
    }
    let expected = [
        "TakeOff 1, wait, on the ground",
        "TakeOff 1, take off, on the ground",
        "TakeOff 1, take off, in the air",
        "Mission 2, line, in the air",
        "Mission 3, loiter, in the air",
        "Return 2, line, in the air",
        "Land 1, land, in the air",
        "Land 1, land, committed",
        "Land 1, land, on the ground",
        "disarmed",
    ];
    assert_eq!(said, expected);
    assert_eq!(line.vehicle.last_heard(), Some(armed_at));
}

#[test]
fn a_flight_can_be_held_and_turned_back_over_the_line() {
    let mut line = Line::new(Bench::ready());
    assert_eq!(line.ask(Request::Arm), Some(answer(Request::Arm, Ok(()))));
    line.bench
        .go_on_until(|status| armed(status).stage.mode == Mode::Mission);

    let sent = Solution::new(
        &line.bench.commander.estimator().unwrap().solution(),
        NavigationFrame::Geodetic,
    )
    .unwrap();
    assert_eq!(
        line.bring_back(&FromVehicle::Solution(sent)),
        FromVehicle::Solution(sent)
    );

    // Another mission has to wait until it is on the ground.
    let other = demo_mission_with_radius(150.0);
    let refused = Err(MissionRefusal::NotNow(Refusal::Armed));
    assert_eq!(line.load(&other), answer_to(&other, refused));

    assert_eq!(
        line.ask(Request::Continue),
        Some(answer(Request::Continue, Err(Refusal::NothingHeld)))
    );
    assert_eq!(line.ask(Request::Hold), Some(answer(Request::Hold, Ok(()))));
    line.bench.go_on(5.0);
    assert_eq!(words_of(&line.step()), "Hold 2, loiter, in the air");
    assert_eq!(line.ask(Request::Return), Some(answer(Request::Return, Ok(()))));
    assert!(words_of(&line.step()).starts_with("Return"));
}

#[test]
fn a_failsafe_shows_in_the_status() {
    let mut line = Line::new(Bench::ready());
    assert_eq!(line.ask(Request::Arm), Some(answer(Request::Arm, Ok(()))));
    line.bench
        .go_on_until(|status| armed(status).stage.mode == Mode::Mission);
    assert_eq!(line.ask(Request::Hold), Some(answer(Request::Hold, Ok(()))));
    let mut belief = line.bench.belief.get();
    belief.sigma = 60.0;
    line.bench.belief.set(belief);
    line.bench
        .go_on_until(|status| armed(status).stage.mode == Mode::Descend);
    let CommanderStatus::Armed(received) = line.step().commander else {
        panic!("it is disarmed");
    };
    assert_eq!(received.failsafe, Some(Failsafe::NavigationLost));

    line.bench.without_imu = true;
    line.bench.go_on(0.2);
    let CommanderStatus::Disarmed(received) = line.step().commander else {
        panic!("it is armed");
    };
    assert_eq!(received.failed.unwrap().fault, Fault::Navigation);
}

/// `Ok` to a mission says that it is stored. The next status says that this vehicle can't fly it.
#[test]
fn a_mission_that_this_vehicle_cant_fly_shows_in_the_next_status() {
    let mut line = Line::new(Bench::ready());
    let too_tight = demo_mission_with_radius(50.0);
    assert_eq!(line.load(&too_tight), answer_to(&too_tight, Ok(())));
    let CommanderStatus::Disarmed(received) = line.step().commander else {
        panic!("it is armed");
    };
    let not_ready: NotReady = received.ready.unwrap_err();
    let [Obstacle::CannotFly { stage, fault }] = not_ready.reasons().collect::<Vec<_>>()[..] else {
        panic!("{not_ready}");
    };
    assert_eq!((stage.item, *fault), (3, Fault::Path));
    assert_eq!(
        line.ask(Request::Arm),
        Some(answer(Request::Arm, Err(Refusal::NotReady(not_ready))))
    );
}

#[test]
fn the_vehicle_knows_when_it_heard_from_linux() {
    let mut line = Line::new(Bench::new());
    assert_eq!(line.vehicle.last_heard(), None);
    line.bench.go_on(1.0);
    assert_eq!(line.send(ToVehicle::Heartbeat), None);
    let heard = line.bench.time;
    line.bench.go_on(1.0);
    assert_eq!(line.vehicle.last_heard(), Some(heard));

    // An echo of what the vehicle has sent says nothing about Linux, and a damaged frame neither.
    let echo = FromVehicle::RequestAnswer(RequestAnswer {
        request: Request::Arm,
        result: Ok(()),
    });
    let mut buffer = [0; LONGEST_FRAME];
    let bytes = write(&Message::FromVehicle(echo), &mut buffer).unwrap().to_vec();
    let (time, commander) = (line.bench.time, &mut line.bench.commander);
    for byte in &bytes {
        assert_eq!(line.vehicle.receive(*byte, time, commander), Ok(None));
    }
    let damaged = [1, 2, 0].map(|byte| line.vehicle.receive(byte, time, commander).is_err());
    assert_eq!(damaged, [false, false, true]);
    assert_eq!(line.vehicle.last_heard(), Some(heard));
}

/// The rest of an upload that stopped in the last flight doesn't matter for the next one.
#[test]
fn half_an_upload_changes_nothing() {
    let mut line = Line::new(Bench::ready());
    let other = demo_mission_with_radius(50.0);
    for item in upload(&other).take(4) {
        assert_eq!(line.send(item), None);
    }
    assert_eq!(line.ask(Request::Arm), Some(answer(Request::Arm, Ok(()))));
    let last = upload(&other).last().unwrap();
    let [refused] = answer_to(&other, Err(MissionRefusal::NotNow(Refusal::Armed)));
    assert_eq!(line.send(last), Some(refused));
}

/// Three sources: one says where the vehicle is, the second that it is far off, and the third is made for a room.
#[test]
fn positions_from_outside_go_to_the_autopilot_and_their_status_comes_back() {
    let mut line = Line::new(Bench::ready());
    assert_eq!(line.ask(Request::Arm), Some(answer(Request::Arm, Ok(()))));
    line.bench
        .go_on_until(|status| armed(status).stage.mode == Mode::Mission);
    let here = Solution::new(
        &line.bench.commander.estimator().unwrap().solution(),
        NavigationFrame::Geodetic,
    )
    .unwrap();
    let Place::Geodetic {
        latitude_deg,
        longitude_deg,
        height_m,
    } = here.place
    else {
        panic!("{here:?}");
    };
    for (source, north_deg) in [(1, 0.0), (2, 0.01)] {
        let fix = OutsideFix {
            source,
            measured_at_us: line.bench.time.0,
            lever_arm_frd_m: [0.0; 3],
            measured: OutsideMeasurement::Position {
                latitude_deg: latitude_deg + north_deg,
                longitude_deg,
                height_m,
                sigma_ned_m: [1.0; 3],
            },
        };
        assert_eq!(line.send(ToVehicle::Outside(fix)), None);
    }
    let in_a_room = OutsideFix {
        source: 3,
        measured_at_us: line.bench.time.0,
        lever_arm_frd_m: [0.0; 3],
        measured: OutsideMeasurement::LocalPosition {
            position_ned_m: [0.0; 3],
            sigma_ned_m: [1.0; 3],
        },
    };
    assert_eq!(line.send(ToVehicle::Outside(in_a_room)), None);
    line.step();
    let status = line.bench.step().status;
    let sent = OutsideStatus::new(line.bench.time, &armed(&status).autopilot);
    let FromVehicle::Outside(received) = line.bring_back(&FromVehicle::Outside(sent)) else {
        panic!("another message");
    };
    assert_eq!(received.position_source, Some(PositionSource::Gnss));
    assert_eq!(received.gnss, Some(GnssUse::InUse));
    let known: Vec<_> = received
        .aids
        .iter()
        .flatten()
        .map(|aid| (aid.source, aid.aid, aid.is_in_reserve, aid.trouble))
        .collect();
    let expected = [
        (1, Aid::Position, true, None),
        (2, Aid::Position, true, Some(OutsideTrouble::Rejected)),
        (3, Aid::Position, true, Some(OutsideTrouble::Refused)),
    ];
    assert_eq!(known, expected);
}
