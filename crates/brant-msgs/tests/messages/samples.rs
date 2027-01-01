//! Messages of every kind, with everything that can be in them.

use brant_msgs::message::{
    Aid, Armed, CommanderStatus, Disarmed, Doubt, Doubted, Doubts, Failsafe, Failure, Failures, Fault, GnssUse,
    HiddenMovement, Manoeuvre, Missing, MissionAnswer, MissionItem, MissionRefusal, Mode, NoisyImu, NotReady,
    NumberedItem, Obstacle, OutsideAid, OutsideFix, OutsideMeasurement, OutsideStatus, OutsideTrouble, Place,
    PositionSource, Refusal, Request, RequestAnswer, SensorProblem, Solution, Stage, Status, Stick,
};
use brant_msgs::{FromVehicle, Message, ToVehicle};

/// A time after an hour of flight.
const HOUR_US: u64 = 3_600_000_000;

/// All of its numbers have a fixed length.
const STICK: Message = Message::ToVehicle(ToVehicle::Stick(Stick {
    ahead_m_s: 1.5,
    right_m_s: -0.5,
    up_m_s: 0.25,
    turn_rate_rad_s: 0.1,
}));

/// The message of each kind that comes most often.
pub(crate) const USUAL: [(&str, Message); 10] = [
    ("Heartbeat", Message::ToVehicle(ToVehicle::Heartbeat)),
    ("Request", Message::ToVehicle(ToVehicle::Request(Request::Hold))),
    ("Mission item", item(waypoint(800.0))),
    ("Outside fix", outside(HOUR_US, POSITION)),
    ("Stick", STICK),
    ("Answer to a request", answer(Request::Hold, Ok(()))),
    ("Answer to a mission", mission_answer(Ok(()))),
    ("Status", armed(&FLYING)),
    ("Solution", solution(HOUR_US, 1.0)),
    (
        "Outside status",
        outside_status(
            [Some(IN_USE), None, None, None, None, None],
            [None, Some(HOUR_US), None],
        ),
    ),
];

/// The longest message of each kind, in the same order.
pub(crate) const LONGEST: [(&str, Message); 10] = [
    ("Heartbeat", Message::ToVehicle(ToVehicle::Heartbeat)),
    ("Request", Message::ToVehicle(ToVehicle::Request(Request::Land))),
    ("Mission item", item(waypoint(f64::MAX))),
    ("Outside fix", outside(u64::MAX, POSITION)),
    ("Stick", STICK),
    (
        "Answer to a request",
        answer(Request::Arm, Err(Refusal::NotReady(LONGEST_NOT_READY))),
    ),
    (
        "Answer to a mission",
        mission_answer(Err(MissionRefusal::NotNow(Refusal::NotReady(LONGEST_NOT_READY)))),
    ),
    ("Status", armed(&LONGEST_ARMED)),
    ("Solution", solution(u64::MAX, f32::MAX)),
    (
        "Outside status",
        outside_status([Some(LONGEST_AID); 6], [Some(u64::MAX); 3]),
    ),
];

const FLYING: Armed = Armed {
    stage: Stage {
        mode: Mode::Mission,
        item: 2,
        manoeuvre: Manoeuvre::Line,
    },
    held: None,
    failsafe: None,
    is_on_the_ground: false,
    is_committed: false,
    doubts: same_doubts(None),
    refused_leg: None,
    failures: same_failures(None),
};

const LONGEST_ARMED: Armed = Armed {
    stage: LONGEST_STAGE,
    held: Some(LONGEST_STAGE),
    failsafe: Some(Failsafe::CannotFollow(LONGEST_FAILURE)),
    is_on_the_ground: true,
    is_committed: false,
    doubts: LONGEST_DOUBTS,
    refused_leg: Some(LONGEST_FAILURE),
    failures: same_failures(Some(LONGEST_FAILURE)),
};

const LONGEST_STAGE: Stage = Stage {
    mode: Mode::Descend,
    item: u8::MAX,
    manoeuvre: Manoeuvre::Descend,
};

const LONGEST_FAILURE: Failure = Failure {
    since_us: u64::MAX,
    fault: Fault::AirspeedNotBelieved,
};

const LONGEST_DOUBTS: Doubts = same_doubts(Some(Doubted {
    since_us: u64::MAX,
    doubt: Doubt::NotMeasured { since_us: u64::MAX },
}));

const LONGEST_NOT_READY: NotReady = NotReady([Some(Obstacle::Alignment(MOVING)); 5]);

const MOVING: Missing = Missing::Moving {
    accel_spread_m_s2: f32::MIN,
    accel_offset_m_s2: f32::MAX,
    gyro_spread_deg_s: f32::INFINITY,
    gyro_mean_deg_s: f32::MIN_POSITIVE,
};

const fn waypoint(north_m: f64) -> MissionItem {
    MissionItem::Waypoint {
        north_m,
        east_m: 300.5,
        height_m: 100.0,
    }
}

const fn item(item: MissionItem) -> Message {
    Message::ToVehicle(ToVehicle::MissionItem(NumberedItem {
        mission: 0xfedc_ba98,
        count: 5,
        number: 2,
        item,
    }))
}

const fn answer(request: Request, result: Result<(), Refusal>) -> Message {
    Message::FromVehicle(FromVehicle::RequestAnswer(RequestAnswer { request, result }))
}

const fn mission_answer(result: Result<(), MissionRefusal>) -> Message {
    let mission = 0xfedc_ba98;
    Message::FromVehicle(FromVehicle::MissionAnswer(MissionAnswer { mission, result }))
}

const fn status(commander: &CommanderStatus) -> Message {
    Message::FromVehicle(FromVehicle::Status(Status {
        time_us: HOUR_US,
        commander: *commander,
    }))
}

const fn armed(armed: &Armed) -> Message {
    status(&CommanderStatus::Armed(*armed))
}

const NOISY_IMU: NoisyImu = NoisyImu {
    imu: 2,
    accel: 3.75,
    gyro: 4.25,
};

const fn disarmed(ready: Result<(), NotReady>, gave_up: Option<Doubts>) -> Message {
    status(&CommanderStatus::Disarmed(Disarmed {
        ready,
        starts_from: Some(PositionSource::Outside(u8::MAX)),
        noisy_imu: Some(NOISY_IMU),
        gave_up,
        failed: None,
    }))
}

const fn solution(time_us: u64, number: f32) -> Message {
    Message::FromVehicle(FromVehicle::Solution(Solution {
        time_us,
        place: Place::Geodetic {
            latitude_deg: 45.123_456_789,
            longitude_deg: -120.987_654_321,
            height_m: number,
        },
        velocity_ned_m_s: [number, -number, 0.0],
        roll_deg: 10.0,
        pitch_deg: -5.0,
        heading_deg: 179.5,
        position_sigma_ned_m: [number; 3],
        velocity_sigma_ned_m_s: [0.05; 3],
        attitude_sigma_ned_deg: [0.2, 0.2, number],
    }))
}

/// Where a vehicle is that is nowhere on the Earth.
const IN_A_ROOM: Message = Message::FromVehicle(FromVehicle::Solution(Solution {
    time_us: HOUR_US,
    place: Place::Local {
        position_ned_m: [7.5, 9.5, -1.25],
    },
    velocity_ned_m_s: [0.5, 0.0, 0.0],
    roll_deg: 0.0,
    pitch_deg: 0.0,
    heading_deg: 90.0,
    position_sigma_ned_m: [0.02; 3],
    velocity_sigma_ned_m_s: [0.05; 3],
    attitude_sigma_ned_deg: [0.2, 0.2, 1.0],
}));

const LOCAL_POSITION: OutsideMeasurement = OutsideMeasurement::LocalPosition {
    position_ned_m: [7.5, 9.5, -1.25],
    sigma_ned_m: [0.01, 0.01, 0.02],
};

const POSITION: OutsideMeasurement = OutsideMeasurement::Position {
    latitude_deg: 45.123_456_789,
    longitude_deg: -120.987_654_321,
    height_m: 250.5,
    sigma_ned_m: [3.0, 3.0, 5.0],
};

const VELOCITY: OutsideMeasurement = OutsideMeasurement::Velocity {
    velocity_ned_m_s: [3.0, -4.0, 0.5],
    sigma_ned_m_s: [0.2, 0.3, 0.4],
};

const HEADING: OutsideMeasurement = OutsideMeasurement::Heading {
    heading_deg: -123.5,
    sigma_deg: 0.5,
};

const fn outside(measured_at_us: u64, measured: OutsideMeasurement) -> Message {
    Message::ToVehicle(ToVehicle::Outside(OutsideFix {
        source: 3,
        measured_at_us,
        lever_arm_frd_m: [0.1, 0.0, -0.05],
        measured,
    }))
}

const IN_USE: OutsideAid = OutsideAid {
    source: 3,
    aid: Aid::Position,
    is_in_reserve: false,
    used_at_us: Some(HOUR_US),
    trouble: None,
    since_us: 1_234_567,
};

const LONGEST_AID: OutsideAid = OutsideAid {
    source: u8::MAX,
    aid: Aid::Velocity,
    is_in_reserve: true,
    used_at_us: Some(u64::MAX),
    trouble: Some(OutsideTrouble::Unused),
    since_us: u64::MAX,
};

const fn outside_status(aids: [Option<OutsideAid>; 6], receivers_left_out_us: [Option<u64>; 3]) -> Message {
    Message::FromVehicle(FromVehicle::Outside(OutsideStatus {
        time_us: HOUR_US,
        position_source: Some(PositionSource::Outside(u8::MAX)),
        gnss: Some(GnssUse::LeftOut),
        aids,
        receivers_left_out_us,
    }))
}

const TROUBLES: [OutsideTrouble; 9] = [
    OutsideTrouble::Silent,
    OutsideTrouble::FromTheFuture,
    OutsideTrouble::TooOld,
    OutsideTrouble::OutOfOrder,
    OutsideTrouble::Refused,
    OutsideTrouble::Rejected,
    OutsideTrouble::Unused,
    OutsideTrouble::LeftOut,
    OutsideTrouble::ContradictsImu,
];

const fn same_doubts(doubted: Option<Doubted>) -> Doubts {
    Doubts {
        position: doubted,
        height: doubted,
        velocity: doubted,
        tilt: doubted,
        heading: doubted,
    }
}

const fn same_failures(failure: Option<Failure>) -> Failures {
    Failures {
        event: failure,
        state: failure,
        path: failure,
        command: failure,
        attitude: failure,
        allocation: failure,
        airspeed: failure,
    }
}

pub(crate) const REQUESTS: [Request; 6] = [
    Request::Arm,
    Request::Disarm,
    Request::Hold,
    Request::Continue,
    Request::Return,
    Request::Land,
];

const MODES: [Mode; 6] = [
    Mode::TakeOff,
    Mode::Mission,
    Mode::Hold,
    Mode::Return,
    Mode::Land,
    Mode::Descend,
];

const MANOEUVRES: [Manoeuvre; 7] = [
    Manoeuvre::Wait,
    Manoeuvre::TakeOff,
    Manoeuvre::Line,
    Manoeuvre::Loiter,
    Manoeuvre::Climb,
    Manoeuvre::Land,
    Manoeuvre::Descend,
];

const FAULTS: [Fault; 7] = [
    Fault::Control,
    Fault::Guidance,
    Fault::Navigation,
    Fault::Path,
    Fault::Setting,
    Fault::AirspeedMissing,
    Fault::AirspeedNotBelieved,
];

const FAILSAFES: [Failsafe; 7] = [
    Failsafe::PartFails(LONGEST_FAILURE),
    Failsafe::NavigationLost,
    Failsafe::CannotFollow(LONGEST_FAILURE),
    Failsafe::LosesHeight,
    Failsafe::OutsideFence { fence: 8 },
    Failsafe::AboveCeiling,
    Failsafe::BelowFloor,
];

const DOUBTS: [Doubt; 4] = [
    Doubt::Stopped { since_us: HOUR_US },
    Doubt::Rejected,
    Doubt::NotMeasured { since_us: 0 },
    Doubt::TooUncertain,
];

const ITEMS: [MissionItem; 5] = [
    MissionItem::TakeOff { height_m: 60.0 },
    waypoint(-0.125),
    MissionItem::Loiter {
        duration_s: 60.0,
        radius_m: 120.0,
    },
    MissionItem::Return,
    MissionItem::Land,
];

const MOVEMENTS: [HiddenMovement; 5] = [
    HiddenMovement::Speed { speed_m_s: 1.5 },
    HiddenMovement::Tilt { tilt_deg: 0.7 },
    HiddenMovement::Distance { distance_m: 12.0 },
    HiddenMovement::FieldChange { change_ut: -3.5 },
    HiddenMovement::Turn { turn_deg: 4.5 },
];

const PROBLEMS: [SensorProblem; 5] = [
    SensorProblem::Silent,
    SensorProblem::HeardFor { heard_us: 3_000_000 },
    SensorProblem::Disagrees { distance_m: 40.0 },
    SensorProblem::DisagreesOnHeading { angle_deg: 25.0 },
    SensorProblem::DisagreesOnVelocity { speed_m_s: 3.0 },
];

/// Every reason that an alignment can give, and [`Missing::Other`] as the last one.
pub(crate) fn all_missing() -> Vec<Missing> {
    let mut all = vec![
        Missing::ImuData,
        MOVING,
        Missing::ImuSilent { since_us: HOUR_US },
        Missing::MagneticModel,
        Missing::FieldTooWeak { sigma_deg: 40.0 },
        Missing::MagBiasTooLarge { sigma_deg: 20.0 },
        Missing::Disturbed {
            horizontal_ut: 3.1,
            vertical_ut: -2.6,
        },
    ];
    let time = |after| Missing::Time {
        stood_us: 4_000_000,
        after,
    };
    all.push(time(None));
    all.extend(MOVEMENTS.map(|movement| time(Some(movement))));
    all.extend(MOVEMENTS.map(Missing::HiddenMovement));
    all.extend(PROBLEMS.map(Missing::Fixes));
    all.extend(PROBLEMS.map(|problem| Missing::Positions { source: 7, problem }));
    all.extend(PROBLEMS.map(Missing::BaroSamples));
    all.extend(PROBLEMS.map(Missing::MagSamples));
    all.extend(PROBLEMS.map(|problem| Missing::Headings { source: 7, problem }));
    all.push(Missing::HeadingTooUncertain {
        source: 7,
        sigma_deg: 35.0,
    });
    all.extend([true, false].map(|is_silent| Missing::Imu { imu: 2, is_silent }));
    all.push(Missing::TooNoisy { accel: 1.0, gyro: 7.5 });
    all.push(Missing::RestartUncertainty);
    all.push(Missing::Velocities);
    all.extend(PROBLEMS.map(Missing::Carrier));
    all.push(Missing::GyroTooCoarse { sigma_deg: 90.0 });
    all.push(Missing::NotTheEarthRate {
        horizontal_deg_h: 40.5,
        vertical_deg_h: -3.5,
    });
    all.push(Missing::HeadingHidden { sigma_deg: 104.0 });
    all.push(Missing::Other);
    all
}

const fn not_ready(obstacle: Obstacle) -> NotReady {
    NotReady([Some(obstacle), None, None, None, Some(Obstacle::NoMission)])
}

/// What a vehicle says that can't be armed because its alignment is `missing` something.
pub(crate) const fn unaligned(missing: Missing) -> Message {
    answer(
        Request::Arm,
        Err(Refusal::NotReady(not_ready(Obstacle::Alignment(missing)))),
    )
}

/// What a vehicle says when something goes wrong.
fn failsafes() -> Vec<Message> {
    let mut all = FAILSAFES
        .map(|failsafe| {
            armed(&Armed {
                failsafe: Some(failsafe),
                ..FLYING
            })
        })
        .to_vec();
    all.push(status(&CommanderStatus::Disarmed(Disarmed {
        ready: Err(not_ready(Obstacle::CrossesFence { item: 3, fence: 2 })),
        starts_from: Some(PositionSource::Gnss),
        noisy_imu: None,
        gave_up: None,
        failed: Some(LONGEST_FAILURE),
    })));
    for obstacle in [
        Obstacle::BelowFloor { item: 1 },
        Obstacle::AboveCeiling { item: 3 },
        Obstacle::ReturnsAboveCeiling,
        Obstacle::ReturnsAcrossFence { item: 3, fence: 2 },
    ] {
        all.push(status(&CommanderStatus::Disarmed(Disarmed {
            ready: Err(not_ready(obstacle)),
            starts_from: None,
            noisy_imu: None,
            gave_up: None,
            failed: None,
        })));
    }
    // At a pose that somebody has assigned.
    all.push(status(&CommanderStatus::Disarmed(Disarmed {
        ready: Err(not_ready(Obstacle::FencesInOtherFrame)),
        starts_from: None,
        noisy_imu: None,
        gave_up: None,
        failed: None,
    })));
    all.push(disarmed(Err(not_ready(Obstacle::StartInOtherFrame)), None));
    all.push(disarmed(Err(not_ready(Obstacle::StartUnknown)), None));
    let heading = Obstacle::HeadingTooUncertain {
        sigma_deg: 104.0,
        limit_deg: 30.0,
    };
    all.push(disarmed(Err(not_ready(heading)), None));
    all
}

/// A velocity, and a source in each trouble.
fn from_outside() -> Vec<Message> {
    let in_reserve = OutsideAid {
        is_in_reserve: true,
        used_at_us: None,
        ..IN_USE
    };
    let troubled = TROUBLES.map(|trouble| OutsideAid {
        trouble: Some(trouble),
        ..IN_USE
    });
    let aids = troubled.into_iter().chain([in_reserve]);
    let mut all: Vec<_> = aids
        .map(|aid| outside_status([None, Some(aid), None, None, None, None], [None; 3]))
        .collect();
    let uses = [GnssUse::InUse, GnssUse::InReserve, GnssUse::Doubted, GnssUse::LeftOut];
    let sources = [None, Some(PositionSource::Gnss), Some(PositionSource::Outside(3)), None];
    let without_aids = uses.into_iter().zip(sources).map(|(gnss, position_source)| {
        Message::FromVehicle(FromVehicle::Outside(OutsideStatus {
            time_us: HOUR_US,
            position_source,
            gnss: Some(gnss),
            aids: [None; 6],
            receivers_left_out_us: [None; 3],
        }))
    });
    all.extend(without_aids);
    all.push(outside(HOUR_US, VELOCITY));
    all.push(outside(HOUR_US, HEADING));
    all.push(outside(HOUR_US, LOCAL_POSITION));
    all
}

/// Every kind of message, with every variant of everything that can be in it.
pub(crate) fn all() -> Vec<Message> {
    let mut refusals = vec![
        Refusal::Disarmed,
        Refusal::Armed,
        Refusal::OnTheGround,
        Refusal::InTheAir,
        Refusal::Committed,
        Refusal::NothingHeld,
        Refusal::OutsideFence,
    ];
    refusals.extend(MODES.map(Refusal::Already));
    refusals.extend(FAULTS.map(Refusal::Fault));
    refusals.push(Refusal::NotReady(not_ready(Obstacle::NoMission)));

    let mut all: Vec<Message> = USUAL.iter().chain(&LONGEST).map(|(_, message)| *message).collect();
    all.extend(REQUESTS.map(|request| Message::ToVehicle(ToVehicle::Request(request))));
    all.extend(ITEMS.map(item));
    all.extend(
        refusals
            .into_iter()
            .map(|refusal| answer(Request::Continue, Err(refusal))),
    );
    all.push(mission_answer(Err(MissionRefusal::WrongChecksum)));
    all.push(mission_answer(Err(MissionRefusal::Invalid { item: None })));
    all.push(mission_answer(Err(MissionRefusal::Invalid { item: Some(32) })));
    all.push(disarmed(Ok(()), None));
    for missing in all_missing() {
        all.push(disarmed(Err(not_ready(Obstacle::Alignment(missing))), None));
    }
    for ((index, manoeuvre), mode) in MANOEUVRES.into_iter().enumerate().zip(MODES.into_iter().cycle()) {
        let stage = Stage {
            mode,
            item: 3,
            manoeuvre,
        };
        let failure = Some(Failure {
            since_us: 17,
            fault: FAULTS[index],
        });
        all.push(disarmed(
            Err(not_ready(Obstacle::CannotFly {
                stage,
                fault: FAULTS[index],
            })),
            None,
        ));
        all.push(armed(&Armed {
            stage,
            refused_leg: failure,
            ..FLYING
        }));
    }
    for doubt in DOUBTS {
        let since_us = 1_234_567;
        let doubts = same_doubts(Some(Doubted { since_us, doubt }));
        all.push(disarmed(Ok(()), Some(doubts)));
        all.push(armed(&Armed { doubts, ..FLYING }));
    }
    all.extend(failsafes());
    all.push(IN_A_ROOM);
    all.extend(from_outside());
    // One at a time, here and below, so that no two of the fields can change places.
    all.push(armed(&Armed {
        is_on_the_ground: true,
        ..FLYING
    }));
    all.push(armed(&Armed {
        is_committed: true,
        ..FLYING
    }));
    all.push(armed(&Armed {
        held: Some(LONGEST_STAGE),
        ..FLYING
    }));
    for index in 0..7 {
        let only = |wanted| (wanted == index).then_some(LONGEST_FAILURE);
        let failures = Failures {
            event: only(0),
            state: only(1),
            path: only(2),
            command: only(3),
            attitude: only(4),
            allocation: only(5),
            airspeed: only(6),
        };
        all.push(armed(&Armed { failures, ..FLYING }));
        let doubted = Doubted {
            since_us: 5,
            doubt: Doubt::Rejected,
        };
        let only = |wanted| (wanted == index).then_some(doubted);
        let doubts = Doubts {
            position: only(0),
            height: only(1),
            velocity: only(2),
            tilt: only(3),
            heading: only(4),
        };
        all.push(armed(&Armed { doubts, ..FLYING }));
    }
    all
}
