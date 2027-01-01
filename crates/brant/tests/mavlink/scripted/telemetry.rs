use brant::mavlink::mavlink::dialects::common as is;
use brant::mavlink::mavlink::dialects::common::{
    COMMAND_LONG_DATA, MavAutopilot, MavCmd, MavLandedState, MavMessage, MavModeFlag, MavResult, MavStandardMode,
    MavState, MavSysStatusSensor, MavType, TIMESYNC_DATA,
};
use brant::mavlink::mavlink::{MAVLinkV1MessageRaw, MavHeader, MessageData as _};
use brant::mavlink::{OdometryOrigin, OdometrySettings, Origin, Settings, SettingsError, VehicleKind};
use brant_msgs::FromVehicle;
use brant_msgs::message::{
    Aid, CommanderStatus, Failsafe, Mode, NoisyImu, OutsideAid, OutsideStatus, OutsideTrouble, PositionSource, Status,
};

use crate::peer::{AHEAD, PLACE, Peer, armed, but, disarmed, solution};

fn heartbeats(messages: &[MavMessage]) -> Vec<&is::HEARTBEAT_DATA> {
    messages
        .iter()
        .filter_map(|message| match message {
            MavMessage::HEARTBEAT(heartbeat) => Some(heartbeat),
            _ => None,
        })
        .collect()
}

#[test]
fn the_vehicle_appears_with_its_mode_and_whether_it_is_armed() {
    for (vehicle, kind) in [
        (VehicleKind::Multirotor, MavType::MAV_TYPE_QUADROTOR),
        (VehicleKind::FixedWing, MavType::MAV_TYPE_FIXED_WING),
    ] {
        let mut peer = Peer::new(Settings::new(vehicle));
        peer.wait(3.0, &disarmed(None));
        let heard = peer.at_the_ground();
        let beats = heartbeats(&heard);
        assert!((3..=4).contains(&beats.len()), "{}", beats.len());
        for beat in beats {
            assert_eq!(
                (beat.mavtype, beat.autopilot),
                (kind, MavAutopilot::MAV_AUTOPILOT_GENERIC)
            );
            assert_eq!(beat.custom_mode, 0);
            assert!(!beat.base_mode.contains(MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED));
        }

        // A change is told at once.
        peer.say(&armed(Mode::Return, 3));
        let heard = peer.at_the_ground();
        let [beat] = heartbeats(&heard)[..] else {
            panic!("{heard:?}");
        };
        assert!(beat.base_mode.contains(MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED));
        assert_eq!((beat.custom_mode, beat.system_status), (4, MavState::MAV_STATE_ACTIVE));
        assert!(
            heard
                .iter()
                .any(|message| matches!(message, MavMessage::CURRENT_MODE(mode)
            if mode.standard_mode == MavStandardMode::MAV_STANDARD_MODE_SAFE_RECOVERY))
        );
    }
}

/// A ground station should show that the vehicle is lost, and not that of a minute ago.
#[test]
fn a_silent_vehicle_disappears() {
    let mut peer = Peer::new(Settings::new(VehicleKind::Multirotor));
    peer.wait_in_silence(5.0);
    assert_eq!(peer.at_the_ground(), []);
    peer.wait(2.0, &disarmed(None));
    peer.wait_in_silence(2.0);
    peer.forget();
    peer.wait_in_silence(5.0);
    assert_eq!(peer.at_the_ground(), []);
    peer.say(&disarmed(None));
    assert_eq!(heartbeats(&peer.at_the_ground()).len(), 1);
}

/// Also if the vehicle had it before anybody listened, and again for a ground station that connects later. But not with
/// every status.
#[test]
fn a_noisy_imu_is_a_warning() {
    let mut peer = Peer::new(Settings::new(VehicleKind::Multirotor));
    let noisy = NoisyImu {
        imu: 1,
        accel: 1.0,
        gyro: 4.0,
    };
    let mut status = disarmed(None);
    if let FromVehicle::Status(Status {
        commander: CommanderStatus::Disarmed(disarmed),
        ..
    }) = &mut status
    {
        disarmed.noisy_imu = Some(noisy);
    }
    peer.say(&status);
    peer.say(&status);
    let words = "IMU 1 is noisier than stated: the noise of its gyroscope is 4.0 times and that of its accelerometer 1.0 \
                 times the stated one";
    assert_eq!(peer.texts(), [words]);
    peer.forget();
    peer.wait(25.0, &status);
    assert_eq!(peer.texts(), [""; 0]);
    peer.wait(10.0, &status);
    assert_eq!(peer.texts(), [words]);
}

#[test]
fn position_attitude_and_speed_have_the_units_of_mavlink() {
    let settings = Settings {
        geoid_height_m: 48.0,
        ..Settings::new(VehicleKind::Multirotor)
    };
    let mut peer = Peer::new(settings);
    peer.say(&disarmed(None));
    peer.say_place(PLACE);
    peer.say(&armed(Mode::Mission, 2));
    peer.forget();
    peer.say_place((45.001, -10.002, 262.5));
    let heard = peer.at_the_ground();
    let [
        MavMessage::GLOBAL_POSITION_INT(position),
        MavMessage::ATTITUDE(attitude),
        MavMessage::VFR_HUD(instruments),
    ] = &heard[..]
    else {
        panic!("{heard:?}");
    };
    assert_eq!(position.time_boot_ms, 8_000);
    assert_eq!((position.lat, position.lon), (450_010_000, -100_020_000));
    assert_eq!((position.alt, position.relative_alt), (214_500, 12_500));
    assert_eq!(
        (position.vx, position.vy, position.vz, position.hdg),
        (300, -400, -150, 27_000)
    );
    let degrees = [attitude.roll, attitude.pitch, attitude.yaw].map(f32::to_degrees);
    for (angle, expected) in degrees.into_iter().zip([10.0, -5.0, -90.0]) {
        assert!((angle - expected).abs() < 1e-4, "{degrees:?}");
    }
    assert!((instruments.groundspeed - 5.0).abs() < 1e-5 && (instruments.climb - 1.5).abs() < 1e-5);
    assert!((instruments.alt - 214.5).abs() < 1e-3);
    assert_eq!(instruments.heading, 270);
    assert!(instruments.airspeed.is_nan(), "the vehicle doesn't say it");
}

#[test]
fn the_start_is_the_home_and_a_flight_keeps_it() {
    let mut peer = Peer::beside_a_flying_vehicle();
    peer.say_place((45.01, 10.0, 300.0));
    peer.forget();
    peer.wait(1.0, &armed(Mode::Mission, 2));
    let homes: Vec<_> = peer
        .at_the_ground()
        .into_iter()
        .filter_map(|message| match message {
            MavMessage::HOME_POSITION(home) => Some((home.latitude, home.longitude, home.altitude)),
            _ => None,
        })
        .collect();
    assert_eq!(homes, [(450_000_000, 100_000_000, 250_000)]);
}

#[test]
fn it_says_whether_the_vehicle_can_be_armed_and_is_on_the_ground() {
    let mut peer = Peer::beside_a_ready_vehicle();
    let prearm = MavSysStatusSensor::MAV_SYS_STATUS_PREARM_CHECK;
    let mut look = |status: &FromVehicle| {
        peer.say_place(PLACE);
        peer.forget();
        peer.wait(1.0, status);
        let heard = peer.at_the_ground();
        let health = heard.iter().find_map(|message| match message {
            MavMessage::SYS_STATUS(status) => Some(status.onboard_control_sensors_health.contains(prearm)),
            _ => None,
        });
        let landed = heard.iter().find_map(|message| match message {
            MavMessage::EXTENDED_SYS_STATE(state) => Some(state.landed_state),
            _ => None,
        });
        (health.unwrap(), landed.unwrap())
    };
    let ground = MavLandedState::MAV_LANDED_STATE_ON_GROUND;
    let no_mission = Some(brant_msgs::message::Obstacle::NoMission);
    assert_eq!(look(&disarmed(None)), (true, ground));
    assert_eq!(look(&disarmed(no_mission)), (false, ground));
    let waiting = but(armed(Mode::TakeOff, 1), |armed| armed.is_on_the_ground = true);
    assert_eq!(look(&waiting), (true, ground));
    assert_eq!(
        look(&armed(Mode::TakeOff, 1)).1,
        MavLandedState::MAV_LANDED_STATE_TAKEOFF
    );
    assert_eq!(look(&armed(Mode::Hold, 2)).1, MavLandedState::MAV_LANDED_STATE_IN_AIR);
    assert_eq!(look(&armed(Mode::Land, 1)).1, MavLandedState::MAV_LANDED_STATE_LANDING);
}

#[test]
fn a_failsafe_is_told_once() {
    let mut peer = Peer::beside_a_flying_vehicle();
    let crossed = but(armed(Mode::Return, 2), |armed| {
        armed.failsafe = Some(Failsafe::OutsideFence { fence: 1 });
    });
    peer.wait(3.0, &crossed);
    let heard = peer.at_the_ground();
    assert_eq!(heartbeats(&heard)[0].system_status, MavState::MAV_STATE_CRITICAL);
    peer.wait(1.0, &crossed);
    assert_eq!(peer.texts(), Vec::<String>::new());
    peer.say(&armed(Mode::Mission, 2));
    assert_eq!(peer.texts(), ["The failsafe is over"]);
    peer.say(&crossed);
    let texts = peer.texts();
    assert!(
        texts.len() == 1 && texts[0].starts_with("Failsafe: ") && texts[0].contains("fence"),
        "{texts:?}"
    );
}

/// Each change is said once.
#[test]
fn a_receiver_that_is_left_out_is_named() {
    let mut peer = Peer::beside_a_flying_vehicle();
    let status = |receivers_left_out_us| {
        FromVehicle::Outside(OutsideStatus {
            time_us: 0,
            position_source: None,
            gnss: None,
            aids: [None; 6],
            receivers_left_out_us,
        })
    };
    peer.say(&status([None; 3]));
    assert_eq!(peer.texts(), [""; 0]);
    for _ in 0..2 {
        peer.say(&status([None, Some(7), None]));
    }
    let warning = ["GNSS receiver 1 contradicts the others or failed, and is left out"];
    assert_eq!(peer.texts(), warning);
    // It was in use in between, but the status that said so got lost.
    for _ in 0..2 {
        peer.say(&status([None, Some(9), None]));
    }
    assert_eq!(peer.texts(), warning);
    peer.say(&status([None; 3]));
    assert_eq!(
        peer.texts(),
        ["GNSS receiver 1 agrees with the others again, and is in use"]
    );
}

#[test]
fn a_source_that_is_in_trouble_is_told_but_not_every_second() {
    let mut peer = Peer::beside_a_flying_vehicle();
    let status = |leader, trouble| {
        let mut aids = [None; 6];
        aids[0] = Some(OutsideAid {
            source: 197,
            aid: Aid::Position,
            is_in_reserve: false,
            used_at_us: None,
            trouble,
            since_us: 0,
        });
        FromVehicle::Outside(OutsideStatus {
            time_us: 0,
            position_source: leader,
            gnss: None,
            aids,
            receivers_left_out_us: [None; 3],
        })
    };
    let outside = Some(PositionSource::Outside(197));
    peer.say(&status(Some(PositionSource::Gnss), None));
    assert_eq!(peer.texts(), ["The position of source 197 is in use"]);
    peer.say(&status(outside, None));
    assert_eq!(peer.texts(), ["The position comes from source 197"]);
    peer.say(&status(None, Some(OutsideTrouble::Silent)));
    assert_eq!(
        peer.texts(),
        [
            "No source gives good positions",
            "The position of source 197 isn't used: nothing comes any more"
        ]
    );
    for _ in 0..50 {
        peer.say(&status(None, None));
        peer.say(&status(None, Some(OutsideTrouble::Silent)));
    }
    assert_eq!(peer.texts(), Vec::<String>::new());
}

#[test]
fn every_message_that_it_sends_can_be_asked_for() {
    let mut peer = Peer::beside_a_vehicle();
    for number in [
        is::AUTOPILOT_VERSION_DATA::ID,
        is::HEARTBEAT_DATA::ID,
        is::SYS_STATUS_DATA::ID,
        is::EXTENDED_SYS_STATE_DATA::ID,
        is::CURRENT_MODE_DATA::ID,
        is::MISSION_CURRENT_DATA::ID,
        is::HOME_POSITION_DATA::ID,
        is::ESTIMATOR_STATUS_DATA::ID,
        is::GLOBAL_POSITION_INT_DATA::ID,
        is::ATTITUDE_DATA::ID,
        is::VFR_HUD_DATA::ID,
    ] {
        use brant::mavlink::mavlink::Message as _;
        peer.command(
            MavCmd::MAV_CMD_REQUEST_MESSAGE,
            [number as f32, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        );
        let heard = peer.at_the_ground();
        let [message, MavMessage::COMMAND_ACK(ack)] = &heard[..] else {
            panic!("{heard:?}");
        };
        assert_eq!(
            (message.message_id(), ack.result),
            (number, MavResult::MAV_RESULT_ACCEPTED)
        );
    }

    // Before the vehicle has said where it is, there is no home.
    let mut peer = Peer::new(Settings::new(VehicleKind::Multirotor));
    peer.say(&disarmed(None));
    let numbers = [242.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
    let (_, result, _) = peer.command_and_hear(MavCmd::MAV_CMD_REQUEST_MESSAGE, numbers, Ok(()));
    assert_eq!(result, MavResult::MAV_RESULT_TEMPORARILY_REJECTED);
    let numbers = [30_000.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
    let (_, result, _) = peer.command_and_hear(MavCmd::MAV_CMD_REQUEST_MESSAGE, numbers, Ok(()));
    assert_eq!(result, MavResult::MAV_RESULT_UNSUPPORTED);
}

#[test]
fn the_modes_are_listed_one_by_one_or_all_at_once() {
    let mut peer = Peer::beside_a_vehicle();
    let mut ask = |index: f32| {
        let numbers = [435.0, index, 0.0, 0.0, 0.0, 0.0, 0.0];
        peer.command(MavCmd::MAV_CMD_REQUEST_MESSAGE, numbers);
        let heard = peer.at_the_ground();
        let modes = heard.iter().filter_map(|message| match message {
            MavMessage::AVAILABLE_MODES(mode) => {
                assert_eq!(mode.number_modes, 7);
                assert_eq!(mode.custom_mode + 1, u32::from(mode.mode_index));
                Some(mode.mode_name.to_str().unwrap().to_owned())
            }
            _ => None,
        });
        modes.collect::<Vec<_>>()
    };
    let names = ["Standby", "Take off", "Mission", "Hold", "Return", "Land", "Descend"];
    assert_eq!(ask(0.0), names);
    assert_eq!(ask(5.0), ["Return"]);
    assert_eq!(ask(8.0), Vec::<String>::new());
}

#[test]
fn the_time_is_that_of_the_vehicle() {
    let mut peer = Peer::beside_a_vehicle();
    peer.wait(2.0, &disarmed(None));
    peer.forget();
    let question = TIMESYNC_DATA {
        tc1: 0,
        ts1: 42,
        target_system: 0,
        target_component: 0,
    };
    peer.send(&MavMessage::TIMESYNC(question));
    let heard = peer.at_the_ground();
    let [MavMessage::TIMESYNC(answer)] = &heard[..] else {
        panic!("{heard:?}");
    };
    assert_eq!(answer.ts1, 42);
    let clock = i64::try_from((peer.now.0 + AHEAD) * 1_000).unwrap();
    assert_eq!(answer.tc1, clock);
    // An answer gets no answer.
    peer.send(&MavMessage::TIMESYNC(answer.clone()));
    assert_eq!(peer.at_the_ground(), []);
}

#[test]
fn mavlink_1_gets_an_answer_that_it_is_too_old() {
    let mut peer = Peer::beside_a_vehicle();
    let mut frame = MAVLinkV1MessageRaw::new();
    let heartbeat = MavMessage::HEARTBEAT(is::HEARTBEAT_DATA::default());
    frame.serialize_message(MavHeader::default(), &heartbeat);
    peer.send_bytes(frame.raw_bytes());
    peer.send_bytes(frame.raw_bytes());
    assert_eq!(peer.texts(), ["Brant speaks MAVLink 2, and hears MAVLink 1"]);
}

#[test]
fn damaged_bytes_do_nothing() {
    let mut frame = brant::mavlink::mavlink::MAVLinkV2MessageRaw::new();
    let command = COMMAND_LONG_DATA {
        param1: 0.0,
        command: MavCmd::MAV_CMD_DO_PAUSE_CONTINUE,
        target_system: 1,
        target_component: 1,
        ..COMMAND_LONG_DATA::default()
    };
    frame.serialize_message(MavHeader::default(), &MavMessage::COMMAND_LONG(command));
    let bytes = frame.raw_bytes().to_vec();
    for place in 0..bytes.len() {
        let mut peer = Peer::beside_a_flying_vehicle();
        let mut damaged = bytes.clone();
        damaged[place] ^= 0x10;
        peer.send_bytes(&damaged);
        assert_eq!(peer.at_the_vehicle(), [], "byte {place}");
    }
    // Garbage in front of a message doesn't hide it.
    let mut peer = Peer::beside_a_flying_vehicle();
    peer.send_bytes(&[&[0, 17, 99], &bytes[..]].concat());
    assert_eq!(peer.at_the_vehicle().len(), 1);
}

#[test]
fn settings_that_cannot_work_are_refused() {
    let good = Settings::new(VehicleKind::Multirotor);
    let nowhere = Origin {
        latitude_deg: 91.0,
        longitude_deg: 0.0,
        height_m: 0.0,
    };
    let refuse = |settings| brant::mavlink::Adapter::new(settings).unwrap_err();
    assert_eq!(refuse(Settings { system_id: 0, ..good }), SettingsError::SystemId);
    let geoid_height_m = f64::NAN;
    assert_eq!(refuse(Settings { geoid_height_m, ..good }), SettingsError::GeoidHeight);
    let loiter_radius_m = 0.0;
    assert_eq!(
        refuse(Settings {
            loiter_radius_m,
            ..good
        }),
        SettingsError::LoiterRadius
    );
    let odometry = Some(OdometrySettings::new(OdometryOrigin::Geodetic(nowhere)));
    let error = refuse(Settings { odometry, ..good });
    assert!(matches!(error, SettingsError::OdometryOrigin(_)), "{error}");
}

#[test]
fn a_heading_just_below_north_is_no_full_turn() {
    for heading_deg in [359.999, -1e-6] {
        let mut peer = Peer::beside_a_flying_vehicle();
        peer.say(&FromVehicle::Solution(brant_msgs::message::Solution {
            heading_deg,
            ..solution(PLACE)
        }));
        let headings: Vec<_> = peer
            .at_the_ground()
            .iter()
            .filter_map(|message| match message {
                MavMessage::GLOBAL_POSITION_INT(position) => Some(position.hdg),
                MavMessage::VFR_HUD(instruments) => Some(instruments.heading.unsigned_abs()),
                _ => None,
            })
            .collect();
        assert_eq!(headings, [0, 0]);
    }
}

/// What a ground station shows as ready, it has to be able to arm.
#[test]
fn it_is_ready_only_if_it_would_be_armed() {
    let is_ready = |peer: &mut Peer| {
        peer.forget();
        peer.say_place(PLACE);
        peer.wait(1.0, &disarmed(None));
        let heard = peer.at_the_ground();
        let health = heard.iter().find_map(|message| match message {
            MavMessage::SYS_STATUS(status) => Some(status.onboard_control_sensors_health),
            _ => None,
        });
        let shown = health
            .unwrap()
            .contains(MavSysStatusSensor::MAV_SYS_STATUS_PREARM_CHECK);
        peer.say_place(PLACE);
        peer.forget();
        peer.command(
            MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
            [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        );
        assert_eq!(!peer.at_the_vehicle().is_empty(), shown);
        shown
    };
    assert!(is_ready(&mut Peer::beside_a_ready_vehicle()));

    let mut peer = Peer::beside_a_ready_vehicle();
    peer.send(&MavMessage::MISSION_CLEAR_ALL(is::MISSION_CLEAR_ALL_DATA {
        target_system: 1,
        target_component: 1,
        ..is::MISSION_CLEAR_ALL_DATA::default()
    }));
    assert!(!is_ready(&mut peer));

    let mut peer = Peer::beside_a_ready_vehicle();
    peer.announce(4);
    assert!(!is_ready(&mut peer));
}
