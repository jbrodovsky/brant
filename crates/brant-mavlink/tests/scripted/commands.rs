use brant_mavlink::mavlink::dialects::common as is;
use brant_mavlink::mavlink::dialects::common::{COMMAND_INT_DATA, COMMAND_LONG_DATA, MavCmd, MavMessage, MavResult};
use brant_mavlink::mavlink::types::CharArray;
use brant_mavlink::mavlink::{MAVLinkV2MessageRaw, MavHeader, Message as _};
use brant_msgs::message::{Fault, Mode, Obstacle, Refusal, Request, RequestAnswer};
use brant_msgs::{FromVehicle, ToVehicle};

use crate::peer::{Peer, armed, disarmed};

const ACCEPTED: MavResult = MavResult::MAV_RESULT_ACCEPTED;
const DENIED: MavResult = MavResult::MAV_RESULT_DENIED;
const LATER: MavResult = MavResult::MAV_RESULT_TEMPORARILY_REJECTED;

fn numbers(first: f32, second: f32) -> [f32; 7] {
    [first, second, 0.0, 0.0, 0.0, 0.0, 0.0]
}

#[test]
fn a_command_becomes_a_request_and_its_answer_goes_back() {
    let own_mode = |number| numbers(1.0, number);
    let cases = [
        (MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, numbers(0.0, 0.0), Request::Disarm),
        (MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH, numbers(0.0, 0.0), Request::Return),
        (MavCmd::MAV_CMD_NAV_LAND, numbers(0.0, 0.0), Request::Land),
        (
            MavCmd::MAV_CMD_NAV_LAND,
            [0.0, 0.0, 0.0, 0.0, f32::NAN, f32::NAN, 0.0],
            Request::Land,
        ),
        (MavCmd::MAV_CMD_DO_PAUSE_CONTINUE, numbers(0.0, 0.0), Request::Hold),
        (MavCmd::MAV_CMD_DO_PAUSE_CONTINUE, numbers(1.0, 0.0), Request::Continue),
        (MavCmd::MAV_CMD_DO_SET_MODE, own_mode(3.0), Request::Hold),
        (MavCmd::MAV_CMD_DO_SET_MODE, own_mode(4.0), Request::Return),
        (MavCmd::MAV_CMD_DO_SET_MODE, own_mode(5.0), Request::Land),
        (MavCmd::MAV_CMD_DO_SET_STANDARD_MODE, numbers(5.0, 0.0), Request::Return),
        (MavCmd::MAV_CMD_DO_SET_STANDARD_MODE, numbers(7.0, 0.0), Request::Land),
    ];
    for (command, numbers, request) in cases {
        let mut peer = Peer::beside_a_flying_vehicle();
        let heard = peer.command_and_hear(command, numbers, Ok(()));
        assert_eq!(heard, (Some(request), ACCEPTED, vec![]), "{command:?} {numbers:?}");
        let refused = peer.command_and_hear(command, numbers, Err(Refusal::Committed));
        assert_eq!((refused.0, refused.1, refused.2.len()), (Some(request), LATER, 1));
        assert!(refused.2[0].starts_with("Refused: "), "{:?}", refused.2);
    }
}

#[test]
fn the_other_message_for_commands_works_too() {
    let mut peer = Peer::beside_a_flying_vehicle();
    let command = COMMAND_INT_DATA {
        command: MavCmd::MAV_CMD_NAV_LAND,
        target_system: 1,
        target_component: 1,
        x: i32::MAX,
        y: i32::MAX,
        ..COMMAND_INT_DATA::default()
    };
    peer.send(&MavMessage::COMMAND_INT(command.clone()));
    assert_eq!(peer.at_the_vehicle(), [ToVehicle::Request(Request::Land)]);
    let elsewhere = COMMAND_INT_DATA {
        x: 450_000_000,
        y: 100_000_000,
        ..command
    };
    let mut peer = Peer::beside_a_flying_vehicle();
    peer.send(&MavMessage::COMMAND_INT(elsewhere));
    assert_eq!(peer.at_the_vehicle(), []);
    assert_eq!(
        peer.texts(),
        ["Refused: It lands only where it is. Another place needs a mission"]
    );
}

#[test]
fn a_mission_goes_on_after_a_hold_and_starts_by_arming() {
    let start = MavCmd::MAV_CMD_MISSION_START;
    let mission_mode = (MavCmd::MAV_CMD_DO_SET_MODE, numbers(1.0, 2.0));
    for (command, numbers) in [(start, numbers(0.0, 0.0)), mission_mode] {
        let mut peer = Peer::beside_a_flying_vehicle();
        // It does that already.
        assert_eq!(
            peer.command_and_hear(command, numbers, Ok(())),
            (None, ACCEPTED, vec![])
        );
        peer.say(&armed(Mode::Hold, 2));
        let heard = peer.command_and_hear(command, numbers, Ok(()));
        assert_eq!(heard, (Some(Request::Continue), ACCEPTED, vec![]));
    }
    let mut peer = Peer::beside_a_ready_vehicle();
    let (request, result, texts) = peer.command_and_hear(start, numbers(0.0, 0.0), Ok(()));
    assert_eq!((request, result), (None, LATER));
    assert!(texts[0].contains("once it is armed"), "{texts:?}");
    let (request, result, _) = peer.command_and_hear(start, numbers(2.0, 0.0), Ok(()));
    assert_eq!((request, result), (None, DENIED));
}

#[test]
fn it_is_armed_only_for_the_mission_that_the_ground_station_shows() {
    let arm = MavCmd::MAV_CMD_COMPONENT_ARM_DISARM;
    let numbers = numbers(1.0, 0.0);
    let mut peer = Peer::beside_a_ready_vehicle();
    assert_eq!(
        peer.command_and_hear(arm, numbers, Ok(())),
        (Some(Request::Arm), ACCEPTED, vec![])
    );

    // The vehicle says that it is ready, for a mission that it has from somebody else.
    let mut peer = Peer::beside_a_vehicle();
    peer.say(&disarmed(None));
    let heard = peer.command_and_hear(arm, numbers, Ok(()));
    assert_eq!(heard, (None, LATER, vec!["Refused: it has no mission".to_owned()]));

    // It isn't ready, and says why.
    let mut peer = Peer::beside_a_ready_vehicle();
    let stage = brant_msgs::message::Stage {
        mode: Mode::Mission,
        item: 4,
        manoeuvre: brant_msgs::message::Manoeuvre::Line,
    };
    let fault = Fault::Path;
    peer.say(&disarmed(Some(Obstacle::CannotFly { stage, fault })));
    // The vehicle's item 4 is the third one of the ground station, because the second one has a hold.
    let problem = "item 3 of the mission can't be flown: there is no leg to follow, or one that the vehicle can't fly";
    assert_eq!(peer.texts(), [format!("Not ready: {problem}")]);
    let (request, result, texts) = peer.command_and_hear(arm, numbers, Ok(()));
    assert_eq!((request, result), (None, LATER));
    assert_eq!(texts, [format!("Refused: the vehicle isn't ready: {problem}")]);

    // Its fences are for another vehicle.
    let mut peer = Peer::beside_a_ready_vehicle();
    peer.say(&disarmed(Some(Obstacle::FencesInOtherFrame)));
    assert_eq!(peer.texts(), [format!("Not ready: {}", Obstacle::FencesInOtherFrame)]);

    // It doesn't know any more where it is.
    let mut peer = Peer::beside_a_ready_vehicle();
    peer.wait(1.0, &disarmed(None));
    let (request, result, texts) = peer.command_and_hear(arm, numbers, Ok(()));
    assert_eq!((request, result), (None, LATER));
    assert_eq!(texts, ["Refused: the vehicle doesn't know yet where it is"]);
}

#[test]
fn nothing_can_be_forced() {
    let mut peer = Peer::beside_a_flying_vehicle();
    for first in [0.0, 1.0] {
        let command = MavCmd::MAV_CMD_COMPONENT_ARM_DISARM;
        let (request, result, texts) = peer.command_and_hear(command, numbers(first, 21_196.0), Ok(()));
        assert_eq!((request, result), (None, DENIED));
        assert_eq!(texts, ["Refused: Arming and disarming can't be forced"]);
    }
}

/// Among these are all that would change where the vehicle has its position from, and what stops a vehicle in the air.
#[test]
fn every_other_command_is_unsupported() {
    let mut peer = Peer::beside_a_flying_vehicle();
    let taken = [
        MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
        MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH,
        MavCmd::MAV_CMD_NAV_LAND,
        MavCmd::MAV_CMD_DO_PAUSE_CONTINUE,
        MavCmd::MAV_CMD_MISSION_START,
        MavCmd::MAV_CMD_DO_SET_MODE,
        MavCmd::MAV_CMD_DO_SET_STANDARD_MODE,
        MavCmd::MAV_CMD_REQUEST_MESSAGE,
    ]
    .map(|command| command as u16);
    let mut frame = MAVLinkV2MessageRaw::new();
    // Also those that the dialect doesn't have.
    for number in (0..=u16::MAX).filter(|number| !taken.contains(number)) {
        let command = COMMAND_LONG_DATA {
            param1: 1.0,
            confirmation: 1,
            target_system: 1,
            target_component: 1,
            ..COMMAND_LONG_DATA::default()
        };
        let header = MavHeader {
            system_id: 255,
            component_id: 190,
            sequence: 0,
        };
        frame.serialize_message(header, &MavMessage::COMMAND_LONG(command));
        let bytes = with_number(frame.raw_bytes(), number);
        let answer = peer.answer_to(&bytes);
        assert_eq!(answer, (number, 3), "UNSUPPORTED is 3");
    }
    assert_eq!(peer.at_the_vehicle(), []);
}

/// Puts another command into the frame of a `COMMAND_LONG`.
fn with_number(frame: &[u8], number: u16) -> Vec<u8> {
    let mut bytes = frame.to_vec();
    bytes[38..40].copy_from_slice(&number.to_le_bytes());
    let end = bytes.len().saturating_sub(2);
    let extra = MavMessage::extra_crc(76);
    let checksum = brant_mavlink::mavlink::calculate_crc(&bytes[1..end], extra);
    bytes[end..].copy_from_slice(&checksum.to_le_bytes());
    bytes
}

impl Peer {
    /// The number and the result in the one answer to these bytes. The `mavlink` crate can't read all of them.
    fn answer_to(&mut self, bytes: &[u8]) -> (u16, u8) {
        let mut reader = brant_mavlink::Reader::new();
        let heard: Vec<_> = bytes.iter().filter_map(|byte| reader.push(*byte)).collect();
        let mut answers = Vec::new();
        for heard in heard {
            self.adapter.hear_ground(self.now, &heard, &mut |output| match output {
                brant_mavlink::Output::Ground(frame) => {
                    let frame = frame.as_bytes();
                    assert_eq!(frame[7], 77, "it is a COMMAND_ACK");
                    assert_eq!(frame[18..20], [255, 190]);
                    answers.push((u16::from_le_bytes([frame[10], frame[11]]), frame[12]));
                }
                brant_mavlink::Output::Vehicle(message) => panic!("{message:?}"),
            });
        }
        assert_eq!(answers.len(), 1, "{answers:?}");
        answers[0]
    }
}

#[test]
fn a_command_that_comes_twice_is_asked_once() {
    let mut peer = Peer::beside_a_flying_vehicle();
    peer.command(MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH, [0.0; 7]);
    peer.command(MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH, [0.0; 7]);
    assert_eq!(peer.at_the_vehicle(), [ToVehicle::Request(Request::Return)]);
    assert_eq!(peer.at_the_ground(), []);
    // Another one has to wait.
    peer.command(MavCmd::MAV_CMD_NAV_LAND, [0.0; 7]);
    assert_eq!(peer.at_the_vehicle(), []);
    assert_eq!(
        peer.texts(),
        ["Refused: the vehicle hasn't answered the command before"]
    );
    // The answer was lost, and the second try finds the vehicle on its way.
    peer.say(&FromVehicle::RequestAnswer(RequestAnswer {
        request: Request::Return,
        result: Err(Refusal::Already(Mode::Return)),
    }));
    let heard = peer.at_the_ground();
    assert!(
        matches!(&heard[..], [MavMessage::COMMAND_ACK(ack)] if ack.result == ACCEPTED),
        "{heard:?}"
    );
}

#[test]
fn a_vehicle_that_does_not_answer_has_not_done_it() {
    let mut peer = Peer::beside_a_flying_vehicle();
    peer.command(MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH, [0.0; 7]);
    peer.forget();
    peer.wait(1.5, &armed(Mode::Mission, 2));
    let heard = peer.at_the_ground();
    let results: Vec<_> = heard
        .iter()
        .filter_map(|message| match message {
            MavMessage::COMMAND_ACK(ack) => Some(ack.result),
            _ => None,
        })
        .collect();
    assert_eq!(results, [MavResult::MAV_RESULT_FAILED]);

    peer.wait_in_silence(3.0);
    let (request, result, texts) = peer.command_and_hear(MavCmd::MAV_CMD_NAV_LAND, [0.0; 7], Ok(()));
    assert_eq!(
        (request, result, texts),
        (None, LATER, vec!["Refused: the vehicle isn't heard".to_owned()])
    );
}

#[test]
fn what_is_for_somebody_else_is_left_to_them() {
    let mut peer = Peer::beside_a_flying_vehicle();
    for (target_system, target_component) in [(2, 1), (1, 154)] {
        let command = COMMAND_LONG_DATA {
            command: MavCmd::MAV_CMD_NAV_LAND,
            target_system,
            target_component,
            ..COMMAND_LONG_DATA::default()
        };
        peer.send(&MavMessage::COMMAND_LONG(command));
    }
    // A link that sends everything back.
    peer.id = (1, 1);
    peer.command(MavCmd::MAV_CMD_NAV_LAND, [0.0; 7]);
    assert_eq!((peer.at_the_vehicle(), peer.at_the_ground()), (vec![], vec![]));
}

/// These have no answer in MAVLink, so a person has to read it. They can come many times a second.
#[test]
fn a_wish_without_an_answer_gets_a_text_now_and_then() {
    let wishes = [
        MavMessage::MANUAL_CONTROL(is::MANUAL_CONTROL_DATA::default()),
        MavMessage::RC_CHANNELS_OVERRIDE(is::RC_CHANNELS_OVERRIDE_DATA::default()),
        MavMessage::SET_POSITION_TARGET_LOCAL_NED(is::SET_POSITION_TARGET_LOCAL_NED_DATA::default()),
        MavMessage::VISION_POSITION_ESTIMATE(is::VISION_POSITION_ESTIMATE_DATA::default()),
    ];
    let mut peer = Peer::beside_a_flying_vehicle();
    for _ in 0..100 {
        for wish in &wishes {
            peer.send(wish);
        }
    }
    let expected = wishes
        .each_ref()
        .map(|wish| format!("Brant doesn't take {}", wish.message_name()));
    assert_eq!(peer.texts(), expected);
    assert_eq!(peer.at_the_vehicle(), []);
    peer.wait(31.0, &armed(Mode::Mission, 2));
    peer.forget();
    peer.send(&wishes[0]);
    assert_eq!(peer.texts().len(), 1);
}

#[test]
fn a_parameter_that_does_not_exist_cannot_be_set() {
    let mut peer = Peer::beside_a_flying_vehicle();
    let name = CharArray::<16>::from("EKF2_GPS_CTRL");
    peer.send(&MavMessage::PARAM_SET(is::PARAM_SET_DATA {
        param_id: name,
        target_system: 1,
        target_component: 1,
        ..is::PARAM_SET_DATA::default()
    }));
    let heard = peer.at_the_ground();
    let [MavMessage::PARAM_ERROR(error)] = &heard[..] else {
        panic!("{heard:?}");
    };
    assert_eq!(error.param_id, name);
    assert_eq!(error.error, is::MavParamError::MAV_PARAM_ERROR_DOES_NOT_EXIST);
}

/// QGroundControl loads no mission for two minutes if it gets no parameters at all.
#[test]
fn the_list_of_parameters_has_one_which_nobody_can_set() {
    let mut peer = Peer::beside_a_flying_vehicle();
    peer.send(&MavMessage::PARAM_REQUEST_LIST(is::PARAM_REQUEST_LIST_DATA {
        target_system: 1,
        target_component: 1,
    }));
    let heard = peer.at_the_ground();
    let [MavMessage::PARAM_VALUE(value)] = &heard[..] else {
        panic!("{heard:?}");
    };
    assert_eq!((value.param_index, value.param_count), (0, 1));
    assert_eq!(value.param_id.to_str(), Ok("MAV_SYS_ID"));
    assert!((value.param_value - 1.0).abs() < f32::EPSILON);

    peer.forget();
    peer.send(&MavMessage::PARAM_SET(is::PARAM_SET_DATA {
        param_value: 2.0,
        target_system: 1,
        target_component: 1,
        param_id: "MAV_SYS_ID".into(),
        ..is::PARAM_SET_DATA::default()
    }));
    let heard = peer.at_the_ground();
    let [MavMessage::PARAM_ERROR(error)] = &heard[..] else {
        panic!("{heard:?}");
    };
    assert_eq!(error.error, is::MavParamError::MAV_PARAM_ERROR_READ_ONLY);
}

#[test]
fn a_parameter_with_another_index_does_not_exist() {
    let mut peer = Peer::beside_a_flying_vehicle();
    peer.send(&MavMessage::PARAM_REQUEST_READ(is::PARAM_REQUEST_READ_DATA {
        param_index: 1,
        target_system: 1,
        target_component: 1,
        param_id: "MAV_SYS_ID".into(),
    }));
    let heard = peer.at_the_ground();
    let [MavMessage::PARAM_ERROR(error)] = &heard[..] else {
        panic!("{heard:?}");
    };
    assert_eq!(error.error, is::MavParamError::MAV_PARAM_ERROR_DOES_NOT_EXIST);
}

/// Hold and continue are the same command with another number.
#[test]
fn another_wish_with_the_same_command_is_no_repetition() {
    let mut peer = Peer::beside_a_flying_vehicle();
    let pause = MavCmd::MAV_CMD_DO_PAUSE_CONTINUE;
    peer.command(pause, numbers(0.0, 0.0));
    peer.forget();
    peer.command(pause, numbers(1.0, 0.0));
    assert_eq!(peer.at_the_vehicle(), []);
    let heard = peer.at_the_ground();
    let Some(MavMessage::COMMAND_ACK(ack)) = heard.first() else {
        panic!("{heard:?}");
    };
    assert_eq!((ack.command, ack.result), (pause, LATER));
}
