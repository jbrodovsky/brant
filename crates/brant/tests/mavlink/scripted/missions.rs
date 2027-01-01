use brant::mavlink::mavlink::dialects::common as is;
use brant::mavlink::mavlink::dialects::common::{
    MISSION_ITEM_INT_DATA, MISSION_REQUEST_INT_DATA, MavCmd, MavFrame, MavMessage, MavMissionResult, MavMissionType,
    MissionState,
};
use brant_msgs::FromVehicle;
use brant_msgs::message::{MissionAnswer, MissionItem, MissionRefusal, Mode, Obstacle, Refusal};

use crate::peer::{PLACE, Peer, answer_in, armed, disarmed, item, round_trip};

const ACCEPTED: MavMissionResult = MavMissionResult::MAV_MISSION_ACCEPTED;

/// Says where two missions differ by more than a few centimetres or are of other kinds.
fn assert_same(items: &[MissionItem], expected: &[MissionItem]) {
    assert_eq!(items.len(), expected.len(), "{items:?}");
    for (item, expected) in items.iter().zip(expected) {
        let numbers = |item: &MissionItem| match *item {
            MissionItem::TakeOff { height_m } => ("take-off", [height_m, 0.0, 0.0]),
            MissionItem::Waypoint {
                north_m,
                east_m,
                height_m,
            } => ("waypoint", [north_m, east_m, height_m]),
            MissionItem::Loiter { duration_s, radius_m } => ("loiter", [duration_s, radius_m, 0.0]),
            MissionItem::Return => ("return", [0.0; 3]),
            MissionItem::Land => ("land", [0.0; 3]),
        };
        let ((kind, given), (wanted, right)) = (numbers(item), numbers(expected));
        assert_eq!(kind, wanted, "{items:?}");
        for (given, right) in given.iter().zip(right) {
            assert!((given - right).abs() < 0.05, "{item:?} and not {expected:?}");
        }
    }
}

const fn waypoint(north_m: f64, east_m: f64, height_m: f64) -> MissionItem {
    MissionItem::Waypoint {
        north_m,
        east_m,
        height_m,
    }
}

/// What the vehicle gets for these items.
fn converted(items: &[MISSION_ITEM_INT_DATA]) -> Vec<MissionItem> {
    let mut peer = Peer::beside_a_vehicle();
    peer.announce(items.len());
    for item in items {
        peer.send(&MavMessage::MISSION_ITEM_INT(item.clone()));
    }
    let converted = peer.vehicle_takes_the_mission();
    let heard = peer.at_the_ground();
    assert_eq!(answer_in(&heard), Some(ACCEPTED), "{heard:?}");
    converted
}

#[test]
fn a_mission_goes_to_the_vehicle_and_can_be_read_back() {
    let sent = round_trip();
    let expected = [
        MissionItem::TakeOff { height_m: 20.0 },
        waypoint(100.0, 0.0, 25.0),
        MissionItem::Loiter {
            duration_s: 5.0,
            radius_m: 120.0,
        },
        waypoint(100.0, 80.0, 30.0),
        MissionItem::Return,
        MissionItem::Land,
    ];
    assert_same(&converted(&sent), &expected);

    let mut peer = Peer::beside_a_ready_vehicle();
    // Somebody else reads it.
    peer.id = (254, 1);
    peer.send(&MavMessage::MISSION_REQUEST_LIST(
        is::MISSION_REQUEST_LIST_DATA::default(),
    ));
    let heard = peer.at_the_ground();
    let [MavMessage::MISSION_COUNT(count)] = &heard[..] else {
        panic!("{heard:?}");
    };
    assert_eq!((count.count, count.target_system), (4, 254));
    for item in &sent {
        let request = MISSION_REQUEST_INT_DATA {
            seq: item.seq,
            ..MISSION_REQUEST_INT_DATA::default()
        };
        peer.send(&MavMessage::MISSION_REQUEST_INT(request));
        let heard = peer.at_the_ground();
        let [MavMessage::MISSION_ITEM_INT(read)] = &heard[..] else {
            panic!("{heard:?}");
        };
        let expected = MISSION_ITEM_INT_DATA {
            target_system: 254,
            ..item.clone()
        };
        // It has a NaN, so it isn't equal to itself.
        assert_eq!(format!("{read:?}"), format!("{expected:?}"));
    }
    let request = MISSION_REQUEST_INT_DATA {
        seq: 4,
        ..MISSION_REQUEST_INT_DATA::default()
    };
    peer.send(&MavMessage::MISSION_REQUEST_INT(request));
    let answer = answer_in(&peer.at_the_ground());
    assert_eq!(answer, Some(MavMissionResult::MAV_MISSION_INVALID_SEQUENCE));
}

#[test]
fn an_item_can_become_two() {
    // It takes off to a place, circles at another one, and lands at a third.
    let items = [
        item(0, MavCmd::MAV_CMD_NAV_TAKEOFF, [50.0, 0.0, 20.0]),
        MISSION_ITEM_INT_DATA {
            param1: 30.0,
            param3: 60.0,
            ..item(1, MavCmd::MAV_CMD_NAV_LOITER_TIME, [50.0, 90.0, 40.0])
        },
        MISSION_ITEM_INT_DATA {
            param1: 10.0,
            ..item(2, MavCmd::MAV_CMD_NAV_LOITER_TIME, [50.0, 90.0, 40.0])
        },
        item(3, MavCmd::MAV_CMD_NAV_LAND, [-70.0, 90.0, 0.0]),
    ];
    let expected = [
        MissionItem::TakeOff { height_m: 20.0 },
        waypoint(50.0, 0.0, 20.0),
        waypoint(50.0, 90.0, 40.0),
        MissionItem::Loiter {
            duration_s: 30.0,
            radius_m: 60.0,
        },
        MissionItem::Loiter {
            duration_s: 10.0,
            radius_m: 120.0,
        },
        waypoint(-70.0, 90.0, 40.0),
        MissionItem::Land,
    ];
    assert_same(&converted(&items), &expected);

    // A landing after a return is there already, and a take-off without a place goes straight up.
    let nowhere = |item: MISSION_ITEM_INT_DATA| MISSION_ITEM_INT_DATA {
        x: i32::MAX,
        y: i32::MAX,
        ..item
    };
    let items = [
        nowhere(item(0, MavCmd::MAV_CMD_NAV_TAKEOFF, [0.0, 0.0, 20.0])),
        item(1, MavCmd::MAV_CMD_NAV_WAYPOINT, [50.0, 0.0, 20.0]),
        nowhere(item(2, MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH, [0.0; 3])),
        item(3, MavCmd::MAV_CMD_NAV_LAND, [0.0; 3]),
    ];
    let expected = [
        MissionItem::TakeOff { height_m: 20.0 },
        waypoint(50.0, 0.0, 20.0),
        MissionItem::Return,
        MissionItem::Land,
    ];
    assert_same(&converted(&items), &expected);
}

/// What makes a round trip one that can't be flown.
type Change = fn(&mut Vec<MISSION_ITEM_INT_DATA>);

#[test]
fn what_cannot_be_flown_as_written_is_refused_with_the_item_and_the_reason() {
    let cases: [(Change, MavMissionResult, &str); 15] = [
        (
            |items| items[1].frame = MavFrame::MAV_FRAME_GLOBAL,
            MavMissionResult::MAV_MISSION_UNSUPPORTED_FRAME,
            "item 2: its height has to be above the start",
        ),
        (
            |items| items[1].frame = MavFrame::MAV_FRAME_GLOBAL_TERRAIN_ALT,
            MavMissionResult::MAV_MISSION_UNSUPPORTED_FRAME,
            "item 2: its height",
        ),
        (
            |items| items[2].command = MavCmd::MAV_CMD_NAV_SPLINE_WAYPOINT,
            MavMissionResult::MAV_MISSION_UNSUPPORTED,
            "item 3: Brant flies only",
        ),
        (
            |items| items[2].command = MavCmd::MAV_CMD_DO_CHANGE_SPEED,
            MavMissionResult::MAV_MISSION_UNSUPPORTED,
            "item 3: Brant flies only",
        ),
        (
            |items| items[1].param2 = 5.0,
            MavMissionResult::MAV_MISSION_INVALID_PARAM2,
            "item 2: Brant has its own acceptance radius",
        ),
        (
            |items| items[1].param3 = 5.0,
            MavMissionResult::MAV_MISSION_INVALID_PARAM3,
            "item 2: ",
        ),
        (
            |items| items[1].param4 = 90.0,
            MavMissionResult::MAV_MISSION_INVALID_PARAM4,
            "item 2: Brant chooses its heading itself",
        ),
        (
            |items| items[2].autocontinue = 0,
            MavMissionResult::MAV_MISSION_UNSUPPORTED,
            "item 3: Brant doesn't stop",
        ),
        (
            |items| (items[1].x, items[1].y) = (0, 0),
            MavMissionResult::MAV_MISSION_INVALID_PARAM5_X,
            "item 2: it has no place",
        ),
        (
            |items| items[1].y = 0,
            MavMissionResult::MAV_MISSION_INVALID_PARAM5_X,
            "item 2: it is more than 100 km",
        ),
        (
            |items| items[1].x = 910_000_000,
            MavMissionResult::MAV_MISSION_INVALID_PARAM5_X,
            "item 2: it has no place",
        ),
        (
            |items| (items[2].x, items[2].y) = (items[1].x, items[1].y),
            MavMissionResult::MAV_MISSION_INVALID,
            "item 3: it is less than 1 m from the place before",
        ),
        (
            |items| items[1].z = -3.0,
            MavMissionResult::MAV_MISSION_INVALID,
            "item 2: its height isn't above zero",
        ),
        (
            |items| items.truncate(3),
            MavMissionResult::MAV_MISSION_INVALID,
            "item 3: a mission ends with a landing",
        ),
        (
            |items| {
                items.remove(0);
                (0..).zip(items).for_each(|(seq, item)| item.seq = seq);
            },
            MavMissionResult::MAV_MISSION_INVALID,
            "item 1: a mission begins with a take-off",
        ),
    ];
    assert_refused(&cases);
}

/// Nothing is left out in silence.
#[test]
fn what_would_be_flown_otherwise_than_written_is_refused_too() {
    let cases: [(Change, MavMissionResult, &str); 4] = [
        (
            |items| {
                items[3] = item(3, MavCmd::MAV_CMD_NAV_LAND, [9.0, 9.0, 0.0]);
                items[3].frame = MavFrame::MAV_FRAME_LOCAL_NED;
            },
            MavMissionResult::MAV_MISSION_UNSUPPORTED_FRAME,
            "item 4: its height has to be above the start",
        ),
        (
            |items| items[2] = item(2, MavCmd::MAV_CMD_NAV_LOITER_TIME, [100.0, 0.0, 60.0]),
            MavMissionResult::MAV_MISSION_INVALID_PARAM7,
            "item 3: Brant can't climb or descend on the spot",
        ),
        (
            |items| {
                items[2] = item(2, MavCmd::MAV_CMD_NAV_LOITER_TIME, [0.0, 0.0, 60.0]);
                (items[2].x, items[2].y) = (i32::MAX, i32::MAX);
            },
            MavMissionResult::MAV_MISSION_INVALID_PARAM7,
            "item 3: Brant can't climb or descend on the spot",
        ),
        (
            |items| items[1].param1 = -5.0,
            MavMissionResult::MAV_MISSION_INVALID_PARAM1,
            "item 2: it can't hold for less than no time",
        ),
    ];
    assert_refused(&cases);
}

/// Changes a round trip, and expects a refusal with this result and reason.
fn assert_refused(cases: &[(Change, MavMissionResult, &str)]) {
    for (change, result, reason) in cases {
        let mut peer = Peer::beside_a_ready_vehicle();
        let mut items = round_trip();
        change(&mut items);
        assert_eq!(peer.plan(&items), *result, "{reason}");
        let texts = peer.texts();
        let expected = format!("Mission refused: {reason}");
        assert!(
            texts.len() == 1 && texts[0].starts_with(&expected),
            "{texts:?} and not {expected}"
        );
        // The one before is still there.
        peer.say(&disarmed(None));
        peer.say_place(PLACE);
        let arm = [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let (request, ..) = peer.command_and_hear(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, arm, Ok(()));
        assert!(request.is_some());
    }
}

#[test]
fn a_mission_that_is_too_long_is_refused() {
    let mut peer = Peer::beside_a_vehicle();
    peer.announce(33);
    assert_eq!(
        answer_in(&peer.at_the_ground()),
        Some(MavMissionResult::MAV_MISSION_NO_SPACE)
    );
    // There is room for 32, but each hold counts twice.
    let mut items = vec![item(0, MavCmd::MAV_CMD_NAV_TAKEOFF, [0.0, 0.0, 20.0])];
    for seq in 1..20 {
        items.push(MISSION_ITEM_INT_DATA {
            param1: 1.0,
            ..item(seq, MavCmd::MAV_CMD_NAV_WAYPOINT, [f64::from(seq) * 10.0, 0.0, 20.0])
        });
    }
    assert_eq!(peer.plan(&items), MavMissionResult::MAV_MISSION_NO_SPACE);
}

/// An item with a command that the dialect doesn't have.
fn unknown_item() -> Vec<u8> {
    let mut frame = brant::mavlink::mavlink::MAVLinkV2MessageRaw::new();
    let header = brant::mavlink::mavlink::MavHeader {
        system_id: 255,
        component_id: 190,
        sequence: 0,
    };
    frame.serialize_message(header, &MavMessage::MISSION_ITEM_INT(round_trip()[0].clone()));
    let mut bytes = frame.raw_bytes().to_vec();
    bytes[40..42].copy_from_slice(&64_000_u16.to_le_bytes());
    let end = bytes.len().saturating_sub(2);
    let extra = <MavMessage as brant::mavlink::mavlink::Message>::extra_crc(73);
    let checksum = brant::mavlink::mavlink::calculate_crc(&bytes[1..end], extra);
    bytes[end..].copy_from_slice(&checksum.to_le_bytes());
    bytes
}

#[test]
fn an_item_with_an_unknown_number_ends_the_transfer() {
    let mut peer = Peer::beside_a_vehicle();
    peer.announce(4);
    peer.forget();
    peer.send_bytes(&unknown_item());
    assert_eq!(
        answer_in(&peer.at_the_ground()),
        Some(MavMissionResult::MAV_MISSION_UNSUPPORTED)
    );
    peer.send(&MavMessage::MISSION_ITEM_INT(round_trip()[0].clone()));
    assert_eq!(peer.at_the_ground(), [], "nobody waits for it any more");
}

#[test]
fn nobody_else_can_end_a_transfer() {
    let mut peer = Peer::beside_a_vehicle();
    peer.id = (254, 1);
    peer.announce(4);
    // This one is from 255.
    peer.send_bytes(&unknown_item());
    peer.forget();
    for item in round_trip() {
        peer.send(&MavMessage::MISSION_ITEM_INT(item));
    }
    assert_eq!(peer.vehicle_takes_the_mission().len(), 6);
    assert_eq!(answer_in(&peer.at_the_ground()), Some(ACCEPTED));
}

#[test]
fn an_item_of_a_fence_is_none_of_the_mission() {
    let mut peer = Peer::beside_a_vehicle();
    peer.announce(4);
    peer.forget();
    let fence = MavMissionType::MAV_MISSION_TYPE_FENCE;
    peer.send(&MavMessage::MISSION_ITEM_INT(MISSION_ITEM_INT_DATA {
        mission_type: fence,
        ..round_trip()[0].clone()
    }));
    let heard = peer.at_the_ground();
    let [MavMessage::MISSION_ACK(ack)] = &heard[..] else {
        panic!("{heard:?}");
    };
    assert_eq!(
        (ack.mavtype, ack.mission_type),
        (MavMissionResult::MAV_MISSION_UNSUPPORTED, fence)
    );
    // The transfer still waits for the first item.
    peer.send(&MavMessage::MISSION_ITEM_INT(round_trip()[0].clone()));
    let heard = peer.at_the_ground();
    assert!(
        matches!(&heard[..], [MavMessage::MISSION_REQUEST_INT(request)] if request.seq == 1),
        "{heard:?}"
    );
}

#[test]
fn lost_messages_are_asked_for_again() {
    let mut peer = Peer::beside_a_vehicle();
    let ready = disarmed(Some(Obstacle::NoMission));
    let items = round_trip();
    peer.announce(items.len());
    let requests = |peer: &mut Peer| -> Vec<u16> {
        let heard = peer.at_the_ground();
        let requests = heard.iter().filter_map(|message| match message {
            MavMessage::MISSION_REQUEST_INT(request) => Some(request.seq),
            _ => None,
        });
        requests.collect()
    };
    assert_eq!(requests(&mut peer), [0]);
    peer.wait(1.0, &ready);
    assert_eq!(requests(&mut peer), [0]);
    peer.send(&MavMessage::MISSION_ITEM_INT(items[0].clone()));
    // Its answer to the second request comes too.
    peer.send(&MavMessage::MISSION_ITEM_INT(items[0].clone()));
    assert_eq!(requests(&mut peer), [1]);

    peer.wait(10.0, &ready);
    let heard = peer.at_the_ground();
    assert_eq!(
        answer_in(&heard),
        Some(MavMissionResult::MAV_MISSION_OPERATION_CANCELLED)
    );
    peer.send(&MavMessage::MISSION_ITEM_INT(items[1].clone()));
    assert_eq!(peer.at_the_ground(), []);

    // The vehicle doesn't answer.
    peer.say_place(PLACE);
    peer.announce(items.len());
    for item in &items {
        peer.send(&MavMessage::MISSION_ITEM_INT(item.clone()));
    }
    assert_eq!(peer.at_the_vehicle().len(), 6);
    peer.wait(1.0, &ready);
    assert_eq!(peer.at_the_vehicle().len(), 6);
    peer.wait(10.0, &ready);
    let heard = peer.at_the_ground();
    assert_eq!(answer_in(&heard), Some(MavMissionResult::MAV_MISSION_ERROR));
}

#[test]
fn it_says_no_when_the_vehicle_does() {
    let mut peer = Peer::beside_a_vehicle();
    for item in round_trip() {
        peer.announce(4);
        for before in &round_trip()[..usize::from(item.seq)] {
            peer.send(&MavMessage::MISSION_ITEM_INT(before.clone()));
        }
    }
    peer.send(&MavMessage::MISSION_ITEM_INT(round_trip()[3].clone()));
    let sent = peer.at_the_vehicle();
    let Some(brant_msgs::ToVehicle::MissionItem(first)) = sent.first() else {
        panic!("{sent:?}");
    };
    peer.forget();
    peer.say(&FromVehicle::MissionAnswer(MissionAnswer {
        mission: first.mission,
        result: Err(MissionRefusal::NotNow(Refusal::Armed)),
    }));
    let heard = peer.at_the_ground();
    assert_eq!(answer_in(&heard), Some(MavMissionResult::MAV_MISSION_ERROR));
}

#[test]
fn a_mission_needs_a_vehicle_that_stands_and_knows_where() {
    let mut peer = Peer::beside_a_flying_vehicle();
    assert_eq!(peer.plan(&round_trip()), MavMissionResult::MAV_MISSION_DENIED);
    peer.wait(1.0, &disarmed(None));
    assert_eq!(peer.plan(&round_trip()), MavMissionResult::MAV_MISSION_DENIED);
    peer.say_place(PLACE);
    assert_eq!(peer.plan(&round_trip()), ACCEPTED);
}

/// The vehicle counts from where it stands, so a mission that stays where it is has other numbers.
#[test]
fn a_vehicle_that_is_moved_gets_its_mission_again() {
    let mut peer = Peer::beside_a_ready_vehicle();
    // GNSS isn't better than this.
    peer.say_place((PLACE.0 + 5e-6, PLACE.1, PLACE.2));
    assert_eq!(peer.at_the_vehicle(), []);
    // 40 m to the north and 2 m up.
    let north = 40.0 / 111_131.8;
    peer.say_place((PLACE.0 + north, PLACE.1, PLACE.2 + 2.0));
    peer.forget_the_ground();
    let arm = [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
    peer.command(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, arm);
    assert_eq!(
        peer.texts(),
        ["Refused: the mission is still on its way to the vehicle"]
    );
    let items = peer.vehicle_takes_the_mission();
    let expected = [
        MissionItem::TakeOff { height_m: 20.0 },
        // The take-off names the old place, so it flies there first.
        waypoint(-40.0, 0.0, 20.0),
        waypoint(60.0, 0.0, 25.0),
        MissionItem::Loiter {
            duration_s: 5.0,
            radius_m: 120.0,
        },
        waypoint(60.0, 80.0, 30.0),
        MissionItem::Return,
        MissionItem::Land,
    ];
    assert_same(&items, &expected);
    // Nobody has asked, so nobody gets an answer.
    assert_eq!(peer.at_the_ground(), []);
    let (request, ..) = peer.command_and_hear(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, arm, Ok(()));
    assert!(request.is_some());
}

#[test]
fn a_vehicle_that_was_switched_off_gets_its_mission_again() {
    let mut peer = Peer::beside_a_ready_vehicle();
    peer.say(&disarmed(Some(Obstacle::NoMission)));
    assert_eq!(peer.vehicle_takes_the_mission().len(), 6);
    peer.say(&disarmed(None));
    assert_eq!(peer.at_the_vehicle(), []);
}

#[test]
fn the_ground_station_hears_how_far_the_mission_is_in_its_own_numbers() {
    let mut peer = Peer::beside_a_ready_vehicle();
    let states = |peer: &mut Peer| -> Vec<(u16, MissionState)> {
        let heard = peer.at_the_ground();
        let states = heard.iter().filter_map(|message| match message {
            MavMessage::MISSION_CURRENT(state) => {
                assert_eq!(state.total, 4);
                Some((state.seq, state.mission_state))
            }
            _ => None,
        });
        states.collect()
    };
    peer.wait(1.0, &disarmed(None));
    assert_eq!(states(&mut peer), [(0, MissionState::MISSION_STATE_NOT_STARTED)]);
    let active = MissionState::MISSION_STATE_ACTIVE;
    peer.say(&armed(Mode::TakeOff, 1));
    peer.say(&armed(Mode::Mission, 2));
    assert_eq!(states(&mut peer), [(1, active)]);
    // The hold is a part of the same item.
    peer.say(&armed(Mode::Mission, 3));
    assert_eq!(states(&mut peer), []);
    peer.say(&armed(Mode::Mission, 4));
    let heard = peer.at_the_ground();
    assert!(
        matches!(&heard[..], [
        MavMessage::MISSION_ITEM_REACHED(reached), MavMessage::MISSION_CURRENT(current)
    ] if (reached.seq, current.seq) == (1, 2)),
        "{heard:?}"
    );
    peer.wait(1.0, &armed(Mode::Hold, 4));
    assert_eq!(states(&mut peer), [(2, MissionState::MISSION_STATE_PAUSED)]);
    // It counts its own items backwards now.
    peer.wait(1.0, &armed(Mode::Return, 2));
    assert_eq!(states(&mut peer), [(2, active)]);
    peer.wait(1.0, &disarmed(None));
    assert_eq!(states(&mut peer), [(2, MissionState::MISSION_STATE_COMPLETE)]);
}

#[test]
fn a_mission_can_be_cleared_and_then_the_vehicle_is_not_armed() {
    let clear = |mission_type| {
        MavMessage::MISSION_CLEAR_ALL(is::MISSION_CLEAR_ALL_DATA {
            mission_type,
            target_system: 1,
            target_component: 1,
        })
    };
    let mission = MavMissionType::MAV_MISSION_TYPE_MISSION;
    let mut peer = Peer::beside_a_flying_vehicle();
    peer.send(&clear(mission));
    assert_eq!(
        answer_in(&peer.at_the_ground()),
        Some(MavMissionResult::MAV_MISSION_DENIED)
    );

    let mut peer = Peer::beside_a_ready_vehicle();
    peer.send(&clear(MavMissionType::MAV_MISSION_TYPE_FENCE));
    assert_eq!(
        answer_in(&peer.at_the_ground()),
        Some(MavMissionResult::MAV_MISSION_UNSUPPORTED)
    );
    peer.send(&clear(mission));
    assert_eq!(answer_in(&peer.at_the_ground()), Some(ACCEPTED));
    let arm = [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
    let (request, _, texts) = peer.command_and_hear(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, arm, Ok(()));
    assert_eq!((request, texts), (None, vec!["Refused: it has no mission".to_owned()]));
}

#[test]
fn fences_and_rally_points_are_unsupported() {
    let mut peer = Peer::beside_a_ready_vehicle();
    for mission_type in [
        MavMissionType::MAV_MISSION_TYPE_FENCE,
        MavMissionType::MAV_MISSION_TYPE_RALLY,
    ] {
        let count = is::MISSION_COUNT_DATA {
            count: 3,
            mission_type,
            ..is::MISSION_COUNT_DATA::default()
        };
        let list = is::MISSION_REQUEST_LIST_DATA {
            mission_type,
            ..is::MISSION_REQUEST_LIST_DATA::default()
        };
        for message in [MavMessage::MISSION_COUNT(count), MavMessage::MISSION_REQUEST_LIST(list)] {
            peer.send(&message);
            let heard = peer.at_the_ground();
            assert!(matches!(&heard[..], [MavMessage::MISSION_ACK(ack)]
                if ack.mavtype == MavMissionResult::MAV_MISSION_UNSUPPORTED && ack.mission_type == mission_type));
        }
    }
}
