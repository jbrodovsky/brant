//! A vehicle that navigates in a local frame, nowhere on the Earth.

use brant::mavlink::mavlink::MessageData as _;
use brant::mavlink::mavlink::dialects::common as is;
use brant::mavlink::mavlink::dialects::common::{
    EstimatorStatusFlags, MISSION_ITEM_INT_DATA, MavCmd, MavFrame, MavMessage, MavMissionResult, MavMissionType,
    MavResult,
};
use brant::mavlink::{Settings, VehicleKind};
use brant_msgs::ToVehicle;
use brant_msgs::message::{MissionItem, Mode, Request};

use crate::peer::{AHEAD, Peer, answer_in, armed, disarmed, texts_in};

/// 7.5 m north and 9.5 m west of the origin, and 1.25 m above it.
const HERE: [f32; 3] = [7.5, -9.5, -1.25];

/// Beside a vehicle that is ready to be armed.
fn peer() -> Peer {
    let mut peer = Peer::new(Settings {
        geoid_height_m: 48.0,
        ..Settings::new(VehicleKind::Multirotor)
    });
    peer.say(&disarmed(None));
    peer.say_local_place(HERE);
    peer
}

#[test]
fn its_position_is_local_and_no_place_on_the_earth_is_made_up() {
    let mut peer = peer();
    for status in [disarmed(None), armed(Mode::Mission, 2)] {
        peer.say(&status);
        peer.forget();
        peer.say_local_place(HERE);
        let said = peer.at_the_ground();
        let [
            MavMessage::LOCAL_POSITION_NED(position),
            MavMessage::ATTITUDE(_),
            MavMessage::VFR_HUD(instruments),
        ] = &said[..]
        else {
            panic!("{said:?}");
        };
        assert_eq!([position.x, position.y, position.z], HERE);
        assert_eq!([position.vx, position.vy, position.vz], [3.0, -4.0, -1.5]);
        assert_eq!(u64::from(position.time_boot_ms), (peer.now.0 + AHEAD) / 1_000);
        // It has no height above the sea.
        assert!(instruments.alt.is_nan());
        assert!((instruments.groundspeed - 5.0).abs() < 1e-6);

        peer.wait(2.0, &status);
        let said = peer.at_the_ground();
        assert!(!said.iter().any(|message| matches!(
            message,
            MavMessage::GLOBAL_POSITION_INT(_) | MavMessage::HOME_POSITION(_)
        )));
        let flags = said.iter().find_map(|message| match message {
            MavMessage::ESTIMATOR_STATUS(status) => Some(status.flags),
            _ => None,
        });
        let flags = flags.unwrap();
        assert!(flags.contains(EstimatorStatusFlags::ESTIMATOR_POS_HORIZ_REL));
        let absolute = EstimatorStatusFlags::ESTIMATOR_POS_HORIZ_ABS | EstimatorStatusFlags::ESTIMATOR_POS_VERT_ABS;
        assert!(!flags.intersects(absolute));
    }
}

#[test]
fn only_what_there_is_can_be_asked_for() {
    let mut peer = peer();
    let ask = |peer: &mut Peer, number: u32| {
        peer.forget();
        let number = u16::try_from(number).unwrap();
        peer.command(
            MavCmd::MAV_CMD_REQUEST_MESSAGE,
            [f32::from(number), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        );
        let said = peer.at_the_ground();
        let answer = said.iter().find_map(|message| match message {
            MavMessage::COMMAND_ACK(answer) => Some(answer.result),
            _ => None,
        });
        (answer.unwrap(), said.len())
    };
    let shown = (MavResult::MAV_RESULT_ACCEPTED, 2);
    let unsupported = (MavResult::MAV_RESULT_UNSUPPORTED, 1);
    assert_eq!(ask(&mut peer, is::LOCAL_POSITION_NED_DATA::ID), shown);
    assert_eq!(ask(&mut peer, is::GLOBAL_POSITION_INT_DATA::ID), unsupported);
    assert_eq!(ask(&mut peer, is::HOME_POSITION_DATA::ID), unsupported);
    let mut on_the_earth = Peer::beside_a_vehicle();
    assert_eq!(ask(&mut on_the_earth, is::GLOBAL_POSITION_INT_DATA::ID), shown);
    assert_eq!(ask(&mut on_the_earth, is::LOCAL_POSITION_NED_DATA::ID), unsupported);
}

/// An item at this place in the frame of the vehicle: north, east and down, in metres.
fn item(seq: u16, command: MavCmd, place: Option<[i32; 2]>, down: f32) -> MISSION_ITEM_INT_DATA {
    let [x, y] = place.map_or([i32::MAX; 2], |place| place.map(|metres| metres.saturating_mul(10_000)));
    MISSION_ITEM_INT_DATA {
        x,
        y,
        z: down,
        seq,
        command,
        target_system: 1,
        target_component: 1,
        frame: MavFrame::MAV_FRAME_LOCAL_NED,
        autocontinue: 1,
        mission_type: MavMissionType::MAV_MISSION_TYPE_MISSION,
        ..MISSION_ITEM_INT_DATA::default()
    }
}

/// Brings `items` to the vehicle, and returns what it gets.
fn converted(peer: &mut Peer, items: &[MISSION_ITEM_INT_DATA]) -> Vec<MissionItem> {
    peer.announce(items.len());
    for item in items {
        peer.send(&MavMessage::MISSION_ITEM_INT(item.clone()));
    }
    let converted = peer.vehicle_takes_the_mission();
    assert_eq!(
        answer_in(&peer.at_the_ground()),
        Some(MavMissionResult::MAV_MISSION_ACCEPTED)
    );
    converted
}

/// In MAVLink the places count from the origin of the frame, and for the vehicle from where it stands.
#[test]
fn it_flies_a_mission_in_its_own_frame() {
    let mut peer = peer();
    let items = [
        item(0, MavCmd::MAV_CMD_NAV_TAKEOFF, None, -3.25),
        // The origin is a place, too.
        item(1, MavCmd::MAV_CMD_NAV_WAYPOINT, Some([0, 0]), -3.25),
        item(2, MavCmd::MAV_CMD_NAV_WAYPOINT, Some([10, -4]), -2.25),
        item(3, MavCmd::MAV_CMD_NAV_LAND, None, 0.0),
    ];
    let waypoint = |north_m, east_m, height_m| MissionItem::Waypoint {
        north_m,
        east_m,
        height_m,
    };
    let expected = [
        MissionItem::TakeOff { height_m: 2.0 },
        waypoint(-7.5, 9.5, 2.0),
        waypoint(2.5, 5.5, 1.0),
        MissionItem::Land,
    ];
    assert_eq!(converted(&mut peer, &items), expected);
    peer.command(
        MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
        [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    );
    assert_eq!(peer.at_the_vehicle(), [ToVehicle::Request(Request::Arm)]);
}

#[test]
fn a_vehicle_that_is_carried_to_another_place_gets_its_mission_again() {
    let mut peer = peer();
    let items = [
        item(0, MavCmd::MAV_CMD_NAV_TAKEOFF, None, -3.25),
        item(1, MavCmd::MAV_CMD_NAV_WAYPOINT, Some([10, -4]), -3.25),
        item(2, MavCmd::MAV_CMD_NAV_LAND, None, 0.0),
    ];
    converted(&mut peer, &items);
    let [north, east, down] = HERE;
    // The numbers of a vehicle that stands still jump about a little.
    peer.say_local_place([north + 0.05, east, down]);
    assert_eq!(peer.at_the_vehicle(), []);
    peer.say_local_place([north + 0.5, east, down]);
    let again = peer.vehicle_takes_the_mission();
    assert_eq!(
        again[1],
        MissionItem::Waypoint {
            north_m: 2.0,
            east_m: 5.5,
            height_m: 2.0
        }
    );
}

#[test]
fn a_mission_on_the_earth_is_refused() {
    let mut peer = peer();
    peer.forget();
    peer.announce(1);
    let on_the_earth = MISSION_ITEM_INT_DATA {
        frame: MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT,
        ..item(0, MavCmd::MAV_CMD_NAV_TAKEOFF, None, 3.0)
    };
    peer.send(&MavMessage::MISSION_ITEM_INT(on_the_earth));
    let said = peer.at_the_ground();
    assert_eq!(answer_in(&said), Some(MavMissionResult::MAV_MISSION_UNSUPPORTED_FRAME));
    assert_eq!(
        texts_in(&said),
        ["Mission refused: item 1: the vehicle is nowhere on the Earth, and takes only places in LOCAL_NED"]
    );
}

/// The numbers of the last item of a mission that can't be flown.
fn refused(last: MISSION_ITEM_INT_DATA) -> Option<MavMissionResult> {
    let mut peer = peer();
    peer.forget();
    peer.announce(2);
    peer.send(&MavMessage::MISSION_ITEM_INT(item(
        0,
        MavCmd::MAV_CMD_NAV_TAKEOFF,
        None,
        -3.25,
    )));
    peer.send(&MavMessage::MISSION_ITEM_INT(last));
    answer_in(&peer.at_the_ground())
}

#[test]
fn a_landing_in_no_frame_is_one_right_here() {
    for nowhere in [0, i32::MAX] {
        let land = MISSION_ITEM_INT_DATA {
            x: nowhere,
            y: nowhere,
            frame: MavFrame::MAV_FRAME_MISSION,
            ..item(1, MavCmd::MAV_CMD_NAV_LAND, None, 0.0)
        };
        let take_off = item(0, MavCmd::MAV_CMD_NAV_TAKEOFF, None, -3.25);
        let expected = [MissionItem::TakeOff { height_m: 2.0 }, MissionItem::Land];
        assert_eq!(converted(&mut peer(), &[take_off, land]), expected);
    }
}

/// It is asked first in which frame a place is, and only then where.
#[test]
fn a_landing_on_the_earth_or_at_half_a_place_is_refused() {
    let land = || item(1, MavCmd::MAV_CMD_NAV_LAND, None, 0.0);
    let on_the_earth = MISSION_ITEM_INT_DATA {
        x: 473_977_420,
        y: 85_455_940,
        frame: MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT,
        ..land()
    };
    assert_eq!(
        refused(on_the_earth),
        Some(MavMissionResult::MAV_MISSION_UNSUPPORTED_FRAME)
    );
    for [x, y] in [[10_000, i32::MAX], [i32::MAX, 10_000]] {
        let half = MISSION_ITEM_INT_DATA { x, y, ..land() };
        assert_eq!(refused(half), Some(MavMissionResult::MAV_MISSION_INVALID_PARAM5_X));
    }
}
