//! A vehicle that navigates in a local frame, nowhere on the Earth.

use brant_mavlink::mavlink::MessageData as _;
use brant_mavlink::mavlink::dialects::common as is;
use brant_mavlink::mavlink::dialects::common::{
    EstimatorStatusFlags, MavCmd, MavMessage, MavMissionResult, MavResult, MavSysStatusSensor,
};
use brant_mavlink::{Settings, VehicleKind};
use brant_msgs::message::Mode;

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

/// The items of a ground station have latitudes and longitudes. The vehicle has no way to fly to those.
#[test]
fn it_takes_no_mission_and_is_not_armed_for_one() {
    const REASON: &str =
        "the vehicle is nowhere on the Earth, and only missions with latitudes and longitudes are supported";
    let mut peer = peer();
    peer.forget();
    peer.announce(4);
    let said = peer.at_the_ground();
    assert_eq!(answer_in(&said), Some(MavMissionResult::MAV_MISSION_DENIED));
    assert_eq!(texts_in(&said), [format!("Mission refused: {REASON}")]);

    peer.command(
        MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
        [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    );
    let said = peer.at_the_ground();
    let answer = said.iter().find_map(|message| match message {
        MavMessage::COMMAND_ACK(answer) => Some(answer.result),
        _ => None,
    });
    assert_eq!(answer, Some(MavResult::MAV_RESULT_DENIED));
    assert_eq!(texts_in(&said), [format!("Refused: {REASON}")]);
    assert_eq!(peer.at_the_vehicle(), []);

    peer.wait(1.0, &disarmed(None));
    let said = peer.at_the_ground();
    let health = said.iter().find_map(|message| match message {
        MavMessage::SYS_STATUS(status) => Some(status.onboard_control_sensors_health),
        _ => None,
    });
    let health = health.unwrap();
    assert!(health.contains(MavSysStatusSensor::MAV_SYS_STATUS_AHRS));
    assert!(!health.contains(MavSysStatusSensor::MAV_SYS_STATUS_PREARM_CHECK));
}
