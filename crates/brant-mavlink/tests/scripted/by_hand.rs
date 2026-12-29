//! A person flies the vehicle, with a joystick or a program.

use brant_mavlink::mavlink::dialects::common::{
    MANUAL_CONTROL_DATA, MavFrame, MavMessage, PositionTargetTypemask, SET_POSITION_TARGET_LOCAL_NED_DATA,
};
use brant_mavlink::{FullStick, Settings, SettingsError, VehicleKind};
use brant_msgs::ToVehicle;
use brant_msgs::message::{Mode, Stick};

use crate::peer::{PLACE, Peer, armed, disarmed};

/// One whose vehicle of this kind does this, with its nose to the west.
fn beside(kind: VehicleKind, mode: Mode) -> Peer {
    let mut peer = Peer::new(Settings::new(kind));
    peer.say_place(PLACE);
    peer.say(&armed(mode, 2));
    peer.forget();
    peer
}

/// The sticks at these places, from -1000 to 1000: forward, right, thrust, yaw. In the middle, the thrust is 500.
fn sticks([x, y, z, r]: [i16; 4]) -> MavMessage {
    MavMessage::MANUAL_CONTROL(MANUAL_CONTROL_DATA {
        x,
        y,
        z,
        r,
        target: 1,
        ..MANUAL_CONTROL_DATA::default()
    })
}

/// What the vehicle was told: ahead, right, up, and the turn rate.
fn told(peer: &mut Peer) -> Option<[f32; 4]> {
    match peer.at_the_vehicle()[..] {
        [] => None,
        [
            ToVehicle::Stick(Stick {
                ahead_m_s,
                right_m_s,
                up_m_s,
                turn_rate_rad_s,
            }),
        ] => Some([ahead_m_s, right_m_s, up_m_s, turn_rate_rad_s]),
        ref other => panic!("{other:?}"),
    }
}

#[test]
fn a_joystick_moves_each_kind_of_vehicle_as_that_can() {
    let full = FullStick::new;
    let (drone, plane, boat, rover) = (
        VehicleKind::Multirotor,
        VehicleKind::FixedWing,
        VehicleKind::Boat,
        VehicleKind::Rover,
    );
    let cases = [
        (drone, [1_000, 0, 500, 0], [full(drone).ahead_m_s, 0.0, 0.0, 0.0]),
        (drone, [0, -1_000, 500, 0], [0.0, -full(drone).sideways_m_s, 0.0, 0.0]),
        (
            drone,
            [0, 0, 1_000, 1_000],
            [0.0, 0.0, full(drone).up_m_s, full(drone).turn_rate_rad_s],
        ),
        (drone, [0, 0, 0, 0], [0.0, 0.0, -full(drone).up_m_s, 0.0]),
        // Pulled back, it climbs, and it turns by its bank. Its thrust is its own affair.
        (
            plane,
            [-1_000, 1_000, 1_000, 0],
            [0.0, 0.0, full(plane).up_m_s, full(plane).turn_rate_rad_s],
        ),
        (
            boat,
            [-1_000, 0, 0, -1_000],
            [-full(boat).ahead_m_s, 0.0, 0.0, -full(boat).turn_rate_rad_s],
        ),
        (
            rover,
            [1_000, 1_000, 0, 1_000],
            [full(rover).ahead_m_s, 0.0, 0.0, full(rover).turn_rate_rad_s],
        ),
    ];
    for (kind, places, expected) in cases {
        let mut peer = beside(kind, Mode::Hold);
        peer.send(&sticks(places));
        assert_eq!(told(&mut peer), Some(expected), "{kind:?} {places:?}");
    }
}

/// A boat would drift if it was told to stand still, and not to hold its place.
#[test]
fn a_vehicle_stops_when_the_sticks_are_let_go_and_then_holds_its_place() {
    let mut peer = beside(VehicleKind::Boat, Mode::Hold);
    let middle = sticks([20, -30, 500, 10]);
    peer.send(&middle);
    assert_eq!(told(&mut peer), None, "nobody has touched them yet");
    peer.send(&sticks([500, 0, 500, 0]));
    assert!(told(&mut peer).unwrap()[0] > 0.0);
    peer.wait(1.0, &armed(Mode::Hold, 2));
    peer.forget();
    peer.send(&middle);
    assert_eq!(told(&mut peer), Some([0.0; 4]));
    peer.wait(1.0, &armed(Mode::Hold, 2));
    peer.forget();
    peer.send(&middle);
    assert_eq!(told(&mut peer), None);
}

#[test]
fn a_vehicle_that_does_not_hold_is_left_alone() {
    let mut peer = beside(VehicleKind::Multirotor, Mode::Mission);
    let forward = sticks([1_000, 0, 500, 0]);
    peer.send(&forward);
    peer.send(&forward);
    assert_eq!(told(&mut peer), None);
    assert_eq!(peer.texts(), ["It can be flown by hand only in Hold"], "once");
    // On the ground, a joystick that nobody has centred is no reason to say anything.
    peer.say(&disarmed(None));
    peer.forget();
    peer.send(&forward);
    assert_eq!((told(&mut peer), peer.at_the_ground().len()), (None, 0));
}

#[test]
fn a_joystick_for_another_vehicle_does_nothing() {
    let mut peer = beside(VehicleKind::Multirotor, Mode::Hold);
    peer.send(&MavMessage::MANUAL_CONTROL(MANUAL_CONTROL_DATA {
        x: 1_000,
        target: 2,
        ..MANUAL_CONTROL_DATA::default()
    }));
    assert_eq!(told(&mut peer), None);
}

fn velocity(frame: MavFrame, left_out: u16) -> MavMessage {
    MavMessage::SET_POSITION_TARGET_LOCAL_NED(SET_POSITION_TARGET_LOCAL_NED_DATA {
        vx: 1.0,
        vy: 2.0,
        vz: 0.5,
        yaw_rate: 0.25,
        type_mask: PositionTargetTypemask::from_bits_retain(left_out),
        target_system: 1,
        target_component: 1,
        coordinate_frame: frame,
        ..SET_POSITION_TARGET_LOCAL_NED_DATA::default()
    })
}

/// All is left out but the velocity and the yaw rate, or but the velocity.
const VELOCITY_AND_YAW_RATE: u16 = 0b0101_1100_0111;
const VELOCITY: u16 = 0b1101_1100_0111;

#[test]
fn a_program_can_say_how_fast_to_go() {
    let mut peer = beside(VehicleKind::Multirotor, Mode::Hold);
    peer.send(&velocity(MavFrame::MAV_FRAME_BODY_FRD, VELOCITY_AND_YAW_RATE));
    assert_eq!(told(&mut peer), Some([1.0, 2.0, -0.5, 0.25]));
    peer.send(&velocity(MavFrame::MAV_FRAME_LOCAL_NED, VELOCITY));
    let [ahead, right, up, turn] = told(&mut peer).unwrap();
    // Its nose points to the west, so east is behind it, and north to its right.
    assert!(
        (ahead + 2.0).abs() < 1e-5 && (right - 1.0).abs() < 1e-5,
        "{ahead} {right}"
    );
    assert_eq!((up, turn), (-0.5, 0.0));
    assert_eq!(peer.texts(), [] as [String; 0]);
}

#[test]
fn a_program_that_wants_a_place_is_told_that_this_is_not_supported() {
    let cases = [
        velocity(MavFrame::MAV_FRAME_BODY_FRD, 0b1101_1111_1000),
        velocity(MavFrame::MAV_FRAME_BODY_FRD, 0),
        velocity(MavFrame::MAV_FRAME_LOCAL_FLU, VELOCITY),
    ];
    for message in cases {
        let mut peer = beside(VehicleKind::Multirotor, Mode::Hold);
        peer.send(&message);
        assert_eq!((told(&mut peer), peer.texts().len()), (None, 1), "{message:?}");
    }
}

#[test]
fn a_full_stick_that_is_no_number_is_refused() {
    let mut settings = Settings::new(VehicleKind::Rover);
    settings.full_stick.up_m_s = f32::NAN;
    assert_eq!(
        brant_mavlink::Adapter::new(settings).map(drop),
        Err(SettingsError::FullStick)
    );
}
