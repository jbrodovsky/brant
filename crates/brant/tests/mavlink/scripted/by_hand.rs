//! A person flies the vehicle, with a joystick or a program.

use brant::mavlink::mavlink::dialects::common::{
    MANUAL_CONTROL_DATA, MavFrame, MavMessage, PositionTargetTypemask, SET_POSITION_TARGET_LOCAL_NED_DATA,
};
use brant::mavlink::{FullStick, Settings, SettingsError, VehicleKind};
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
        peer.send(&sticks([0, 0, 500, 0]));
        peer.send(&sticks(places));
        assert_eq!(told(&mut peer), Some(expected), "{kind:?} {places:?}");
    }
}

#[test]
fn an_axis_that_the_sender_does_not_have_is_in_the_middle() {
    let none = i16::MAX;
    for kind in [
        VehicleKind::Multirotor,
        VehicleKind::FixedWing,
        VehicleKind::Boat,
        VehicleKind::Rover,
    ] {
        let mut peer = beside(kind, Mode::Hold);
        peer.send(&sticks([none; 4]));
        assert_eq!((told(&mut peer), peer.texts().len()), (None, 0), "{kind:?}");
    }
    let mut peer = beside(VehicleKind::Rover, Mode::Hold);
    peer.send(&sticks([1_000, none, none, none]));
    let ahead = FullStick::new(VehicleKind::Rover).ahead_m_s;
    assert_eq!(told(&mut peer), Some([ahead, 0.0, 0.0, 0.0]));
}

/// Many joysticks rest at zero, which is all the way down for this vehicle.
#[test]
fn a_throttle_counts_once_it_has_been_in_the_middle() {
    let mut peer = beside(VehicleKind::Multirotor, Mode::Hold);
    let down = -FullStick::new(VehicleKind::Multirotor).up_m_s;
    peer.send(&sticks([0; 4]));
    assert_eq!(told(&mut peer), None);
    assert_eq!(peer.texts(), ["Centre the throttle, at 500, to climb and sink"]);
    peer.send(&sticks([1_000, 0, 0, 0]));
    assert_eq!(told(&mut peer).unwrap()[2], 0.0);
    peer.send(&sticks([0, 0, 500, 0]));
    peer.forget();
    peer.send(&sticks([0; 4]));
    assert_eq!(told(&mut peer), Some([0.0, 0.0, down, 0.0]));
    peer.wait(30.0, &armed(Mode::Hold, 2));
    peer.forget();
    peer.send(&sticks([0, 0, -200, 0]));
    assert!(peer.texts()[0].contains("from 0 to 1000"), "{:?}", peer.texts());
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
fn a_velocity_that_is_no_number_is_refused() {
    let MavMessage::SET_POSITION_TARGET_LOCAL_NED(mut target) = velocity(MavFrame::MAV_FRAME_BODY_FRD, VELOCITY) else {
        panic!("another message")
    };
    // Nobody looks at what is left out.
    target.yaw_rate = f32::NAN;
    let mut peer = beside(VehicleKind::Multirotor, Mode::Hold);
    peer.send(&MavMessage::SET_POSITION_TARGET_LOCAL_NED(target.clone()));
    assert!(told(&mut peer).is_some());
    target.vy = f32::INFINITY;
    peer.send(&MavMessage::SET_POSITION_TARGET_LOCAL_NED(target));
    assert_eq!(told(&mut peer), None);
    assert!(peer.texts()[0].contains("isn't finite"), "{:?}", peer.texts());
}

/// It needs no heading for what is seen from its nose, and says at once what it can't do at all.
#[test]
fn before_there_is_a_solution_it_moves_along_its_nose() {
    let peer = || {
        let mut peer = Peer::new(Settings::new(VehicleKind::Multirotor));
        peer.say(&armed(Mode::Hold, 2));
        peer.forget();
        peer
    };
    let mut along = peer();
    along.send(&velocity(MavFrame::MAV_FRAME_BODY_FRD, VELOCITY));
    assert_eq!(told(&mut along), Some([1.0, 2.0, -0.5, 0.0]));
    let mut north = peer();
    north.send(&velocity(MavFrame::MAV_FRAME_LOCAL_NED, VELOCITY));
    assert_eq!((told(&mut north), north.texts().len()), (None, 0));
    let mut place = peer();
    place.send(&velocity(MavFrame::MAV_FRAME_LOCAL_NED, 0));
    assert_eq!((told(&mut place), place.texts().len()), (None, 1));
}

/// One complaint doesn't keep the other back.
#[test]
fn it_says_both_what_it_cannot_take_and_when_it_can_not_be_flown() {
    let mut peer = beside(VehicleKind::Multirotor, Mode::Mission);
    peer.send(&velocity(MavFrame::MAV_FRAME_LOCAL_NED, 0));
    peer.send(&velocity(MavFrame::MAV_FRAME_LOCAL_NED, VELOCITY));
    assert_eq!(peer.texts().len(), 2, "{:?}", peer.texts());
}

#[test]
fn a_full_stick_that_cannot_be_is_refused() {
    for number in [f32::NAN, f32::INFINITY, -1.0] {
        let mut settings = Settings::new(VehicleKind::Rover);
        settings.full_stick.up_m_s = number;
        assert_eq!(
            brant::mavlink::Adapter::new(settings).map(drop),
            Err(SettingsError::FullStick)
        );
    }
}
