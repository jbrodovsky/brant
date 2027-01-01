//! Programs that count from where they were started, such as visual odometry.

use brant::mavlink::mavlink::dialects::common::{MavFrame, ODOMETRY_DATA};
use brant::mavlink::{
    Adapter, Direction, OdometryErrors, OdometryOrigin, OdometrySensor, OdometrySettings, OdometryStart, Settings,
    SettingsError, VehicleKind,
};
use brant_msgs::FromVehicle;
use brant_msgs::message::{
    Aid, Mode, OutsideAid, OutsideFix, OutsideMeasurement, OutsideStatus, OutsideTrouble, Place, Solution,
};
use strapdown::nalgebra::{UnitQuaternion, Vector3};

use crate::odometry::all_sent;
use crate::peer::{AHEAD, PLACE, Peer, armed, disarmed, solution};

/// A camera 20 cm ahead of the vehicle's middle and 5 cm above it, which looks down by 30 degrees.
const CAMERA: OdometrySensor = OdometrySensor {
    position_frd_m: [0.2, 0.0, -0.05],
    x_axis: Direction::Right,
    z_axis: Direction::Ahead,
    turned_deg: [0.0, -30.0, 0.0],
};

/// The start of the vehicle, in a room.
const START: OdometryStart = OdometryStart {
    position_ned_m: [2.0, -3.0, -0.1],
    heading_deg: 70.0,
};

/// The vehicle as it truly is, in its own frame.
#[derive(Clone, Copy)]
struct Truth {
    place: Vector3<f64>,
    attitude: UnitQuaternion<f64>,
    velocity: Vector3<f64>,
}

impl Truth {
    /// At rest on the floor.
    fn at_the_start() -> Self {
        Self {
            place: Vector3::from(START.position_ned_m),
            attitude: UnitQuaternion::from_euler_angles(0.0, 0.0, START.heading_deg.to_radians()),
            velocity: Vector3::zeros(),
        }
    }

    /// Elsewhere in the room, banked and on its way.
    fn on_the_way() -> Self {
        Self {
            place: Vector3::new(7.5, 4.0, -2.0),
            attitude: UnitQuaternion::from_euler_angles(0.2, -0.1, -1.0),
            velocity: Vector3::new(1.0, -0.5, 0.2),
        }
    }
}

/// A program that begins to count at `origin`, with its axes turned by `heading_rad` from north.
#[derive(Clone, Copy)]
struct Program {
    origin: Vector3<f64>,
    heading_rad: f64,
    reset_counter: u8,
    frame: MavFrame,
    /// The turn from the sensor's axes to the vehicle's.
    to_vehicle: UnitQuaternion<f64>,
}

impl Program {
    /// One with z up, for the [`CAMERA`]. Its lens has x to the right and z ahead.
    fn with_camera() -> Self {
        let looks_down = UnitQuaternion::from_euler_angles(0.0, -30_f64.to_radians(), 0.0);
        let half = 0.5;
        // It takes x to y, y to z and z to x.
        let axes = UnitQuaternion::from_quaternion(strapdown::nalgebra::Quaternion::new(half, half, half, half));
        Self {
            origin: Vector3::new(40.0, -10.0, 3.0),
            heading_rad: 2.2,
            reset_counter: 0,
            frame: MavFrame::MAV_FRAME_LOCAL_FLU,
            to_vehicle: looks_down * axes,
        }
    }

    fn see(&self, peer: &Peer, truth: &Truth) -> ODOMETRY_DATA {
        let mut to_own = UnitQuaternion::from_euler_angles(0.0, 0.0, self.heading_rad).inverse();
        if self.frame == MavFrame::MAV_FRAME_LOCAL_FLU {
            to_own = UnitQuaternion::from_euler_angles(std::f64::consts::PI, 0.0, 0.0) * to_own;
        }
        let place = truth.place + truth.attitude * Vector3::from(CAMERA.position_frd_m);
        let [x, y, z] = single(to_own * (place - self.origin));
        let attitude = to_own * truth.attitude * self.to_vehicle;
        let [vx, vy, vz] = single((truth.attitude * self.to_vehicle).inverse() * truth.velocity);
        let [i, j, k] = single(attitude.imag());
        let mut covariance = [0.0; 21];
        for (place, variance) in [(0, 0.01), (6, 0.01), (11, 0.01), (15, 1e-4), (18, 1e-4), (20, 1e-4)] {
            covariance[place] = variance;
        }
        ODOMETRY_DATA {
            time_usec: peer.now.0.saturating_add(AHEAD),
            x,
            y,
            z,
            q: [single(Vector3::from_element(attitude.w))[0], i, j, k],
            vx,
            vy,
            vz,
            pose_covariance: covariance,
            velocity_covariance: covariance,
            frame_id: self.frame,
            child_frame_id: MavFrame::MAV_FRAME_BODY_FRD,
            reset_counter: self.reset_counter,
            ..ODOMETRY_DATA::default()
        }
    }
}

fn single(vector: Vector3<f64>) -> [f32; 3] {
    vector.map(num_traits::AsPrimitive::as_).into()
}

fn settings(start: Option<OdometryStart>) -> Settings {
    Settings {
        odometry: Some(OdometrySettings {
            start,
            sensor: CAMERA,
            ..OdometrySettings::new(OdometryOrigin::Local)
        }),
        ..Settings::new(VehicleKind::Multirotor)
    }
}

/// A vehicle that stands still and doesn't know where it is.
fn peer(start: Option<OdometryStart>) -> Peer {
    let mut peer = Peer::new(settings(start));
    peer.say(&disarmed(None));
    peer.forget();
    peer.id = (1, 197);
    peer
}

/// The vehicle says that it is there.
fn say(peer: &mut Peer, truth: &Truth) {
    let (roll, pitch, heading) = truth.attitude.euler_angles();
    let [roll_deg, pitch_deg, heading_deg] = single(Vector3::new(roll, pitch, heading).map(f64::to_degrees));
    peer.say(&FromVehicle::Solution(Solution {
        time_us: peer.now.0.saturating_add(AHEAD),
        place: Place::Local {
            position_ned_m: single(truth.place),
        },
        velocity_ned_m_s: single(truth.velocity),
        roll_deg,
        pitch_deg,
        heading_deg,
        position_sigma_ned_m: [0.3, 0.4, 0.5],
        attitude_sigma_ned_deg: [0.1, 0.1, 2.0],
        ..solution(PLACE)
    }));
}

/// Fails unless the fixes say that the vehicle is there.
fn assert_shows(fixes: &[OutsideFix], truth: &Truth) {
    let [position, velocity, heading] = fixes else {
        panic!("{fixes:?}");
    };
    let OutsideMeasurement::LocalPosition { position_ned_m, .. } = position.measured else {
        panic!("{position:?}");
    };
    let lever_arm = Vector3::from(position.lever_arm_frd_m.map(f64::from));
    let place = Vector3::from(position_ned_m.map(f64::from)) - truth.attitude * lever_arm;
    assert!((place - truth.place).norm() < 1e-4, "{place} and not {}", truth.place);
    let OutsideMeasurement::Velocity { velocity_ned_m_s, .. } = velocity.measured else {
        panic!("{velocity:?}");
    };
    let velocity = Vector3::from(velocity_ned_m_s.map(f64::from));
    assert!((velocity - truth.velocity).norm() < 1e-4, "{velocity}");
    let OutsideMeasurement::Heading { heading_deg, .. } = heading.measured else {
        panic!("{heading:?}");
    };
    let (_, _, expected) = truth.attitude.euler_angles();
    let off = (f64::from(heading_deg) - expected.to_degrees()).rem_euclid(360.0);
    assert!(off.min(360.0 - off) < 1e-2, "{heading_deg}");
}

#[test]
fn a_camera_that_counts_from_its_own_start_shows_the_vehicle_in_the_room() {
    for frame in [MavFrame::MAV_FRAME_LOCAL_FLU, MavFrame::MAV_FRAME_LOCAL_FRD] {
        let program = Program {
            frame,
            ..Program::with_camera()
        };
        let mut peer = peer(Some(START));
        for truth in [Truth::at_the_start(), Truth::on_the_way()] {
            let message = program.see(&peer, &truth);
            assert_shows(&all_sent(&mut peer, &message), &truth);
        }
        assert_eq!(peer.texts(), Vec::<String>::new());
    }
}

/// A lidar without an IMU counts along the axes that it had at first, wherever they point.
#[test]
fn a_program_that_does_not_know_which_way_is_down_is_lined_up_with_how_the_vehicle_leans() {
    let on_a_slope = Truth {
        attitude: UnitQuaternion::from_euler_angles(0.05, -0.08, START.heading_deg.to_radians()),
        ..Truth::at_the_start()
    };
    // Without a word from the vehicle, it stands level.
    for (first, says_it) in [(Truth::at_the_start(), false), (on_a_slope, true)] {
        let mut settings = settings(Some(START));
        settings.odometry.as_mut().unwrap().is_level = false;
        let mut peer = Peer::new(settings);
        peer.say(&disarmed(None));
        peer.id = (1, 197);
        if says_it {
            say(&mut peer, &first);
        }
        peer.forget();
        let program = Program::with_camera();
        let before = program.see(&peer, &first);
        let [w, i, j, k] = before.q.map(f64::from);
        let to_first = UnitQuaternion::from_quaternion(strapdown::nalgebra::Quaternion::new(w, i, j, k)).inverse();
        for truth in [first, Truth::on_the_way()] {
            let mut message = program.see(&peer, &truth);
            let place = to_first * Vector3::new(message.x, message.y, message.z).map(f64::from);
            [message.x, message.y, message.z] = single(place);
            let [w, i, j, k] = message.q.map(f64::from);
            let turn = to_first * UnitQuaternion::from_quaternion(strapdown::nalgebra::Quaternion::new(w, i, j, k));
            let [i, j, k] = single(turn.imag());
            message.q = [single(Vector3::from_element(turn.w))[0], i, j, k];
            assert_shows(&all_sent(&mut peer, &message), &truth);
        }
    }
}

#[test]
fn the_times_of_a_program_are_shifted_by_what_the_settings_say() {
    for (later_s, more) in [(0.05, 50_000), (-0.05, -50_000)] {
        let mut settings = settings(Some(START));
        settings.odometry.as_mut().unwrap().later_s = later_s;
        let mut peer = Peer::new(settings);
        peer.say(&disarmed(None));
        peer.id = (1, 197);
        let message = Program::with_camera().see(&peer, &Truth::at_the_start());
        for fix in all_sent(&mut peer, &message) {
            assert_eq!(fix.measured_at_us, message.time_usec.saturating_add_signed(more));
        }
    }
    let mut settings = settings(None);
    settings.odometry.as_mut().unwrap().later_s = 1.5;
    assert_eq!(Adapter::new(settings).map(drop), Err(SettingsError::OdometryTime));
}

/// A velocity can also be along the axes of the program's frame.
#[test]
fn a_velocity_in_the_programs_frame_is_turned_with_it() {
    let program = Program::with_camera();
    let mut peer = peer(Some(START));
    let start = program.see(&peer, &Truth::at_the_start());
    all_sent(&mut peer, &start);
    let truth = Truth::on_the_way();
    let mut message = program.see(&peer, &truth);
    let to_own = UnitQuaternion::from_euler_angles(std::f64::consts::PI, 0.0, 0.0)
        * UnitQuaternion::from_euler_angles(0.0, 0.0, -program.heading_rad);
    [message.vx, message.vy, message.vz] = single(to_own * truth.velocity);
    message.child_frame_id = MavFrame::MAV_FRAME_LOCAL_FLU;
    assert_shows(&all_sent(&mut peer, &message), &truth);

    // It can't be along north, which the program doesn't know.
    message.child_frame_id = MavFrame::MAV_FRAME_LOCAL_NED;
    assert_eq!(all_sent(&mut peer, &message).len(), 2);
    assert!(peer.texts()[0].contains("the frame of its velocity"));
}

/// In flight, nobody can say where the vehicle is but the vehicle.
#[test]
fn a_program_that_begins_anew_goes_on_from_where_the_vehicle_believes_to_be() {
    let mut program = Program::with_camera();
    let mut peer = peer(Some(START));
    let start = program.see(&peer, &Truth::at_the_start());
    all_sent(&mut peer, &start);
    peer.say(&armed(Mode::Mission, 2));
    let truth = Truth::on_the_way();
    say(&mut peer, &truth);
    peer.forget();

    program.origin = truth.place;
    program.heading_rad = -0.4;
    program.reset_counter = 1;
    let mut message = program.see(&peer, &truth);
    // The vehicle was there 20 ms ago, and has moved on since.
    message.time_usec = message.time_usec.saturating_add(20_000);
    let moved = Truth {
        place: truth.place + truth.velocity * 0.02,
        ..truth
    };
    let fixes = all_sent(&mut peer, &message);
    assert_shows(&fixes, &moved);
    assert_eq!(
        peer.texts(),
        ["ODOMETRY from 197 began anew: lined up with the vehicle again"]
    );
    // It is no better than what the vehicle knew then.
    let OutsideMeasurement::LocalPosition { sigma_ned_m, .. } = fixes[0].measured else {
        panic!("{fixes:?}");
    };
    for (sigma, before) in sigma_ned_m.iter().zip([0.3_f32, 0.4, 0.5]) {
        assert!(*sigma >= before.hypot(0.1) - 1e-3, "{sigma_ned_m:?}");
    }
    let message = program.see(&peer, &truth);
    all_sent(&mut peer, &message);
    assert_eq!(peer.texts(), Vec::<String>::new());
}

/// What the vehicle says of the positions of the program.
fn say_of_the_program(peer: &mut Peer, is_in_reserve: bool, trouble: Option<OutsideTrouble>) {
    let mut aids = [None; 6];
    aids[0] = Some(OutsideAid {
        source: 197,
        aid: Aid::Position,
        is_in_reserve,
        used_at_us: None,
        trouble,
        since_us: 0,
    });
    peer.say(&FromVehicle::Outside(OutsideStatus {
        time_us: 0,
        position_source: None,
        gnss: None,
        aids,
        receivers_left_out_us: [None; 3],
    }));
}

/// In a corridor, a lidar misses a part of the way. The program goes on counting without it, and doesn't know.
#[test]
fn a_program_that_agrees_with_the_imu_again_is_lined_up_again() {
    const CONTRADICTS: Option<OutsideTrouble> = Some(OutsideTrouble::ContradictsImu);
    let begun = "ODOMETRY from 197 began anew: lined up with the vehicle again";
    // Whether the vehicle only compares it afterwards. If it uses it at once, it knows no better.
    for (is_in_reserve, is_lined_up) in [(true, true), (false, false)] {
        let mut program = Program::with_camera();
        let mut peer = peer(Some(START));
        let start = program.see(&peer, &Truth::at_the_start());
        all_sent(&mut peer, &start);
        peer.say(&armed(Mode::Mission, 2));
        let truth = Truth::on_the_way();
        say(&mut peer, &truth);
        // It has missed 4 m.
        program.origin.x += 4.0;
        let message = program.see(&peer, &truth);
        say_of_the_program(&mut peer, true, CONTRADICTS);
        peer.forget();
        all_sent(&mut peer, &message);
        assert_eq!(peer.texts(), Vec::<String>::new(), "it still misses something");

        say_of_the_program(&mut peer, is_in_reserve, None);
        peer.forget();
        let fixes = all_sent(&mut peer, &message);
        assert_eq!(peer.texts().iter().any(|text| text == begun), is_lined_up);
        if is_lined_up {
            assert_shows(&fixes, &truth);
        }
        all_sent(&mut peer, &message);
        assert_eq!(peer.texts(), Vec::<String>::new(), "once is enough");
    }
}

#[test]
fn before_the_first_flight_a_program_that_begins_anew_is_at_the_start_again() {
    let mut program = Program::with_camera();
    let mut peer = peer(Some(START));
    let truth = Truth::at_the_start();
    for (counter, heading) in [(0, 0.3), (1, 1.4), (2, -3.0)] {
        (program.reset_counter, program.heading_rad) = (counter, heading);
        let message = program.see(&peer, &truth);
        assert_shows(&all_sent(&mut peer, &message), &truth);
    }
}

#[test]
fn without_a_start_the_vehicle_has_to_know_where_it_is() {
    let program = Program::with_camera();
    let mut peer = peer(None);
    let truth = Truth::on_the_way();
    let message = program.see(&peer, &truth);
    assert_eq!(all_sent(&mut peer, &message), []);
    assert_eq!(
        peer.texts(),
        ["ODOMETRY from 197 isn't used: the vehicle doesn't know yet where its frame begins"]
    );
    say(&mut peer, &truth);
    peer.forget();
    assert_shows(&all_sent(&mut peer, &message), &truth);
}

#[test]
fn a_frame_without_an_attitude_cannot_be_lined_up() {
    let program = Program::with_camera();
    let mut peer = peer(Some(START));
    let mut message = program.see(&peer, &Truth::at_the_start());
    message.q = [f32::NAN; 4];
    assert_eq!(all_sent(&mut peer, &message), []);
    assert!(peer.texts()[0].contains("without an attitude"));
}

/// Each has its own frame.
#[test]
fn four_programs_can_have_a_frame_of_their_own() {
    let mut peer = peer(Some(START));
    for number in 0..5_u8 {
        let program = Program {
            heading_rad: f64::from(number),
            ..Program::with_camera()
        };
        peer.id = (1, number.saturating_add(100));
        let message = program.see(&peer, &Truth::at_the_start());
        let fixes = all_sent(&mut peer, &message);
        if number < 4 {
            assert_shows(&fixes, &Truth::at_the_start());
        } else {
            assert_eq!(fixes, []);
            assert!(peer.texts()[0].contains("too many programs"));
        }
    }
}

#[test]
fn a_sensor_that_cannot_be_is_refused() {
    let with = |sensor| {
        let mut settings = settings(None);
        settings.odometry = Some(OdometrySettings {
            sensor,
            ..OdometrySettings::new(OdometryOrigin::Local)
        });
        Adapter::new(settings).map(drop)
    };
    let parallel = OdometrySensor {
        z_axis: Direction::Left,
        ..CAMERA
    };
    assert_eq!(with(parallel), Err(SettingsError::OdometryAxes));
    let nowhere = OdometrySensor {
        turned_deg: [0.0, f64::NAN, 0.0],
        ..CAMERA
    };
    assert_eq!(with(nowhere), Err(SettingsError::OdometrySensor));
    let start = OdometryStart {
        heading_deg: f64::INFINITY,
        ..START
    };
    let refused = Adapter::new(settings(Some(start))).map(drop);
    assert_eq!(refused, Err(SettingsError::OdometryStart));
}

fn with_errors(errors: OdometryErrors, frame: MavFrame) -> (Peer, Program) {
    let mut settings = settings(Some(START));
    if let Some(odometry) = &mut settings.odometry {
        odometry.errors = errors;
    }
    let mut peer = Peer::new(settings);
    peer.say(&disarmed(None));
    peer.forget();
    peer.id = (1, 197);
    let program = Program {
        frame,
        ..Program::with_camera()
    };
    (peer, program)
}

fn position_sigma(fixes: &[OutsideFix]) -> [f32; 3] {
    let sigmas = fixes.iter().find_map(|fix| match fix.measured {
        OutsideMeasurement::LocalPosition { sigma_ned_m, .. } => Some(sigma_ned_m),
        _ => None,
    });
    sigmas.unwrap_or_else(|| panic!("{fixes:?}"))
}

/// Most programs that write their poses down say nothing about their errors. Some send zeros instead.
#[test]
fn a_program_that_states_no_errors_gets_those_of_the_settings() {
    let errors = OdometryErrors {
        position_m: Some(0.05),
        velocity_m_s: Some(0.2),
        attitude_deg: Some(1.5),
        drift: 0.0,
    };
    for unknown in [f32::NAN, 0.0] {
        let (mut peer, program) = with_errors(errors, MavFrame::MAV_FRAME_LOCAL_FLU);
        let truth = Truth::at_the_start();
        let mut message = program.see(&peer, &truth);
        message.pose_covariance = [0.0; 21];
        message.velocity_covariance = [0.0; 21];
        message.pose_covariance[0] = unknown;
        message.velocity_covariance[0] = unknown;
        let fixes = all_sent(&mut peer, &message);
        assert_shows(&fixes, &truth);
        for sigma in position_sigma(&fixes) {
            assert!((sigma - 0.05).abs() < 1e-4, "{sigma}");
        }
        let OutsideMeasurement::Velocity { sigma_ned_m_s, .. } = fixes[1].measured else {
            panic!("{fixes:?}");
        };
        assert!(
            sigma_ned_m_s.iter().all(|sigma| (sigma - 0.2).abs() < 1e-3),
            "{sigma_ned_m_s:?}"
        );
        let OutsideMeasurement::Heading { sigma_deg, .. } = fixes[2].measured else {
            panic!("{fixes:?}");
        };
        assert!((sigma_deg - 1.5).abs() < 1e-3, "{sigma_deg}");
    }
}

/// What nobody knows is refused, and the rest is used.
#[test]
fn an_error_that_nobody_states_is_still_missing() {
    let errors = OdometryErrors {
        attitude_deg: Some(1.0),
        velocity_m_s: Some(0.2),
        ..OdometryErrors::STATED
    };
    let (mut peer, program) = with_errors(errors, MavFrame::MAV_FRAME_LOCAL_FLU);
    let mut message = program.see(&peer, &Truth::at_the_start());
    message.pose_covariance = [f32::NAN; 21];
    message.velocity_covariance = [f32::NAN; 21];
    assert_eq!(all_sent(&mut peer, &message).len(), 2);
    assert!(peer.texts()[0].contains("how uncertain its position is"));
}

/// Ten times round a circle of 10 m, and it is where it began, but no longer as sure of it.
#[test]
fn the_position_gets_more_uncertain_with_the_way_and_not_with_the_distance() {
    let errors = OdometryErrors {
        drift: 0.01,
        ..OdometryErrors::STATED
    };
    for frame in [MavFrame::MAV_FRAME_LOCAL_FLU, MavFrame::MAV_FRAME_LOCAL_NED] {
        let (mut peer, mut program) = with_errors(errors, frame);
        if frame == MavFrame::MAV_FRAME_LOCAL_NED {
            (program.origin, program.heading_rad) = (Vector3::zeros(), 0.0);
        }
        let mut last = [0.0; 3];
        for step in 0..=3_600 {
            let angle = f64::from(step).to_radians();
            // It trembles by 2 cm, which is no way.
            let tremble = if step % 2 == 0 { 0.02 } else { 0.0 };
            let truth = Truth {
                place: Vector3::new(10.0 * angle.sin(), 10.0 - 10.0 * angle.cos(), -2.0 - tremble),
                ..Truth::at_the_start()
            };
            let message = program.see(&peer, &truth);
            last = position_sigma(&all_sent(&mut peer, &message));
        }
        // 0.1 m that the program states, and 1 % of 628 m.
        for sigma in last {
            assert!((sigma - 0.01 * 628.0).abs() < 0.15, "{last:?}");
        }
    }
}

#[test]
fn errors_that_cannot_be_are_refused() {
    let negative = OdometryErrors {
        position_m: Some(-0.1),
        ..OdometryErrors::STATED
    };
    let endless = OdometryErrors {
        drift: f64::NAN,
        ..OdometryErrors::STATED
    };
    for errors in [negative, endless] {
        let mut settings = settings(None);
        if let Some(odometry) = &mut settings.odometry {
            odometry.errors = errors;
        }
        assert_eq!(Adapter::new(settings).map(drop), Err(SettingsError::OdometryErrors));
    }
}
