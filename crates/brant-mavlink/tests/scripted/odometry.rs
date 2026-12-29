use brant_mavlink::mavlink::dialects::common::{MavFrame, MavMessage, ODOMETRY_DATA};
use brant_mavlink::{OdometryOrigin, Origin, Settings, VehicleKind};
use brant_msgs::ToVehicle;
use brant_msgs::message::{OutsideFix, OutsideMeasurement};

use crate::peer::{AHEAD, PLACE, Peer, armed};
use brant_msgs::message::Mode;

const NAN: f32 = f32::NAN;

/// A flying vehicle that takes `ODOMETRY` from an origin at its start, from component 197 of its own system.
fn peer() -> Peer {
    peer_from(OdometryOrigin::Geodetic(Origin {
        latitude_deg: PLACE.0,
        longitude_deg: PLACE.1,
        height_m: f64::from(PLACE.2),
    }))
}

/// The same with another origin.
fn peer_from(origin: OdometryOrigin) -> Peer {
    let mut peer = Peer::new(Settings {
        odometry_origin: Some(origin),
        ..Settings::new(VehicleKind::Multirotor)
    });
    peer.say(&armed(Mode::Mission, 2));
    peer.forget();
    peer.id = (1, 197);
    peer
}

/// 100 m to the north and 5 m up, with its nose to the east and 2 m/s forward.
fn odometry(peer: &Peer) -> ODOMETRY_DATA {
    let half = std::f32::consts::FRAC_1_SQRT_2;
    let mut pose_covariance = [0.0; 21];
    for (place, variance) in [(0, 0.04), (6, 0.09), (11, 0.25), (15, 1e-4), (18, 1e-4), (20, 2e-4)] {
        pose_covariance[place] = variance;
    }
    let mut velocity_covariance = [0.0; 21];
    for (place, variance) in [(0, 0.01), (6, 0.04), (11, 0.09)] {
        velocity_covariance[place] = variance;
    }
    ODOMETRY_DATA {
        time_usec: peer.now.0.saturating_add(AHEAD).saturating_sub(20_000),
        x: 100.0,
        y: 0.0,
        z: -5.0,
        q: [half, 0.0, 0.0, half],
        vx: 2.0,
        vy: 0.0,
        vz: 0.0,
        pose_covariance,
        velocity_covariance,
        frame_id: MavFrame::MAV_FRAME_LOCAL_NED,
        child_frame_id: MavFrame::MAV_FRAME_BODY_FRD,
        ..ODOMETRY_DATA::default()
    }
}

/// The positions and velocities that the vehicle gets, and the texts.
fn sent(peer: &mut Peer, odometry: &ODOMETRY_DATA) -> (Vec<OutsideFix>, Vec<String>) {
    let mut fixes = all_sent(peer, odometry);
    fixes.retain(|fix| !matches!(fix.measured, OutsideMeasurement::Heading { .. }));
    (fixes, peer.texts())
}

fn all_sent(peer: &mut Peer, odometry: &ODOMETRY_DATA) -> Vec<OutsideFix> {
    peer.send(&MavMessage::ODOMETRY(odometry.clone()));
    let fixes = peer.at_the_vehicle().into_iter().map(|message| match message {
        ToVehicle::Outside(fix) => fix,
        other => panic!("{other:?}"),
    });
    fixes.collect()
}

fn assert_close(numbers: [f32; 3], expected: [f32; 3]) {
    for (number, expected) in numbers.iter().zip(expected) {
        assert!((number - expected).abs() < 1e-3, "{numbers:?} and not {expected:?}");
    }
}

#[test]
fn position_and_velocity_go_to_the_vehicle_with_their_uncertainty() {
    let mut peer = peer();
    let message = odometry(&peer);
    let (fixes, texts) = sent(&mut peer, &message);
    assert_eq!(texts, Vec::<String>::new());
    let [position, velocity] = fixes[..] else {
        panic!("{fixes:?}");
    };
    for fix in [position, velocity] {
        assert_eq!(
            (fix.source, fix.measured_at_us),
            (197, peer.now.0.saturating_add(AHEAD).saturating_sub(20_000))
        );
        assert_eq!(fix.lever_arm_frd_m, [0.0; 3]);
    }
    let OutsideMeasurement::Position {
        latitude_deg,
        longitude_deg,
        height_m,
        sigma_ned_m,
    } = position.measured
    else {
        panic!("{position:?}");
    };
    let north = (latitude_deg - PLACE.0) * 111_131.8;
    assert!(
        (north - 100.0).abs() < 0.05 && (longitude_deg - PLACE.1).abs() < 1e-9,
        "{north}"
    );
    assert!((height_m - PLACE.2 - 5.0).abs() < 2e-3, "{height_m}");
    assert_close(sigma_ned_m, [0.2, 0.3, 0.5]);

    let OutsideMeasurement::Velocity {
        velocity_ned_m_s,
        sigma_ned_m_s,
    } = velocity.measured
    else {
        panic!("{velocity:?}");
    };
    assert_close(velocity_ned_m_s, [0.0, 2.0, 0.0]);
    // Forward is east now. The attitude is 0.02 rad off, and at 2 m/s that is 0.04 m/s.
    let with_attitude = |sigma: f32| sigma.hypot(0.04);
    assert_close(sigma_ned_m_s, [0.2, 0.1, 0.3].map(with_attitude));
}

/// In a hall that is nowhere on the Earth, the numbers are already those that the vehicle wants.
#[test]
fn a_vehicle_in_a_local_frame_gets_the_position_as_it_came() {
    let mut peer = peer_from(OdometryOrigin::Local);
    let mut message = odometry(&peer);
    let (fixes, texts) = sent(&mut peer, &message);
    assert_eq!(texts, Vec::<String>::new());
    let OutsideMeasurement::LocalPosition {
        position_ned_m,
        sigma_ned_m,
    } = fixes[0].measured
    else {
        panic!("{fixes:?}");
    };
    assert_eq!(position_ned_m, [100.0, 0.0, -5.0]);
    assert_close(sigma_ned_m, [0.2, 0.3, 0.5]);
    assert!(matches!(fixes[1].measured, OutsideMeasurement::Velocity { .. }));

    message.y = f32::INFINITY;
    let (fixes, texts) = sent(&mut peer, &message);
    assert_eq!(fixes.len(), 1);
    assert_eq!(
        texts,
        ["A part of ODOMETRY from 197 isn't used: its position is no place"]
    );
}

/// A lidar that scans level doesn't know it.
#[test]
fn a_position_in_a_local_frame_can_be_without_a_height() {
    let without_height = |peer: &Peer| {
        let mut message = odometry(peer);
        message.pose_covariance[2] = NAN;
        message.pose_covariance[11] = f32::INFINITY;
        message
    };
    let mut peer = peer_from(OdometryOrigin::Local);
    let mut message = without_height(&peer);
    message.z = NAN;
    let (fixes, texts) = sent(&mut peer, &message);
    assert_eq!(texts, Vec::<String>::new());
    let OutsideMeasurement::LocalPosition {
        position_ned_m,
        sigma_ned_m,
    } = fixes[0].measured
    else {
        panic!("{fixes:?}");
    };
    assert_eq!(position_ned_m, [100.0, 0.0, 0.0]);
    assert_close([sigma_ned_m[0], sigma_ned_m[1], 0.0], [0.2, 0.3, 0.0]);
    assert_eq!(sigma_ned_m[2], f32::INFINITY);

    // It still has to say how uncertain the rest is, and on the Earth, the vehicle needs the height.
    let mut unknown = message.clone();
    unknown.pose_covariance[6] = f32::INFINITY;
    let refused = ["A part of ODOMETRY from 197 isn't used: it doesn't say how uncertain its position is"];
    let (fixes, texts) = sent(&mut peer, &unknown);
    assert_eq!((fixes.len(), texts), (1, refused.map(String::from).to_vec()));
    let mut peer = self::peer();
    let message = without_height(&peer);
    let (fixes, texts) = sent(&mut peer, &message);
    assert_eq!((fixes.len(), texts), (1, refused.map(String::from).to_vec()));
}

#[test]
fn the_heading_goes_to_the_vehicle_if_it_says_how_uncertain_it_is() {
    let mut peer = peer();
    let message = odometry(&peer);
    let fixes = all_sent(&mut peer, &message);
    let Some(OutsideMeasurement::Heading { heading_deg, sigma_deg }) = fixes.get(2).map(|fix| fix.measured) else {
        panic!("{fixes:?}");
    };
    assert!((heading_deg - 90.0).abs() < 1e-3, "{heading_deg}");
    assert!((sigma_deg - 2e-4_f32.sqrt().to_degrees()).abs() < 1e-4, "{sigma_deg}");

    let changes: [fn(&mut ODOMETRY_DATA); 3] = [
        |message| message.pose_covariance[20] = NAN,
        |message| message.pose_covariance[20] = 0.0,
        |message| message.q = [NAN; 4],
    ];
    for change in changes {
        let mut message = ODOMETRY_DATA {
            child_frame_id: MavFrame::MAV_FRAME_LOCAL_NED,
            ..odometry(&peer)
        };
        change(&mut message);
        assert_eq!(all_sent(&mut peer, &message).len(), 2);
        assert_eq!(peer.texts(), Vec::<String>::new());
    }
}

/// The first number stands for the whole covariance then, whatever is left in the others.
#[test]
fn a_covariance_that_begins_with_a_nan_says_nothing_about_the_heading() {
    let mut peer = peer();
    let mut message = ODOMETRY_DATA {
        child_frame_id: MavFrame::MAV_FRAME_LOCAL_NED,
        ..odometry(&peer)
    };
    message.pose_covariance[0] = NAN;
    let fixes = all_sent(&mut peer, &message);
    // A velocity along north, east and down needs no attitude.
    assert!(
        matches!(
            fixes[..],
            [OutsideFix {
                measured: OutsideMeasurement::Velocity { .. },
                ..
            }]
        ),
        "{fixes:?}"
    );
}

/// The vehicle gets three numbers for nine. They may say less than the covariance, but never more.
#[test]
fn a_correlation_never_makes_a_position_look_better() {
    let mut peer = peer();
    let mut message = odometry(&peer);
    // Along the diagonal between north and east, the variance is 0.04 + 0.03 = 0.07.
    message.pose_covariance[6] = 0.04;
    message.pose_covariance[1] = 0.03;
    let (fixes, _) = sent(&mut peer, &message);
    let OutsideMeasurement::Position { sigma_ned_m, .. } = fixes[0].measured else {
        panic!("{fixes:?}");
    };
    assert_close(sigma_ned_m, [0.07_f32.sqrt(), 0.07_f32.sqrt(), 0.5]);
}

#[test]
fn a_velocity_can_be_along_north_too_and_either_part_can_be_missing() {
    let mut peer = peer();
    let ned = ODOMETRY_DATA {
        child_frame_id: MavFrame::MAV_FRAME_LOCAL_NED,
        q: [NAN; 4],
        ..odometry(&peer)
    };
    let (fixes, texts) = sent(&mut peer, &ned);
    assert_eq!(texts, Vec::<String>::new());
    let OutsideMeasurement::Velocity { velocity_ned_m_s, .. } = fixes[1].measured else {
        panic!("{fixes:?}");
    };
    assert_close(velocity_ned_m_s, [2.0, 0.0, 0.0]);

    let only_position = ODOMETRY_DATA {
        vx: NAN,
        vy: NAN,
        vz: NAN,
        ..odometry(&peer)
    };
    let (fixes, texts) = sent(&mut peer, &only_position);
    assert!(matches!(
        fixes[..],
        [OutsideFix {
            measured: OutsideMeasurement::Position { .. },
            ..
        }]
    ));
    assert_eq!(texts, Vec::<String>::new());
    let only_velocity = ODOMETRY_DATA {
        x: NAN,
        y: NAN,
        z: NAN,
        ..odometry(&peer)
    };
    let (fixes, texts) = sent(&mut peer, &only_velocity);
    assert!(matches!(
        fixes[..],
        [OutsideFix {
            measured: OutsideMeasurement::Velocity { .. },
            ..
        }]
    ));
    assert_eq!(texts, Vec::<String>::new());
}

#[test]
fn what_cannot_be_used_is_refused_with_a_reason_and_not_every_time() {
    type Change = fn(&mut ODOMETRY_DATA);
    let cases: [(Change, usize, &str); 15] = [
        (
            |message| message.frame_id = MavFrame::MAV_FRAME_LOCAL_FRD,
            0,
            "its frame has to be LOCAL_NED",
        ),
        (
            |message| message.frame_id = MavFrame::MAV_FRAME_LOCAL_ENU,
            0,
            "its frame has to be LOCAL_NED",
        ),
        (|message| message.quality = -1, 0, "it says that it has failed"),
        (
            |message| message.time_usec = 1_800_000_000_000_000,
            0,
            "its time isn't on the vehicle's clock",
        ),
        (
            // Nothing is known of the attitude either then, and the velocity needs that.
            |message| message.pose_covariance[0] = NAN,
            0,
            "it doesn't say how uncertain its position is",
        ),
        (
            |message| message.pose_covariance[11] = 0.0,
            1,
            "it doesn't say how uncertain its position is",
        ),
        (|message| message.y = NAN, 1, "its position is no place"),
        (
            |message| message.velocity_covariance[0] = NAN,
            1,
            "it doesn't say how uncertain its velocity is",
        ),
        (
            |message| message.child_frame_id = MavFrame::MAV_FRAME_LOCAL_FLU,
            1,
            "the frame of its velocity",
        ),
        (|message| message.q = [0.0; 4], 1, "its velocity needs an attitude"),
        (
            |message| message.pose_covariance[15] = NAN,
            1,
            "its velocity needs an attitude",
        ),
        (
            |message| {
                message.child_frame_id = MavFrame::MAV_FRAME_LOCAL_NED;
                message.vz = NAN;
            },
            1,
            "its velocity isn't finite",
        ),
        (|message| message.vx = f32::INFINITY, 1, "its velocity isn't finite"),
        (
            // Together they aren't below zero.
            |message| (message.pose_covariance[15], message.pose_covariance[18]) = (-1.0, 2.0),
            1,
            "its velocity needs an attitude",
        ),
        (
            |message| message.velocity_covariance = [-1.0; 21],
            1,
            "it doesn't say how uncertain its velocity is",
        ),
    ];
    for (change, count, reason) in cases {
        let mut peer = peer();
        let mut message = odometry(&peer);
        change(&mut message);
        let (fixes, texts) = sent(&mut peer, &message);
        assert_eq!(fixes.len(), count, "{reason}");
        assert!(
            texts.len() == 1 && texts[0].contains(reason),
            "{texts:?} and not {reason}"
        );
        assert_eq!(sent(&mut peer, &message).1, Vec::<String>::new());
    }
}

#[test]
fn without_an_origin_nothing_is_used() {
    let mut peer = Peer::beside_a_flying_vehicle();
    peer.id = (1, 197);
    let message = odometry(&peer);
    let (fixes, texts) = sent(&mut peer, &message);
    assert_eq!(fixes, []);
    assert_eq!(texts, ["ODOMETRY from 197 isn't used: no origin is set for it"]);
}

#[test]
fn odometry_in_another_frame_is_refused() {
    let mut local_vehicle = peer();
    local_vehicle.say_local_place([0.0; 3]);
    local_vehicle.forget();
    let message = odometry(&local_vehicle);
    let (fixes, texts) = sent(&mut local_vehicle, &message);
    assert_eq!(fixes, []);
    assert_eq!(
        texts,
        ["ODOMETRY from 197 isn't used: its origin isn't in the vehicle's frame"]
    );

    let mut on_earth = peer_from(OdometryOrigin::Local);
    on_earth.say_place(PLACE);
    on_earth.forget();
    let message = odometry(&on_earth);
    let (fixes, texts) = sent(&mut on_earth, &message);
    assert_eq!(fixes, []);
    assert_eq!(
        texts,
        ["ODOMETRY from 197 isn't used: its origin isn't in the vehicle's frame"]
    );
}
