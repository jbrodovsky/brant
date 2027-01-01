//! From the types of `strapdown` and `brant-flight` to those of the line, and back.

use brant_flight::{ControlFault, Failsafe, GnssUse, Mode, NavigationFrame, Obstacle, PositionSource, Refusal, Status};
use brant_msgs::message;
use strapdown::units::degree_per_hour;
use strapdown::uom::si::f64::{Acceleration, Angle, AngularVelocity, Length, MagneticFluxDensity, Velocity};
use strapdown::uom::si::{acceleration, angle, angular_velocity, length, magnetic_flux_density, velocity};
use strapdown::{
    Covariance, ExcessNoise, Geodetic, HeadingFix, HiddenMovement, ImuId, ImuTrouble, LatitudeLongitude, Micros,
    Missing, Movement, NavError, NavSolution, PositionFix, RollPitchHeading, Rot, SensorEvent, SensorProblem,
    SensorSample, SourceId, StartBiases, StartSigmas, StartState, TangentPlane, Vec3, VelocityFix,
};

use crate::samples;

fn degrees(number: f64) -> Angle {
    Angle::new::<angle::degree>(number)
}

fn meters(number: f64) -> Length {
    Length::new::<length::meter>(number)
}

/// Every reason of an alignment.
fn all_missing() -> Vec<Missing> {
    let microteslas = MagneticFluxDensity::new::<magnetic_flux_density::microtesla>;
    let turn = AngularVelocity::new::<angular_velocity::degree_per_second>;
    let push = Acceleration::new::<acceleration::meter_per_second_squared>;
    let movements = [
        HiddenMovement::Speed(Velocity::new::<velocity::meter_per_second>(1.23)),
        HiddenMovement::Tilt(degrees(4.56)),
        HiddenMovement::Distance(meters(78.9)),
        HiddenMovement::FieldChange(microteslas(-10.11)),
        HiddenMovement::Turn(degrees(12.13)),
    ];
    let problems = [
        SensorProblem::Silent,
        SensorProblem::HeardFor(Micros(3_000_000)),
        SensorProblem::Disagrees(meters(40.4)),
        SensorProblem::DisagreesOnHeading(degrees(25.6)),
        SensorProblem::DisagreesOnVelocity(Velocity::new::<velocity::meter_per_second>(3.45)),
    ];
    let time = |after| Missing::Time {
        stood: Micros(7_654_321),
        after,
    };
    let mut all = vec![
        Missing::ImuData,
        Missing::Moving(Movement {
            accel_spread: push(0.123),
            accel_offset: push(4.567),
            gyro_spread: turn(8.912),
            gyro_mean: turn(3.456),
        }),
        Missing::ImuSilent {
            since: Micros(12_345_678),
        },
        time(None),
        Missing::MagneticModel,
        Missing::RestartUncertainty,
        Missing::FieldTooWeak { sigma: degrees(41.0) },
        Missing::MagBiasTooLarge { sigma: degrees(23.0) },
        Missing::Disturbed {
            horizontal: microteslas(3.25),
            vertical: microteslas(-2.72),
        },
    ];
    all.extend(movements.map(|movement| time(Some(movement))));
    all.extend(movements.map(Missing::HiddenMovement));
    all.extend(problems.map(Missing::Fixes));
    all.extend(problems.map(|problem| Missing::Positions {
        source: SourceId(7),
        problem,
    }));
    all.extend(problems.map(Missing::BaroSamples));
    all.extend(problems.map(Missing::MagSamples));
    all.extend(problems.map(|problem| Missing::Headings {
        source: SourceId(7),
        problem,
    }));
    all.push(Missing::HeadingTooUncertain {
        source: SourceId(7),
        sigma: degrees(34.0),
    });
    all.extend([ImuTrouble::Silent, ImuTrouble::Disagrees].map(|trouble| Missing::Imu { imu: ImuId(2), trouble }));
    all.push(Missing::TooNoisy(ExcessNoise { accel: 1.0, gyro: 7.5 }));
    all.push(Missing::Velocities);
    all.extend(problems.map(Missing::Carrier));
    all.push(Missing::GyroTooCoarse { sigma: degrees(91.0) });
    all.push(Missing::NotTheEarthRate {
        horizontal: AngularVelocity::new::<degree_per_hour>(40.6),
        vertical: AngularVelocity::new::<degree_per_hour>(-3.7),
    });
    all.push(Missing::HeadingHidden { sigma: degrees(103.0) });
    all
}

#[test]
fn what_an_alignment_lacks_reads_the_same_on_the_other_side() {
    let all = all_missing();
    // Those of the samples are all that the line knows, and one of them is `Other`.
    assert_eq!(all.len() + 1, samples::all_missing().len());
    for missing in all {
        assert_eq!(message::Missing::from(missing).to_string(), missing.to_string());
    }
    let unknown = message::Missing::Other.to_string();
    assert_eq!(
        unknown,
        "something is missing that this version of the protocol has no word for"
    );
}

#[test]
fn requests_come_back_as_they_were() {
    for request in samples::REQUESTS {
        let there = brant_flight::Request::from(request);
        assert_eq!(format!("{there:?}"), format!("{request:?}"));
        assert_eq!(message::Request::from(there), request);
    }
}

#[test]
fn a_refusal_reads_the_same_on_the_other_side() {
    let modes = [
        Mode::TakeOff,
        Mode::Mission,
        Mode::Hold,
        Mode::Return,
        Mode::Land,
        Mode::Descend,
    ];
    let mut refusals = vec![
        Refusal::Disarmed,
        Refusal::Armed,
        Refusal::OnTheGround,
        Refusal::InTheAir,
        Refusal::Committed,
        Refusal::NothingHeld,
        Refusal::OutsideFence,
    ];
    refusals.extend(modes.map(Refusal::Already));
    for refusal in refusals {
        assert_eq!(message::Refusal::from(refusal).to_string(), refusal.to_string());
    }
}

#[test]
fn a_fence_reads_the_same_on_the_other_side() {
    for obstacle in [
        Obstacle::CrossesFence { item: 3, fence: 2 },
        Obstacle::FencesInOtherFrame,
        Obstacle::StartInOtherFrame,
        Obstacle::StartUnknown,
        Obstacle::HeadingTooUncertain {
            sigma: Angle::new::<angle::degree>(104.0),
            limit: Angle::new::<angle::degree>(30.0),
        },
        Obstacle::BelowFloor { item: 3 },
        Obstacle::AboveCeiling { item: 3 },
        Obstacle::ReturnsAboveCeiling,
        Obstacle::ReturnsAcrossFence { item: 3, fence: 2 },
    ] {
        assert_eq!(message::Obstacle::from(obstacle).to_string(), obstacle.to_string());
    }
    for failsafe in [
        Failsafe::OutsideFence { fence: 2 },
        Failsafe::LosesHeight,
        Failsafe::AboveCeiling,
        Failsafe::BelowFloor,
    ] {
        assert_eq!(message::Failsafe::from(failsafe).to_string(), failsafe.to_string());
    }
}

/// The text of a fault stays behind, and its kind is what is said instead.
#[test]
fn a_fault_goes_as_its_kind() {
    let refusal = message::Refusal::from(Refusal::Fault(ControlFault::Setting("mass isn't a positive number")));
    assert_eq!(refusal, message::Refusal::Fault(message::Fault::Setting));
    assert_eq!(refusal.to_string(), "the vehicle can't do that: a setting can't work");
    let faults = [
        (ControlFault::Path("there is no leg to follow"), message::Fault::Path),
        (NavError::NearEarthCentre.into(), message::Fault::Navigation),
        (
            brant_flight::regulate::ControlError::NonFinite.into(),
            message::Fault::Control,
        ),
        (
            brant_flight::orientate::GuidanceError::NonFinite.into(),
            message::Fault::Guidance,
        ),
        (ControlFault::AirspeedMissing, message::Fault::AirspeedMissing),
        (ControlFault::AirspeedNotBelieved, message::Fault::AirspeedNotBelieved),
    ];
    for (fault, kind) in faults {
        assert_eq!(message::Fault::from(fault), kind);
    }
    assert_eq!(
        message::Obstacle::from(Obstacle::NoMission),
        message::Obstacle::NoMission
    );
}

#[test]
fn a_solution_is_along_north_east_and_down() {
    let place = Geodetic::new(
        LatitudeLongitude {
            latitude: degrees(40.0),
            longitude: degrees(-75.0),
        },
        meters(123.5),
    )
    .unwrap();
    let attitude = RollPitchHeading {
        roll: degrees(10.0),
        pitch: degrees(-20.0),
        heading: degrees(130.0),
    };
    let solution = NavSolution {
        time: Micros(42),
        position: place.to_ecef(),
        velocity: place.ned_to_ecef() * Vec3::north_east_down::<velocity::meter_per_second>(3.0, -4.0, 0.5),
        attitude: place.ned_to_ecef() * Rot::from_roll_pitch_heading(attitude),
        accel_bias: Vec3::zeros(),
        gyro_bias: Vec3::zeros(),
        position_covariance: Covariance::from_standard_deviations::<length::meter>([1.0, 2.0, 3.0]),
        velocity_covariance: Covariance::from_standard_deviations::<velocity::meter_per_second>([0.1, 0.2, 0.3]),
        attitude_covariance: Covariance::from_standard_deviations::<angle::degree>([0.4, 0.5, 6.0]),
    };
    let sent = message::Solution::new(&solution, NavigationFrame::Geodetic).unwrap();
    let message::Place::Geodetic {
        latitude_deg,
        longitude_deg,
        height_m,
    } = sent.place
    else {
        panic!("{sent:?}");
    };
    // 1e-9 degrees are 0.1 mm.
    assert!((latitude_deg - 40.0).abs() < 1e-9);
    assert!((longitude_deg + 75.0).abs() < 1e-9);
    let numbers = [
        [height_m, sent.roll_deg, sent.pitch_deg],
        [sent.heading_deg, 0.0, 0.0],
        sent.velocity_ned_m_s,
        sent.position_sigma_ned_m,
        sent.velocity_sigma_ned_m_s,
        sent.attitude_sigma_ned_deg,
    ];
    let expected = [
        [123.5, 10.0, -20.0],
        [130.0, 0.0, 0.0],
        [3.0, -4.0, 0.5],
        [1.0, 2.0, 3.0],
        [0.1, 0.2, 0.3],
        [0.4, 0.5, 6.0],
    ];
    for (number, expected) in numbers.iter().flatten().zip(expected.iter().flatten()) {
        assert!((number - expected).abs() < 2e-5_f32, "{numbers:?}");
    }
    assert_eq!(sent.time_us, 42);

    let nowhere = NavSolution {
        position: Vec3::earth_fixed::<length::meter>(f64::NAN, 0.0, 0.0),
        ..solution
    };
    for frame in [NavigationFrame::Geodetic, NavigationFrame::Local] {
        let refused = message::Solution::new(&nowhere, frame);
        assert_eq!(refused, Err(NavError::NonFinite { what: "position" }));
    }
}

/// A place in a room has no latitude, so the message says how far it is from the origin of the room.
#[test]
fn a_solution_in_a_local_frame_is_along_its_axes() {
    let facing = RollPitchHeading {
        roll: degrees(1.0),
        pitch: degrees(-2.0),
        heading: degrees(130.0),
    };
    let start = StartState {
        time: Micros(42),
        position: TangentPlane::local().to_ecef(&Vec3::north_east_down::<length::meter>(7.5, -9.5, -1.25)),
        velocity: TangentPlane::local().axes() * Vec3::north_east_down::<velocity::meter_per_second>(3.0, -4.0, 0.5),
        attitude: TangentPlane::local().axes() * Rot::from_roll_pitch_heading(facing),
        biases: StartBiases::default(),
        sigmas: sigmas(),
    };
    let sent = message::Solution::at_start(&start, NavigationFrame::Local).unwrap();
    let place = message::Place::Local {
        position_ned_m: [7.5, -9.5, -1.25],
    };
    assert_eq!((sent.place, sent.time_us), (place, 42));
    assert_eq!(sent.velocity_ned_m_s, [3.0, -4.0, 0.5]);
    for (number, expected) in [(sent.roll_deg, 1.0), (sent.pitch_deg, -2.0), (sent.heading_deg, 130.0)] {
        assert!((number - expected).abs() < 2e-5_f32, "{sent:?}");
    }
    assert_eq!(sent.position_sigma_ned_m, [1.5; 3]);
}

/// How uncertain a vehicle on the ground is.
fn sigmas() -> StartSigmas {
    StartSigmas {
        position: meters(1.5),
        velocity: Velocity::new::<velocity::meter_per_second>(0.25),
        tilt: degrees(0.5),
        heading: degrees(6.0),
        accel_bias: Acceleration::new::<acceleration::meter_per_second_squared>(0.1),
        gyro_bias: AngularVelocity::new::<angular_velocity::degree_per_second>(0.1),
        baro_bias: meters(1.0),
        mag_bias: MagneticFluxDensity::new::<magnetic_flux_density::microtesla>(1.0),
    }
}

#[test]
fn a_vehicle_on_the_ground_says_where_it_would_start_from() {
    let place = LatitudeLongitude {
        latitude: degrees(40.0),
        longitude: degrees(-75.0),
    };
    let place = Geodetic::new(place, meters(123.5)).unwrap();
    let facing = RollPitchHeading {
        roll: degrees(1.0),
        pitch: degrees(-2.0),
        heading: degrees(130.0),
    };
    let start = StartState {
        time: Micros(42),
        position: place.to_ecef(),
        velocity: Vec3::zeros(),
        attitude: place.ned_to_ecef() * Rot::from_roll_pitch_heading(facing),
        biases: StartBiases::default(),
        sigmas: sigmas(),
    };
    let sent = message::Solution::at_start(&start, NavigationFrame::Geodetic).unwrap();
    assert_eq!(sent.time_us, 42);
    let message::Place::Geodetic { height_m, .. } = sent.place else {
        panic!("{sent:?}");
    };
    let numbers = [
        [height_m, sent.roll_deg, sent.pitch_deg],
        [sent.heading_deg, 0.0, 0.0],
        sent.velocity_ned_m_s,
        sent.position_sigma_ned_m,
        sent.velocity_sigma_ned_m_s,
        sent.attitude_sigma_ned_deg,
    ];
    let expected = [
        [123.5, 1.0, -2.0],
        [130.0, 0.0, 0.0],
        [0.0; 3],
        [1.5; 3],
        [0.25; 3],
        [0.5, 0.5, 6.0],
    ];
    for (number, expected) in numbers.iter().flatten().zip(expected.iter().flatten()) {
        assert!((number - expected).abs() < 2e-5_f32, "{numbers:?}");
    }
}

const FIX: message::OutsideFix = message::OutsideFix {
    source: 3,
    measured_at_us: 1_000,
    lever_arm_frd_m: [0.5, -0.25, 0.125],
    measured: message::OutsideMeasurement::Position {
        latitude_deg: 40.0,
        longitude_deg: -75.0,
        height_m: 123.5,
        sigma_ned_m: [1.0, 2.0, 3.0],
    },
};

#[test]
fn a_position_from_outside_becomes_an_event() {
    let below = LatitudeLongitude {
        latitude: degrees(40.0),
        longitude: degrees(-75.0),
    };
    let expected = SensorEvent {
        measured_at: Micros(1_000),
        available_at: Micros(1_500),
        sample: SensorSample::Position(PositionFix {
            source: SourceId(3),
            position: Geodetic::new(below, meters(123.5)).unwrap().to_ecef(),
            covariance: Covariance::from_standard_deviations::<length::meter>([1.0, 2.0, 3.0]),
            lever_arm: Vec3::forward_right_down::<length::meter>(0.5, -0.25, 0.125),
            is_reference: false,
        }),
    };
    assert_eq!(FIX.to_event(Micros(1_500), NavigationFrame::Geodetic), expected);
}

/// As from motion capture in a hall that is nowhere on the Earth.
#[test]
fn a_local_position_from_outside_keeps_its_numbers() {
    let fix = message::OutsideFix {
        measured: message::OutsideMeasurement::LocalPosition {
            position_ned_m: [7.5, -9.5, -1.25],
            sigma_ned_m: [0.25, 0.5, 1.0],
        },
        ..FIX
    };
    let expected = PositionFix {
        source: SourceId(3),
        position: TangentPlane::local().to_ecef(&Vec3::north_east_down::<length::meter>(7.5, -9.5, -1.25)),
        covariance: Covariance::from_standard_deviations::<length::meter>([0.25, 0.5, 1.0]),
        lever_arm: Vec3::forward_right_down::<length::meter>(0.5, -0.25, 0.125),
        is_reference: false,
    };
    assert_eq!(
        fix.to_event(Micros(1_500), NavigationFrame::Local).sample,
        SensorSample::Position(expected)
    );
}

/// The height of a lidar that scans level. A sender may also say 1 km, as on the Earth.
#[test]
fn a_local_position_with_a_senseless_height_has_none() {
    let deviation_down = |sigma_down_m, measured: fn([f32; 3]) -> message::OutsideMeasurement, frame| {
        let measured = measured([0.25, 0.5, sigma_down_m]);
        let SensorSample::Position(fix) = message::OutsideFix { measured, ..FIX }
            .to_event(Micros(1_500), frame)
            .sample
        else {
            panic!("another sample");
        };
        let [north, east, down] = fix.covariance.standard_deviations::<length::meter>();
        assert_eq!([north, east], [0.25, 0.5]);
        assert_eq!(fix.has_height(), down != f64::INFINITY);
        down
    };
    let local = |sigma_ned_m| message::OutsideMeasurement::LocalPosition {
        position_ned_m: [7.5, -9.5, -1.25],
        sigma_ned_m,
    };
    for (stated, expected) in [
        (16.0, 16.0),
        (100.0, f64::INFINITY),
        (1_000.0, f64::INFINITY),
        (f32::INFINITY, f64::INFINITY),
    ] {
        assert_eq!(deviation_down(stated, local, NavigationFrame::Local), expected);
    }
    // What isn't a deviation stays none, so that it is refused.
    assert!(deviation_down(f32::NAN, local, NavigationFrame::Local).is_nan());

    let on_the_earth = |sigma_ned_m| message::OutsideMeasurement::Position {
        latitude_deg: 40.0,
        longitude_deg: -75.0,
        height_m: 123.5,
        sigma_ned_m,
    };
    let stated = deviation_down(1_000.0, on_the_earth, NavigationFrame::Geodetic);
    assert_eq!(stated, 1_000.0);
}

#[test]
fn a_velocity_from_outside_becomes_an_event() {
    let fix = message::OutsideFix {
        measured: message::OutsideMeasurement::Velocity {
            velocity_ned_m_s: [3.0, -4.0, 0.5],
            sigma_ned_m_s: [0.25, 0.5, 1.0],
        },
        ..FIX
    };
    let expected = VelocityFix {
        source: SourceId(3),
        velocity: Vec3::north_east_down::<velocity::meter_per_second>(3.0, -4.0, 0.5),
        covariance: Covariance::from_standard_deviations::<velocity::meter_per_second>([0.25, 0.5, 1.0]),
        lever_arm: Vec3::forward_right_down::<length::meter>(0.5, -0.25, 0.125),
    };
    assert_eq!(
        fix.to_event(Micros(1_500), NavigationFrame::Geodetic).sample,
        SensorSample::Velocity(expected)
    );
}

#[test]
fn a_heading_from_outside_becomes_an_event() {
    let fix = message::OutsideFix {
        measured: message::OutsideMeasurement::Heading {
            heading_deg: -90.0,
            sigma_deg: 0.5,
        },
        ..FIX
    };
    let expected = HeadingFix {
        source: SourceId(3),
        heading: degrees(-90.0),
        sigma: degrees(0.5),
    };
    assert_eq!(
        fix.to_event(Micros(1_500), NavigationFrame::Geodetic).sample,
        SensorSample::Heading(expected)
    );
}

/// The autopilot then refuses it, and says so in the status of its source.
#[test]
fn a_place_that_does_not_exist_is_no_number() {
    for latitude_deg in [91.0, f64::NAN, f64::INFINITY] {
        let fix = message::OutsideFix {
            measured: message::OutsideMeasurement::Position {
                latitude_deg,
                longitude_deg: 0.0,
                height_m: 0.0,
                sigma_ned_m: [1.0; 3],
            },
            ..FIX
        };
        let SensorSample::Position(position) = fix.to_event(Micros(1_500), NavigationFrame::Geodetic).sample else {
            panic!("another sample");
        };
        assert!(position.position.si().iter().all(|number| number.is_nan()));
    }
}

/// Its numbers mean something else to this vehicle, so they are never used.
#[test]
fn a_place_in_the_other_frame_is_no_number() {
    let in_a_room = message::OutsideFix {
        measured: message::OutsideMeasurement::LocalPosition {
            position_ned_m: [7.5, -9.5, -1.25],
            sigma_ned_m: [1.0; 3],
        },
        ..FIX
    };
    for (fix, frame) in [(FIX, NavigationFrame::Local), (in_a_room, NavigationFrame::Geodetic)] {
        let SensorSample::Position(position) = fix.to_event(Micros(1_500), frame).sample else {
            panic!("another sample");
        };
        assert!(position.position.si().iter().all(|number| number.is_nan()));
    }
}

#[test]
fn without_a_source_its_status_is_empty() {
    let status = message::OutsideStatus::new(Micros(5), &Status::default());
    let empty = message::OutsideStatus {
        time_us: 5,
        position_source: None,
        gnss: None,
        aids: [None; message::MOST_AIDS],
        receivers_left_out_us: [None; message::MOST_RECEIVERS],
    };
    assert_eq!(status, empty);
    let one_left_out = status.with_receivers_left_out([None, Some(Micros(4)), None]);
    assert_eq!(one_left_out.receivers_left_out_us, [None, Some(4), None]);
}

#[test]
fn the_status_says_which_source_leads() {
    let source = |number| PositionSource::Outside(SourceId(number));
    let cases = [
        (
            PositionSource::Gnss,
            GnssUse::InUse,
            message::PositionSource::Gnss,
            message::GnssUse::InUse,
        ),
        (
            source(0),
            GnssUse::InReserve,
            message::PositionSource::Outside(0),
            message::GnssUse::InReserve,
        ),
        (
            source(9),
            GnssUse::Doubted,
            message::PositionSource::Outside(9),
            message::GnssUse::Doubted,
        ),
        (
            source(255),
            GnssUse::LeftOut,
            message::PositionSource::Outside(255),
            message::GnssUse::LeftOut,
        ),
    ];
    for (leader, gnss, expected_leader, expected_gnss) in cases {
        let status = Status {
            position_source: Some(leader),
            gnss: Some(gnss),
            ..Status::default()
        };
        let sent = message::OutsideStatus::new(Micros(5), &status);
        assert_eq!(
            (sent.position_source, sent.gnss),
            (Some(expected_leader), Some(expected_gnss))
        );
    }
}
