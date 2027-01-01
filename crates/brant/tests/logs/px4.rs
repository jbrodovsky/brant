//! What is read of PX4's logs, whose names changed between releases.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use std::path::PathBuf;

use brant::logs::{Autopilot, EventKind, Flight, Measurement, ReadError, State, read_flight};
use brant_examples::logs::{Fault, UlogWriter, px4_log};

fn read(name: &str, bytes: &[u8]) -> Result<Flight, ReadError> {
    let path = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(name);
    std::fs::write(&path, bytes).unwrap();
    read_flight(&path)
}

/// Rows with the same numbers, but for the first one, which counts up. Ten a second.
fn rows(numbers: &[f64]) -> Vec<(u64, Vec<f64>)> {
    let row = |count: u32| {
        let mut row = numbers.to_vec();
        row[0] += f64::from(count) * 1e-3;
        (u64::from(count) * 100_000, row)
    };
    (0..100).map(row).collect()
}

#[test]
fn a_whole_flight() {
    let flight = read("whole.ulg", &px4_log(Fault::GnssJump, 1)).unwrap();
    assert_eq!(flight.autopilot, Autopilot::Px4);
    assert_eq!(flight.version.as_deref(), Some("1.16.0"));
    let airborne = flight.airborne.unwrap();
    assert_eq!((airborne[0].start, airborne[0].end), (10.0, 130.0));
    assert_eq!(flight.innovations.len(), 9);
    let resets: Vec<EventKind> = flight.events.iter().map(|event| event.kind).collect();
    assert_eq!(
        resets,
        [EventKind::Reset {
            of: State::HorizontalPosition,
            by: 60.0
        }]
    );
    assert_eq!(flight.gnss[0].len(), 700);
    assert_eq!(flight.gnss_delay.unwrap().delay, 0.11);
    assert_eq!(flight.damage, brant::logs::Damage::default());
}

#[test]
fn innovations_of_every_release() {
    let mut oldest = UlogWriter::new([1, 10, 0, 255]);
    oldest.topic(
        "ekf2_innovations",
        &["vel_pos_innov[3]", "vel_pos_innov_var[3]"],
        rows(&[2.0, 4.0]),
    );
    let mut older = UlogWriter::new([1, 12, 0, 255]);
    older.topic("estimator_innovations", &["gps_hpos[0]"], rows(&[2.0]));
    let constant = |number: f64| rows(&[0.0, number]);
    older.topic("estimator_innovation_variances", &["x", "gps_hpos[0]"], constant(4.0));
    older.topic("estimator_innovation_test_ratios", &["x", "gps_hpos[0]"], constant(1.5));
    let mut newest = UlogWriter::new([1, 17, 0, 255]);
    let fields = [
        "innovation[0]",
        "innovation_variance[0]",
        "innovation_rejected",
        "fused",
    ];
    newest.topic("estimator_aid_src_gnss_pos", &fields, rows(&[2.0, 4.0, 1.0, 0.0]));

    for (name, log) in [("oldest", oldest), ("older", older), ("newest", newest)] {
        let flight = read(&format!("{name}.ulg"), &log.finish()).unwrap();
        let [north] = flight.innovations.as_slice() else {
            panic!("{name}: {:?}", flight.innovations.len());
        };
        assert_eq!((north.measurement, north.axis), (Measurement::GnssPosition, "north"));
        assert_eq!(north.raw.numbers()[0], 2.0);
        assert_eq!(north.normalized.numbers()[0], 1.0);
        if name != "oldest" {
            assert!(
                flight.refusals[0]
                    .refused
                    .numbers()
                    .iter()
                    .all(|refused| *refused > 0.0)
            );
        }
    }
}

#[test]
fn fixes_of_every_release() {
    let old = ["lat", "lon", "alt", "vel_n_m_s", "vel_e_m_s", "vel_d_m_s", "fix_type"];
    let new = [
        "receiver.latitude",
        "receiver.longitude",
        "receiver.altitude_msl",
        "receiver.vel_north",
        "receiver.vel_east",
        "receiver.vel_down",
        "receiver.fix_type",
    ];
    let cases = [
        ("vehicle_gps_position", old, [4e8, 1e8, 5e4, 1.0, 2.0, 3.0, 3.0]),
        ("vehicle_gnss", new, [40.0, 10.0, 50.0, 1.0, 2.0, 3.0, 3.0]),
    ];
    for (topic, fields, numbers) in cases {
        let mut log = UlogWriter::new([1, 13, 0, 255]);
        log.topic(topic, &fields, [(0, numbers.to_vec())]);
        let fix = read(&format!("{topic}.ulg"), &log.finish()).unwrap().gnss[0][0];
        assert!(fix.is_3d);
        let [latitude, longitude] = fix.place_deg.unwrap();
        assert!((latitude - 40.0).abs() < 1e-9 && (longitude - 10.0).abs() < 1e-9);
        assert!((fix.height.unwrap() - 50.0).abs() < 1e-9);
        assert_eq!(fix.velocity, Some([1.0, 2.0, 3.0]));
    }
}

#[test]
fn the_vibration_of_old_releases_has_another_unit() {
    for (release, count) in [([1, 12, 3, 255], 0), ([1, 13, 0, 255], 100)] {
        let mut log = UlogWriter::new(release);
        log.topic("vehicle_imu_status", &["accel_vibration_metric"], rows(&[3.0]));
        let flight = read(&format!("vibration-{count}.ulg"), &log.finish()).unwrap();
        assert_eq!(flight.vibrations[0].level.len(), count);
    }
}

#[test]
fn the_vibration_that_an_old_release_does_not_log_is_computed() {
    let mut log = UlogWriter::new([1, 9, 0, 255]);
    let shaken = (0..1000_u64).map(|count| {
        let side = if count % 2 == 0 { 1.5 } else { -1.5 };
        (count * 4_000, vec![side, 0.0, -9.81 + side])
    });
    let axes = [
        "accelerometer_m_s2[0]",
        "accelerometer_m_s2[1]",
        "accelerometer_m_s2[2]",
    ];
    log.topic("sensor_combined", &axes, shaken);
    let flight = read("computed-vibration.ulg", &log.finish()).unwrap();
    let levels = flight.computed_vibration.numbers();
    assert_eq!(levels.len(), 4);
    assert!(
        levels.iter().all(|level| (level - 18_f64.sqrt()).abs() < 1e-3),
        "{levels:?}"
    );
}

#[test]
fn a_shortened_log_gives_what_is_there() {
    let whole = px4_log(Fault::None, 1);
    let half = read("half.ulg", &whole[..whole.len() / 2 + 3]).unwrap();
    assert!(half.damage.cut_short);
    assert!((60.0..80.0).contains(&half.logged.end), "{:?}", half.logged);
}

#[test]
fn damage_in_the_middle_costs_little() {
    let mut damaged = px4_log(Fault::None, 1);
    let middle = damaged.len() / 2;
    damaged[middle..middle + 200].fill(0xFF);
    let flight = read("damaged.ulg", &damaged).unwrap();
    assert!((1..2000).contains(&flight.damage.skipped_bytes), "{:?}", flight.damage);
    assert!(flight.logged.end > 139.0);
    let imu = flight.streams.iter().find(|stream| stream.is_imu).unwrap();
    assert!(imu.times.len() > 27_900, "{}", imu.times.len());
}

#[test]
fn no_file_makes_the_reader_panic() {
    let whole = px4_log(Fault::None, 1);
    let start = &whole[..20_000];
    for place in (0..start.len()).step_by(37) {
        let mut damaged = start.to_vec();
        damaged[place] ^= 0xA5;
        read("flipped.ulg", &damaged).ok();
    }
    for length in (0..2000).step_by(7) {
        read("cut.ulg", &start[..length]).ok();
    }
}

#[test]
fn other_files_are_refused() {
    assert!(matches!(
        read("text.ulg", b"Hello"),
        Err(ReadError::UnknownFormat { .. })
    ));
    assert!(matches!(read("empty.ulg", b""), Err(ReadError::UnknownFormat { .. })));
    let nothing = UlogWriter::new([1, 16, 0, 255]).finish();
    assert!(matches!(read("nothing.ulg", &nothing), Err(ReadError::Empty { .. })));
    assert!(matches!(
        read_flight("no/such/file.ulg".as_ref()),
        Err(ReadError::Io { .. })
    ));
}

#[test]
fn a_gap_in_one_column_does_not_shift_the_others() {
    let mut log = UlogWriter::new([1, 17, 0, 255]);
    // The variance is 1 at first and 100 later. Two of its rows are no number.
    let row = |count: u32| {
        let variance = match count {
            3 | 4 => f64::NAN,
            0..50 => 1.0,
            _ => 100.0,
        };
        let innovation = 10.0 + f64::from(count) * 1e-3;
        (u64::from(count) * 100_000, vec![innovation, variance, 1.0])
    };
    let fields = ["innovation[0]", "innovation_variance[0]", "fused"];
    log.topic("estimator_aid_src_gnss_pos", &fields, (0..100).map(row));
    let flight = read("gap.ulg", &log.finish()).unwrap();
    let normalized = &flight.innovations[0].normalized;
    assert!((normalized.at(4.9, 1.0).unwrap() - 10.049).abs() < 1e-9);
    assert!((normalized.at(5.0, 1.0).unwrap() - 1.005).abs() < 1e-9);
}

#[test]
fn topics_with_other_times_belong_together_by_time() {
    let mut log = UlogWriter::new([1, 12, 0, 255]);
    let innovation = |count: u32| (u64::from(count) * 100_000, vec![10.0 + f64::from(count) * 1e-3; 2]);
    let fields = ["gps_hvel[0]", "gps_vvel"];
    log.topic("estimator_innovations", &fields, (0..100).map(innovation));
    // Half as many rows, a little later, and the variance rises after 5 s.
    let variance = |count: u32| {
        let variance = if count < 25 { 1.0 } else { 100.0 };
        (u64::from(count) * 200_000 + 7, vec![variance, variance])
    };
    log.topic("estimator_innovation_variances", &fields, (0..50).map(variance));
    // One of the two ratios has no number at first. The other is too large from 7 s on.
    let ratio = |count: u32| {
        let first = if count < 40 { f64::NAN } else { 0.1 };
        let second = if count < 70 { 0.1 } else { 2.0 };
        (u64::from(count) * 100_000, vec![first, second])
    };
    log.topic("estimator_innovation_test_ratios", &fields, (0..100).map(ratio));
    let flight = read("other_times.ulg", &log.finish()).unwrap();
    let normalized = &flight.innovations[0].normalized;
    assert!(normalized.at(4.5, 1.0).unwrap() > 9.9);
    assert!(normalized.at(9.0, 1.0).unwrap() < 1.1);
    let refused = &flight.refusals[0].refused;
    assert_eq!(refused.len(), 100);
    assert_eq!((refused.at(6.9, 1.0), refused.at(7.0, 1.0)), (Some(0.0), Some(1.0)));
}
