//! Logs written into one table for analysis.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use std::fs;
use std::path::{Path, PathBuf};

use brant::logs::{ExportError, export, read_flight};
use brant_examples::logs::{Fault, UlogWriter, px4_log};

/// Writes `bytes` to a log in a new folder, and gives its path and that of a table beside it.
fn paths(name: &str, bytes: &[u8]) -> (PathBuf, PathBuf) {
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join("export").join(name);
    let _ = fs::remove_dir_all(&folder);
    fs::create_dir_all(&folder).unwrap();
    let log = folder.join("flight.ulg");
    fs::write(&log, bytes).unwrap();
    (log, folder.join("flight.parquet"))
}

fn contains(bytes: &[u8], part: &[u8]) -> bool {
    bytes.windows(part.len()).any(|other| other == part)
}

#[test]
fn the_table_has_the_numbers_of_the_log() {
    let (log, output) = paths("whole", &px4_log(Fault::None, 1));
    fs::write(&output, "an older file").unwrap();
    let left_behind = output.with_extension("parquet.partial");
    fs::write(&left_behind, "from a program that was killed").unwrap();
    let export = export(&log, &output).unwrap();
    assert!(export.rows > export.signals);

    let table = fs::read(&output).unwrap();
    assert!(table.starts_with(b"PAR1") && table.ends_with(b"PAR1"));
    let flight = read_flight(&log).unwrap();
    let north = flight.velocity[0].numbers();
    assert_ne!(north, [0.0; 0]);
    let north: Vec<u8> = north.iter().flat_map(|number| number.to_le_bytes()).collect();
    assert!(contains(&table, &north), "the velocity to the north, as it is");
    for name in ["velocity.north", "innovation.gnss_position.north", "gnss.0.latitude"] {
        assert!(contains(&table, name.as_bytes()), "{name}");
    }
    assert!(left_behind.exists());
    let files = fs::read_dir(output.parent().unwrap()).unwrap().count();
    assert_eq!(files, 3, "nothing temporary of its own");
}

#[test]
fn what_the_imu_measured_is_in_it() {
    let mut log = UlogWriter::new([1, 16, 0, 255]);
    let fields = [
        "gyro_rad[0]",
        "gyro_rad[1]",
        "gyro_rad[2]",
        "accelerometer_m_s2[0]",
        "accelerometer_m_s2[1]",
        "accelerometer_m_s2[2]",
    ];
    let samples = (0..100_u64).map(|count| (count.saturating_mul(5000), vec![0.0, 0.0, 0.5, 0.0, 0.0, -9.75]));
    log.topic("sensor_combined", &fields, samples);
    log.topic("vehicle_local_position", &["vx", "vy", "vz", "z"], [(0, vec![0.0; 4])]);
    let (log, output) = paths("imu", &log.finish());
    export(&log, &output).unwrap();
    let table = fs::read(&output).unwrap();
    assert!(contains(&table, b"imu.force.z"));
    assert!(contains(&table, &(-9.75_f64).to_le_bytes().repeat(100)));
}

#[test]
fn a_log_is_not_replaced_by_its_table() {
    let (log, _) = paths("same", &px4_log(Fault::None, 1));
    let before = fs::read(&log).unwrap();
    assert!(matches!(export(&log, &log), Err(ExportError::SameFile(_))));
    assert_eq!(fs::read(&log).unwrap(), before);
}

#[test]
fn a_failed_export_leaves_nothing_behind() {
    let (log, output) = paths("failed", &px4_log(Fault::None, 1));
    fs::create_dir(&output).unwrap();
    assert!(matches!(export(&log, &output), Err(ExportError::Write(_))));
    assert_eq!(fs::read_dir(log.parent().unwrap()).unwrap().count(), 2);
}
