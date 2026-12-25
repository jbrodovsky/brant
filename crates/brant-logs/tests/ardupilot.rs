//! What is read of ArduPilot's logs.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use std::path::PathBuf;

use brant_examples::logs::DataFlashWriter;
use brant_logs::{Autopilot, EventKind, Flight, Measurement, State, read_flight};

fn read(name: &str, bytes: &[u8]) -> Flight {
    let path = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(name);
    std::fs::write(&path, bytes).unwrap();
    read_flight(&path).unwrap()
}

/// 20 s with a take-off at 5 s, and a glitch of GNSS from 10 s to 12 s, after which the position jumps by 30 m.
fn log() -> Vec<u8> {
    let mut log = DataFlashWriter::new();
    log.parameter("EK3_POS_I_GATE", 500.0);
    log.parameter("GPS1_DELAY_MS", 200.0);
    let mut words = b"ArduCopter V4.6.0 (1234abcd)".to_vec();
    words.resize(64, 0);
    log.message("MSG", "Z", "Message", 1000, &words);
    for count in 0..200_u32 {
        let time_us = u64::from(count) * 100_000;
        if count == 50 {
            log.message("EV", "B", "Id", time_us, &[28]);
        }
        if count == 105 {
            log.message("ERR", "BB", "Subsys,ECode", time_us, &[11, 2]);
        }
        let ratio: i16 = if (100..120).contains(&count) { 300 } else { 10 };
        let offset: f32 = if count >= 120 { 30.0 } else { 0.0 };
        let status = [
            [0].as_slice(),
            &10_i16.to_le_bytes(),
            &ratio.to_le_bytes(),
            &offset.to_le_bytes(),
            &0_f32.to_le_bytes(),
            &[0],
        ];
        log.message("XKF4", "BccffB", "C,SV,SP,OFN,OFE,PI", time_us, &status.concat());
        let fix = [
            [0, 3].as_slice(),
            &400_000_000_i32.to_le_bytes(),
            &(-750_000_000_i32).to_le_bytes(),
            &10_f32.to_le_bytes(),
            &90_f32.to_le_bytes(),
            &(-1_f32).to_le_bytes(),
        ];
        log.message("GPS", "BBLLfff", "I,Status,Lat,Lng,Spd,GCrs,VZ", time_us, &fix.concat());
        log.message(
            "VIBE",
            "BfffI",
            "IMU,VibeX,VibeY,VibeZ,Clip",
            time_us,
            &[
                [0].as_slice(),
                &[5_f32, 7.0, 6.0].map(f32::to_le_bytes).concat(),
                &count.to_le_bytes(),
            ]
            .concat(),
        );
        log.floats("CTUN", "ThO", time_us, &[0.4]);
    }
    log.finish()
}

#[test]
fn a_flight_with_a_glitch() {
    let flight = read("glitch.bin", &log());
    assert_eq!(flight.autopilot, Autopilot::ArduPilot);
    assert_eq!(flight.version.as_deref(), Some("ArduCopter V4.6.0 (1234abcd)"));
    assert_eq!(flight.airborne.as_ref().unwrap()[0].start, 5.0);

    let position = flight
        .innovations
        .iter()
        .find(|innovations| innovations.measurement == Measurement::GnssPosition)
        .unwrap();
    // The ratio of 3 is of the gate, which is 5 standard deviations.
    assert!(!position.has_sign);
    assert!((position.normalized.at(11.0, 1.0).unwrap() - 15.0).abs() < 1e-6);
    let refusals = flight
        .refusals
        .iter()
        .find(|refusals| refusals.measurement == Measurement::GnssPosition)
        .unwrap();
    assert_eq!(refusals.refused.numbers().iter().sum::<f64>(), 20.0);

    let kinds: Vec<EventKind> = flight.events.iter().map(|event| event.kind).collect();
    let jump = EventKind::Reset {
        of: State::HorizontalPosition,
        by: 30.0,
    };
    assert_eq!(kinds, [EventKind::Fault, jump]);
}

#[test]
fn units_are_those_of_the_flight() {
    let flight = read("units.bin", &log());
    let fix = flight.gnss[0][0];
    assert_eq!(fix.place_deg, Some([40.0, -75.0]));
    let [north, east, down] = fix.velocity.unwrap();
    assert!(north.abs() < 1e-6 && (east - 10.0).abs() < 1e-6 && (down + 1.0).abs() < 1e-6);
    assert_eq!(flight.gnss_delay.unwrap().delay, 0.2);
    assert_eq!(flight.vibrations[0].level.numbers()[0], 7.0);
    assert_eq!(flight.vibrations[0].clipped.numbers().last(), Some(&199.0));
}

#[test]
fn no_file_makes_the_reader_panic() {
    let whole = log();
    let path = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("damaged.bin");
    let start = &whole[..6000];
    for place in (0..start.len()).step_by(11) {
        let mut damaged = start.to_vec();
        damaged[place] ^= 0xA5;
        std::fs::write(&path, &damaged).unwrap();
        read_flight(&path).ok();
    }
}

#[test]
fn damage_is_passed_over() {
    let mut damaged = log();
    let middle = damaged.len() / 2;
    damaged[middle..middle + 100].fill(0);
    let flight = read("holes.bin", &damaged);
    assert!((50..500).contains(&flight.damage.skipped_bytes), "{:?}", flight.damage);
    assert!(flight.logged.end > 19.0);
}
