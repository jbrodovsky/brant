//! Logs of PX4 and ArduPilot turned into ones for `strapdown replay`, and replayed.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use std::path::{Path, PathBuf};

use brant::logs::{Conversion, ConvertError, convert};
use brant_examples::logs::{DataFlashWriter, UlogWriter};
use strapdown::uom::si::{angle, length, magnetic_flux_density, pressure, velocity};
use strapdown::{FixVelocity, Geodetic, GnssFix, Micros, SensorSample, StartState};
use strapdown_cli::config::{EstimatorConfig, EstimatorKind, Output, ReplayConfig, Source};
use strapdown_cli::log::{LogItem, LogReader};
use strapdown_cli::replay;

/// How fast the vehicle flies, in m/s.
const SPEED: f64 = 10.0;
/// The length of a degree of latitude at the place of the flight, in m.
const DEGREE: f64 = 111_035.0;
/// Gravity there, in m/s².
const GRAVITY: f64 = 9.7986;
/// The delay of the receiver, in seconds.
const DELAY: f64 = 0.11;

/// Writes `bytes` to a file, and gives its path and that of a log beside it.
fn paths(name: &str, bytes: &[u8]) -> (PathBuf, PathBuf) {
    let log = Path::new(env!("CARGO_TARGET_TMPDIR")).join(name);
    std::fs::write(&log, bytes).unwrap();
    let output = log.with_extension("mcap");
    let _ = std::fs::remove_file(&output);
    (log, output)
}

/// The latitude at `time` of a vehicle that flies north.
fn latitude(time: f64) -> f64 {
    40.0 + SPEED * time / DEGREE
}

/// The times from 0 to `end` seconds, `rate` times a second, in microseconds and in seconds.
fn every(rate: u32, end: u32) -> impl Iterator<Item = (u64, f64)> {
    let count = rate.saturating_mul(end);
    let step = 1_000_000_u64.checked_div(u64::from(rate)).unwrap();
    (0..count).map(move |count| {
        (
            u64::from(count).saturating_mul(step),
            f64::from(count) / f64::from(rate),
        )
    })
}

/// A log of PX4: 60 s straight to the north, in the air from 10 s on. The IMU has data where `is_logged`.
fn px4(is_logged: impl Fn(f64) -> bool, ellipsoidal: f64) -> Vec<u8> {
    let mut log = px4_without_flight(is_logged, ellipsoidal, every(20, 60));
    let landed = |(time_us, time): (u64, f64)| (time_us, vec![f64::from(u8::from(time < 10.0))]);
    log.topic("vehicle_land_detected", &["landed"], every(1, 60).map(landed));
    log.finish()
}

/// The same, but it doesn't say when the vehicle was in the air. It has an attitude at each of these `times`.
fn px4_without_flight(
    is_logged: impl Fn(f64) -> bool,
    ellipsoidal: f64,
    times: impl Iterator<Item = (u64, f64)>,
) -> UlogWriter {
    px4_with_receiver(is_logged, ellipsoidal, times, |_| [1.0, 1.5, 0.2, 1.0])
}

/// The same, with a receiver that states this at each time in seconds: its horizontal and vertical accuracy, that of its
/// velocity, and whether the velocity is valid.
fn px4_with_receiver(
    is_logged: impl Fn(f64) -> bool,
    ellipsoidal: f64,
    times: impl Iterator<Item = (u64, f64)>,
    stated: impl Fn(f64) -> [f64; 4],
) -> UlogWriter {
    let mut log = UlogWriter::new([1, 16, 0, 255]);
    log.parameter("EKF2_GPS_DELAY", 110);
    let fields = [
        "gyro_rad[0]",
        "gyro_rad[1]",
        "gyro_rad[2]",
        "accelerometer_m_s2[0]",
        "accelerometer_m_s2[1]",
        "accelerometer_m_s2[2]",
    ];
    let imu = every(200, 60)
        .filter(|(_, time)| is_logged(*time))
        .map(|(time_us, _)| (time_us, vec![0.0, 0.0, 0.0, 0.0, 0.0, -GRAVITY]));
    log.topic("sensor_combined", &fields, imu);
    let level = times.map(|(time_us, _)| (time_us, vec![1.0, 0.0, 0.0, 0.0]));
    log.topic("vehicle_attitude", &["q[0]", "q[1]", "q[2]", "q[3]"], level);
    let fields = [
        "fix_type",
        "latitude_deg",
        "longitude_deg",
        "altitude_msl_m",
        "altitude_ellipsoid_m",
        "vel_n_m_s",
        "vel_e_m_s",
        "vel_d_m_s",
        "eph",
        "epv",
        "s_variance_m_s",
        "vel_ned_valid",
    ];
    let fix = |(time_us, time): (u64, f64)| {
        let place = latitude(time - DELAY);
        let fix = [3.0, place, -75.0, 100.0, ellipsoidal, SPEED, 0.0, 0.0];
        (time_us, [&fix[..], &stated(time)].concat())
    };
    log.topic("vehicle_gps_position", &fields, every(5, 60).map(fix));
    log
}

/// The items of the log at `path`.
fn items(path: &Path) -> Vec<LogItem> {
    let records = LogReader::open(path).unwrap();
    records.map(|record| record.unwrap().item).collect()
}

fn starts(items: &[LogItem]) -> Vec<StartState> {
    let start = |item: &LogItem| match item {
        LogItem::Start(start) => Some(*start),
        _ => None,
    };
    items.iter().filter_map(start).collect()
}

fn converted(name: &str, bytes: &[u8]) -> (Conversion, PathBuf) {
    let (log, output) = paths(name, bytes);
    (convert(&log, &output, None).unwrap(), output)
}

#[test]
fn a_filter_follows_the_flight() {
    let (conversion, output) = converted("whole.ulg", &px4(|_| true, 65.0));
    assert!((conversion.imu_rate - 200.0).abs() < 1e-6);
    assert_eq!(conversion.delay_parameter.as_deref(), Some("EKF2_GPS_DELAY"));
    assert!(conversion.has_ellipsoidal_heights);

    let items = items(&output);
    let [start] = starts(&items)[..] else {
        panic!("one start");
    };
    // The first fix that was measured at most 2 s before the take-off came at 8.2 s.
    assert_eq!(start.time, Micros(8_090_000));
    let place = Geodetic::from_ecef(&start.position).unwrap();
    assert!((place.height().get::<length::meter>() - 65.0).abs() < 1e-3);
    assert!((place.latitude().get::<angle::degree>() - latitude(8.09)).abs() < 1e-9);
    let along_north = place.ned_to_ecef().inverse() * start.velocity;
    assert!((along_north.get::<velocity::meter_per_second>().x - SPEED).abs() < 1e-9);

    let folder = output.with_extension("replay");
    let summaries = replay::run(&ReplayConfig {
        parts: None,
        withhold: None,
        corrupt: None,
        source: Source::Recording {
            path: output,
            date: None,
            align: false,
        },
        estimator: vec![EstimatorConfig::new(EstimatorKind::Ekf)],
        output: Output::new(folder.clone()),
    })
    .unwrap();
    // A fix that is put at the wrong time is 1.1 m off, which its velocity doesn't show.
    assert_eq!(summaries[0].counts.rejected, 0);
    assert!(summaries[0].position_nis_per_degree_of_freedom < 0.01);
    let last = self::items(&folder.join("replay.mcap"))
        .into_iter()
        .rev()
        .find_map(|item| match item {
            LogItem::Solution { solution, .. } => Some(solution),
            _ => None,
        });
    let last = last.unwrap();
    let place = Geodetic::from_ecef(&last.position).unwrap();
    let off = (place.latitude().get::<angle::degree>() - latitude(last.time.as_seconds())) * DEGREE;
    assert!(off.abs() < 0.3, "{off} m");
}

#[test]
fn holes_are_gaps_or_new_starts() {
    let is_logged = |time: f64| !(20.0..20.5).contains(&time) && !(30.0..33.0).contains(&time);
    let (conversion, output) = converted("holes.ulg", &px4(is_logged, 0.0));
    assert_eq!((conversion.summary.gaps, conversion.summary.segments), (1, 2));
    assert!(!conversion.has_ellipsoidal_heights, "0 stands for one that isn't known");
    let items = items(&output);
    let [_, second] = starts(&items)[..] else {
        panic!("two starts");
    };
    assert!((33.0..33.3).contains(&second.time.as_seconds()));
    let gap = items.iter().find_map(|item| match item {
        LogItem::Event(event) => match event.sample {
            SensorSample::ImuGap { until } => Some((event.measured_at, until)),
            _ => None,
        },
        _ => None,
    });
    assert_eq!(gap, Some((Micros(19_995_000), Micros(20_500_000))));
    // A filter takes everything in the order of time.
    let times: Vec<Micros> = items
        .iter()
        .filter_map(|item| match item {
            LogItem::Event(event) => Some(event.available_at),
            _ => None,
        })
        .collect();
    assert!(times.is_sorted());
}

#[test]
fn a_fix_from_before_the_time_began_is_dropped() {
    let log = px4_without_flight(|_| true, 65.0, every(20, 60)).finish();
    let (conversion, output) = converted("early.ulg", &log);
    // The first fix came at 0 s, so it was measured 0.11 s before that. The second one was measured at 0.09 s.
    let start = starts(&items(&output))[0];
    assert_eq!(start.time, Micros(90_000));
    let place = Geodetic::from_ecef(&start.position).unwrap();
    assert!((place.latitude().get::<angle::degree>() - latitude(0.09)).abs() < 1e-9);
    assert_eq!(conversion.summary.dropped_fixes, 1);
}

#[test]
fn attitudes_may_be_out_of_order() {
    let late_first = every(20, 60)
        .filter(|(_, time)| *time >= 20.0)
        .chain(every(20, 60).filter(|(_, time)| *time < 20.0));
    let log = px4_without_flight(|time| time < 15.0, 65.0, late_first);
    let (conversion, _) = converted("unsorted.ulg", &log.finish_unsorted());
    assert_eq!(conversion.summary.segments, 1);
}

/// A log of ArduPilot over 20 s, with a fix each second. The first one has this `longitude` in degrees and `course`.
fn ardupilot_with_first_fix(longitude: i32, course: f32) -> Vec<u8> {
    ardupilot_writer(longitude, course).finish()
}

/// The same, to which more can be added.
fn ardupilot_writer(longitude: i32, course: f32) -> DataFlashWriter {
    let mut log = DataFlashWriter::new();
    for (time_us, time) in every(50, 20) {
        let imu = [0.0, 0.0, 0.0, 0.0, 0.0, -9.8];
        log.floats("IMU", "GyrX,GyrY,GyrZ,AccX,AccY,AccZ", time_us, &imu);
        log.floats("ATT", "Roll,Pitch,Yaw", time_us, &[0.0, 0.0, 270.0]);
        if time.fract() < 1e-9 {
            let (longitude, course) = if time < 0.5 { (longitude, course) } else { (-75, 270.0) };
            let place = [400_000_000, longitude.saturating_mul(10_000_000)].map(i32::to_le_bytes);
            let motion = [100_f32, 5.0, course, 0.0].map(f32::to_le_bytes);
            let fix = [[0, 3].as_slice(), &place.concat(), &motion.concat()].concat();
            log.message("GPS", "BBLLffff", "I,Status,Lat,Lng,Alt,Spd,GCrs,VZ", time_us, &fix);
        }
    }
    log
}

#[test]
fn a_filter_does_not_start_from_a_fix_that_makes_no_sense() {
    for (name, longitude, course) in [
        ("no_course.bin", -75, f32::NAN),
        ("endless_course.bin", -75, f32::INFINITY),
        ("off_the_earth.bin", 200, 270.0),
    ] {
        let (_, output) = converted(name, &ardupilot_with_first_fix(longitude, course));
        let start = starts(&items(&output))[0];
        assert_eq!(start.time, Micros(1_000_000), "{name}");
    }
}

#[test]
fn a_log_of_ardupilot() {
    // To the west, like the nose.
    let (conversion, output) = converted("ardupilot.bin", &ardupilot_with_first_fix(-75, 270.0));
    assert!(!conversion.has_ellipsoidal_heights);
    assert_eq!(
        (conversion.gnss_delay, conversion.delay_parameter.as_deref()),
        (0.0, None)
    );
    assert!(conversion.to_string().contains("only 50 Hz"));
    let start = starts(&items(&output))[0];
    let to_ned = Geodetic::from_ecef(&start.position).unwrap().ned_to_ecef().inverse();
    let heading = (to_ned * start.attitude).roll_pitch_heading().heading;
    assert!((heading.get::<angle::degree>() + 90.0).abs() < 1e-3);
    let east = (to_ned * start.velocity).get::<velocity::meter_per_second>().y;
    assert!((east + 5.0).abs() < 1e-4);
}

#[test]
fn what_cannot_be_converted_is_refused_and_leaves_no_file() {
    let (log, output) = paths("no_imu.ulg", &px4(|_| false, 0.0));
    assert!(matches!(convert(&log, &output, None), Err(ConvertError::NoImu(_))));
    let (log, output) = paths("no_start.ulg", &px4(|time| time < 5.0, 0.0));
    assert!(matches!(convert(&log, &output, None), Err(ConvertError::NoStart(_))));
    assert!(!output.exists());

    let (log, output) = paths("delay.ulg", &px4(|_| true, 0.0));
    for delay in [-0.1, 110.0, f64::NAN] {
        assert!(matches!(
            convert(&log, &output, Some(delay)),
            Err(ConvertError::Delay(_))
        ));
    }
    assert!(
        matches!(convert(&log, &log, None), Err(ConvertError::Write(_))),
        "it is the log"
    );
    let conversion = convert(&log, &output, Some(0.2)).unwrap();
    assert_eq!((conversion.gnss_delay, conversion.delay_parameter), (0.2, None));
    let again = output.with_extension("again.mcap");
    assert!(matches!(
        convert(&output, &again, None),
        Err(ConvertError::IsConverted(_))
    ));
}

#[test]
fn no_damage_makes_the_converter_panic() {
    let whole = px4(|_| true, 65.0);
    let mut state = 1_u32;
    for round in 0..40 {
        let mut damaged = whole.clone();
        for _ in 0..200 {
            state = state.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let place = state as usize % damaged.len();
            damaged[place] ^= (state >> 24) as u8;
        }
        damaged[..7].copy_from_slice(&whole[..7]);
        let (log, output) = paths(&format!("damaged-{round}.ulg"), &damaged);
        // Whether it can be converted doesn't matter here.
        let _ = convert(&log, &output, None);
    }
}

/// The samples in `items` of any sensor but the IMU and GNSS, with their times.
fn aiding(items: &[LogItem]) -> Vec<(Micros, SensorSample)> {
    let sample = |item: &LogItem| match item {
        LogItem::Event(event) => match event.sample {
            SensorSample::Baro(_) | SensorSample::Mag(_) | SensorSample::Airspeed(_) => {
                Some((event.measured_at, event.sample))
            }
            _ => None,
        },
        _ => None,
    };
    items.iter().filter_map(sample).collect()
}

#[test]
fn the_other_sensors_of_px4() {
    let mut log = px4_without_flight(|_| true, 65.0, every(20, 60));
    // Both were measured 5 ms before they were sent. The time of a row is that of sending.
    let sampled = |time_us: u64| time_us.saturating_sub(5_000) as f64;
    let pressures = every(5, 60).map(|(time_us, _)| (time_us, vec![sampled(time_us), 101_325.0]));
    log.topic("vehicle_air_data", &["timestamp_sample", "baro_pressure_pa"], pressures);
    let axes = ["magnetometer_ga[0]", "magnetometer_ga[1]", "magnetometer_ga[2]"];
    let fields = every(2, 60).map(|(time_us, _)| (time_us, vec![sampled(time_us), 0.2, -0.05, 0.45]));
    log.topic(
        "vehicle_magnetometer",
        &[&["timestamp_sample"], &axes[..]].concat(),
        fields,
    );
    // From 30 s on, the airspeed is the ground speed less the wind.
    let airspeeds = every(5, 60).map(|(time_us, time)| (time_us, vec![if time < 30.0 { 1.0 } else { 0.0 }, 20.0]));
    let fields = ["airspeed_source", "calibrated_airspeed_m_s"];
    log.topic("airspeed_validated", &fields, airspeeds);

    let (conversion, output) = converted("sensors.ulg", &log.finish());
    let words = conversion.to_string();
    for line in [
        "barometer samples: 299 at 5 Hz",
        "magnetometer samples: 119 at 2 Hz",
        "airspeed samples: 149 at 5 Hz",
    ] {
        assert!(words.contains(line), "{line} isn't in\n{words}");
    }
    let samples = aiding(&items(&output));
    assert!(samples.is_sorted_by_key(|(time, _)| *time));
    let first = |is_sensor: fn(&SensorSample) -> bool| *samples.iter().find(|(_, sample)| is_sensor(sample)).unwrap();
    let (time, SensorSample::Baro(sample)) = first(|sample| matches!(sample, SensorSample::Baro(_))) else {
        panic!("a pressure");
    };
    assert_eq!(time.0 % 200_000, 195_000);
    assert!((sample.pressure.get::<pressure::pascal>() - 101_325.0).abs() < 1e-6);
    let (time, SensorSample::Mag(sample)) = first(|sample| matches!(sample, SensorSample::Mag(_))) else {
        panic!("a field");
    };
    assert_eq!(time.0 % 500_000, 495_000);
    let field = sample.field.get::<magnetic_flux_density::microtesla>();
    assert!((field.x - 20.0).abs() < 1e-3 && (field.y + 5.0).abs() < 1e-3 && (field.z - 45.0).abs() < 1e-3);
    let (_, SensorSample::Airspeed(sample)) = first(|sample| matches!(sample, SensorSample::Airspeed(_))) else {
        panic!("an airspeed");
    };
    // Half of 1.225 kg/m³ times the square of 20 m/s.
    assert!((sample.dynamic_pressure.get::<pressure::pascal>() - 245.0).abs() < 1e-6);
}

#[test]
fn raw_airspeeds_are_used_if_px4_checks_none() {
    let mut log = px4_without_flight(|_| true, 65.0, every(20, 60));
    let airspeeds = every(1, 60).map(|(time_us, _)| (time_us, vec![20.0]));
    log.topic("airspeed", &["indicated_airspeed_m_s"], airspeeds);
    let (conversion, _) = converted("raw_airspeed.ulg", &log.finish());
    assert!(conversion.airspeed.samples > 55);
    assert_eq!(conversion.barometer.samples, 0);
}

#[test]
fn the_other_sensors_of_ardupilot() {
    let mut log = ardupilot_writer(-75, 270.0);
    for (time_us, _) in every(10, 20) {
        log.floats("BARO", "Press", time_us, &[95_000.0]);
        log.floats("MAG", "MagX,MagY,MagZ", time_us, &[200.0, -50.0, 450.0]);
        log.floats("ARSP", "Airspeed", time_us, &[20.0]);
    }
    let (conversion, output) = converted("ardupilot_sensors.bin", &log.finish());
    for count in [conversion.barometer, conversion.magnetometer, conversion.airspeed] {
        assert!(count.samples > 190 && (count.rate - 10.0).abs() < 1e-6, "{count}");
    }
    let field = aiding(&items(&output)).iter().find_map(|(_, sample)| match sample {
        SensorSample::Mag(sample) => Some(sample.field.get::<magnetic_flux_density::microtesla>()),
        _ => None,
    });
    assert!((field.unwrap().x - 20.0).abs() < 1e-3);
}

/// The fixes among `items`.
fn fixes(items: &[LogItem]) -> Vec<GnssFix> {
    timed_fixes(items).into_iter().map(|(_, fix)| fix).collect()
}

/// The fixes, each with the time at which it was measured.
fn timed_fixes(items: &[LogItem]) -> Vec<(Micros, GnssFix)> {
    let fix = |item: &LogItem| match item {
        LogItem::Event(event) => match event.sample {
            SensorSample::Gnss(fix) => Some((event.measured_at, fix)),
            _ => None,
        },
        _ => None,
    };
    items.iter().filter_map(fix).collect()
}

#[test]
fn a_receiver_that_states_no_accuracy_is_an_ordinary_one() {
    let log = px4_with_receiver(|_| true, 65.0, every(20, 60), |_| [0.0, 0.0, 0.0, 1.0]);
    let (_, output) = converted("unstated.ulg", &log.finish());
    let fixes = fixes(&items(&output));
    assert!(fixes.len() > 200);
    for fix in fixes {
        let [north, east, down] = fix.position_covariance.standard_deviations::<length::meter>();
        for (deviation, expected) in [(north, 2.5), (east, 2.5), (down, 5.0)] {
            assert!((deviation - expected).abs() < 1e-9, "{deviation}");
        }
        let FixVelocity::Full { covariance, .. } = fix.velocity else {
            panic!("a velocity");
        };
        let deviations = covariance.standard_deviations::<velocity::meter_per_second>();
        assert!(deviations.iter().all(|deviation| (deviation - 0.5).abs() < 1e-9));
    }
}

#[test]
fn a_velocity_that_px4_calls_invalid_is_left_out() {
    let is_valid = |time: f64| time < 30.0;
    let log = px4_with_receiver(
        |_| true,
        65.0,
        every(20, 60),
        |time| [1.0, 1.5, 0.2, f64::from(u8::from(is_valid(time)))],
    );
    let (_, output) = converted("invalid_velocity.ulg", &log.finish());
    let mut counts = [0; 2];
    for (time, fix) in timed_fixes(&items(&output)) {
        let has_velocity = fix.velocity != FixVelocity::None;
        // The autopilot logged a fix when it got it.
        assert_eq!(has_velocity, is_valid(time.as_seconds() + DELAY), "at {time:?}");
        counts[usize::from(has_velocity)] += 1;
    }
    // Five a second, in both halves of the flight, less its beginning.
    assert!(counts.iter().all(|count| (120..=150).contains(count)), "{counts:?}");
}

/// A log of ArduPilot whose barometer and magnetometer say when they took each sample: `age_us` before its row was
/// written. In 32 bits, as in a real log.
fn ardupilot_with_sample_times(age_us: impl Fn(u64) -> [u64; 2]) -> Vec<u8> {
    let mut log = ardupilot_writer(-75, 270.0);
    for (time_us, _) in every(10, 20) {
        let [baro_age, mag_age] = age_us(time_us);
        let baro_ms = u32::try_from(time_us.saturating_sub(baro_age) / 1000).unwrap();
        let mag_us = u32::try_from(time_us.saturating_sub(mag_age)).unwrap();
        let baro = [95_000.0_f32.to_le_bytes(), baro_ms.to_le_bytes()].concat();
        log.message("BARO", "fI", "Press,SMS", time_us, &baro);
        let field = 200.0_f32.to_le_bytes();
        let mag = [field, field, field, mag_us.to_le_bytes()].concat();
        log.message("MAG", "fffI", "MagX,MagY,MagZ,S", time_us, &mag);
    }
    log.finish()
}

/// When the last sample of the barometer and of the magnetometer was taken, in the log `bytes` once it is converted.
fn last_samples(name: &str, bytes: &[u8]) -> [u64; 2] {
    let (_, output) = converted(name, bytes);
    let samples = aiding(&items(&output));
    let last = |is_it: fn(&SensorSample) -> bool| {
        let sample = samples.iter().rfind(|(_, sample)| is_it(sample));
        sample.unwrap().0.0
    };
    [
        last(|sample| matches!(sample, SensorSample::Baro(_))),
        last(|sample| matches!(sample, SensorSample::Mag(_))),
    ]
}

#[test]
fn ardupilot_samples_are_at_the_times_at_which_they_were_taken() {
    let fresh = last_samples("ardupilot_fresh.bin", &ardupilot_with_sample_times(|_| [0, 0]));
    let old = last_samples("ardupilot_old.bin", &ardupilot_with_sample_times(|_| [50_000, 7000]));
    assert_eq!(old, [fresh[0] - 50_000, fresh[1] - 7000]);
}

#[test]
fn an_ardupilot_sample_that_says_no_time_is_at_that_of_its_row() {
    let fresh = last_samples("ardupilot_fresh_too.bin", &ardupilot_with_sample_times(|_| [0, 0]));
    // The time is then 0.
    let never = last_samples(
        "ardupilot_never.bin",
        &ardupilot_with_sample_times(|time_us| [time_us; 2]),
    );
    assert_eq!(never, fresh);
}
