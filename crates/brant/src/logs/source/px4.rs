//! What PX4's topics mean, from release 1.6 on.
//!
//! PX4 has changed how it logs its estimator twice. Since 1.14, each kind of measurement has a topic that begins with
//! `estimator_aid_src_`. From 1.11 on, there are `estimator_innovations` and two topics like it. Before that, all of it
//! was in `ekf2_innovations`. The newest one that a log has is used.

use std::ops::RangeInclusive;

use strapdown::Micros;

use crate::logs::aiding::{AidingSample, Reading};
use crate::logs::flight::{
    Autopilot, Bias, BiasOf, Event, EventKind, Flight, GnssFix, Innovations, Measurement, Refusals, SetDelay, State,
    Threat, Vibration, spans_of,
};
use crate::logs::recording::{Attitude, ImuSample};
use crate::logs::series::Series;
use crate::logs::table::{Table, Tables};

use super::{imu_samples, is_code, length, logged, numbers, readings, stream};

/// The topics that are read.
pub(in crate::logs) const TOPICS: &[&str] = &[
    "actuator_controls_0",
    "airspeed",
    "airspeed_validated",
    "battery_status",
    "ekf2_innovations",
    "estimator_aid_src_airspeed",
    "estimator_aid_src_baro_hgt",
    "estimator_aid_src_ev_hgt",
    "estimator_aid_src_ev_pos",
    "estimator_aid_src_ev_vel",
    "estimator_aid_src_ev_yaw",
    "estimator_aid_src_gnss_hgt",
    "estimator_aid_src_gnss_pos",
    "estimator_aid_src_gnss_vel",
    "estimator_aid_src_gnss_yaw",
    "estimator_aid_src_mag",
    "estimator_aid_src_mag_heading",
    "estimator_aid_src_optical_flow",
    "estimator_aid_src_rng_hgt",
    "estimator_innovation_test_ratios",
    "estimator_innovation_variances",
    "estimator_innovations",
    "estimator_selector_status",
    "estimator_sensor_bias",
    "estimator_status",
    "estimator_status_flags",
    "sensor_combined",
    "sensor_gnss",
    "sensor_gps",
    "vehicle_air_data",
    "vehicle_attitude",
    "vehicle_gnss",
    "vehicle_gps_position",
    "vehicle_imu_status",
    "vehicle_land_detected",
    "vehicle_local_position",
    "vehicle_magnetometer",
    "vehicle_thrust_setpoint",
];

/// The longest time between two rows of the variances that still says what the variance was in between, in seconds. Some
/// logs have one row a second.
const SLOWEST: f64 = 3.0;
/// The numbers that stand for a real sensor as the source of an airspeed.
const AIRSPEED_SENSORS: RangeInclusive<f64> = 1.0..=3.0;
const HORIZONTAL: &[&str] = &["north", "east"];
const NED: &[&str] = &["north", "east", "down"];
const BODY: &[&str] = &["x", "y", "z"];
const ONE: &[&str] = &[""];

/// The topics of the kinds of measurement since 1.14, and their axes.
const AID_SOURCES: &[(&str, Measurement, &[&str])] = &[
    ("gnss_pos", Measurement::GnssPosition, HORIZONTAL),
    ("gnss_vel", Measurement::GnssVelocity, NED),
    ("gnss_hgt", Measurement::GnssHeight, ONE),
    ("gnss_yaw", Measurement::GnssHeading, ONE),
    ("baro_hgt", Measurement::BaroHeight, ONE),
    ("mag", Measurement::MagneticField, BODY),
    ("mag_heading", Measurement::MagneticHeading, ONE),
    ("airspeed", Measurement::Airspeed, ONE),
    ("rng_hgt", Measurement::RangeHeight, ONE),
    ("optical_flow", Measurement::OpticalFlow, BODY),
    ("ev_pos", Measurement::OutsidePosition, HORIZONTAL),
    ("ev_hgt", Measurement::OutsideHeight, ONE),
    ("ev_vel", Measurement::OutsideVelocity, NED),
    ("ev_yaw", Measurement::OutsideHeading, ONE),
];

/// One kind of innovation of the topics before 1.14: the field, the field with its test ratio, what it is, and its axis.
type OldField = (&'static str, &'static str, Measurement, &'static str);

/// The fields of `estimator_innovations`. All of an array have their test ratio in its first element.
const INNOVATIONS: &[OldField] = &[
    ("gps_hpos[0]", "gps_hpos[0]", Measurement::GnssPosition, "north"),
    ("gps_hpos[1]", "gps_hpos[0]", Measurement::GnssPosition, "east"),
    ("gps_hvel[0]", "gps_hvel[0]", Measurement::GnssVelocity, "north"),
    ("gps_hvel[1]", "gps_hvel[0]", Measurement::GnssVelocity, "east"),
    ("gps_vvel", "gps_vvel", Measurement::GnssVelocity, "down"),
    ("gps_vpos", "gps_vpos", Measurement::GnssHeight, ""),
    ("baro_vpos", "baro_vpos", Measurement::BaroHeight, ""),
    ("mag_field[0]", "mag_field[0]", Measurement::MagneticField, "x"),
    ("mag_field[1]", "mag_field[0]", Measurement::MagneticField, "y"),
    ("mag_field[2]", "mag_field[0]", Measurement::MagneticField, "z"),
    ("heading", "heading", Measurement::MagneticHeading, ""),
    ("airspeed", "airspeed", Measurement::Airspeed, ""),
    ("rng_vpos", "rng_vpos", Measurement::RangeHeight, ""),
    ("ev_hpos[0]", "ev_hpos[0]", Measurement::OutsidePosition, "north"),
    ("ev_hpos[1]", "ev_hpos[0]", Measurement::OutsidePosition, "east"),
    ("ev_vpos", "ev_vpos", Measurement::OutsideHeight, ""),
    ("ev_hvel[0]", "ev_hvel[0]", Measurement::OutsideVelocity, "north"),
    ("ev_hvel[1]", "ev_hvel[0]", Measurement::OutsideVelocity, "east"),
    ("ev_vvel", "ev_vvel", Measurement::OutsideVelocity, "down"),
];

/// The fields of `ekf2_innovations`, and those of their variances. The height could be from several sensors, and the
/// parameter `EKF2_HGT_MODE` says from which one.
const OLDEST_INNOVATIONS: &[OldField] = &[
    (
        "vel_pos_innov[0]",
        "vel_pos_innov_var[0]",
        Measurement::GnssVelocity,
        "north",
    ),
    (
        "vel_pos_innov[1]",
        "vel_pos_innov_var[1]",
        Measurement::GnssVelocity,
        "east",
    ),
    (
        "vel_pos_innov[2]",
        "vel_pos_innov_var[2]",
        Measurement::GnssVelocity,
        "down",
    ),
    (
        "vel_pos_innov[3]",
        "vel_pos_innov_var[3]",
        Measurement::GnssPosition,
        "north",
    ),
    (
        "vel_pos_innov[4]",
        "vel_pos_innov_var[4]",
        Measurement::GnssPosition,
        "east",
    ),
    ("vel_pos_innov[5]", "vel_pos_innov_var[5]", Measurement::BaroHeight, ""),
    ("mag_innov[0]", "mag_innov_var[0]", Measurement::MagneticField, "x"),
    ("mag_innov[1]", "mag_innov_var[1]", Measurement::MagneticField, "y"),
    ("mag_innov[2]", "mag_innov_var[2]", Measurement::MagneticField, "z"),
    ("heading_innov", "heading_innov_var", Measurement::MagneticHeading, ""),
    ("airspeed_innov", "airspeed_innov_var", Measurement::Airspeed, ""),
];

/// The test ratios of `estimator_status`, for logs without a better source. One is refused above 1.
const STATUS_RATIOS: &[(&str, Measurement)] = &[
    ("vel_test_ratio", Measurement::GnssVelocity),
    ("pos_test_ratio", Measurement::GnssPosition),
    ("hgt_test_ratio", Measurement::BaroHeight),
    ("mag_test_ratio", Measurement::Magnetometer),
    ("tas_test_ratio", Measurement::Airspeed),
];

/// The faults of `estimator_status_flags`, in words.
const FAULT_FLAGS: &[(&str, &str)] = &[
    ("fs_bad_mag_x", "Fusing the magnetometer's x axis failed numerically"),
    ("fs_bad_mag_y", "Fusing the magnetometer's y axis failed numerically"),
    ("fs_bad_mag_z", "Fusing the magnetometer's z axis failed numerically"),
    ("fs_bad_hdg", "Fusing the heading failed numerically"),
    ("fs_bad_mag_decl", "Fusing the magnetic declination failed numerically"),
    ("fs_bad_airspeed", "Fusing the airspeed failed numerically"),
    (
        "fs_bad_sideslip",
        "Fusing the assumption of no sideslip failed numerically",
    ),
    ("fs_bad_optflow_x", "Fusing the optical flow failed numerically"),
    ("fs_bad_optflow_y", "Fusing the optical flow failed numerically"),
    (
        "fs_bad_acc_vertical",
        "The estimator found the vertical accelerometer data to be bad",
    ),
    (
        "fs_bad_acc_clipping",
        "The estimator found the accelerometer at the end of its range",
    ),
    (
        "cs_mag_fault",
        "The estimator declared the magnetometer faulty and stopped using it",
    ),
    (
        "cs_mag_field_disturbed",
        "The magnetic field didn't match that of the Earth at this place",
    ),
    (
        "cs_gnss_yaw_fault",
        "The estimator declared the GNSS heading faulty and stopped using it",
    ),
    (
        "cs_gps_yaw_fault",
        "The estimator declared the GNSS heading faulty and stopped using it",
    ),
    (
        "cs_gnss_fault",
        "The estimator declared the GNSS receiver faulty and stopped using it",
    ),
    (
        "cs_baro_fault",
        "The estimator declared the barometer faulty and stopped using it",
    ),
    (
        "cs_rng_fault",
        "The estimator declared the range finder faulty and stopped using it",
    ),
];

/// The bits of `filter_fault_flags` before there was a topic for them, in words. The lowest bit is the first.
const FAULT_BITS: [&str; 18] = [
    "Fusing the magnetometer's x axis failed numerically",
    "Fusing the magnetometer's y axis failed numerically",
    "Fusing the magnetometer's z axis failed numerically",
    "Fusing the magnetic heading failed numerically",
    "Fusing the magnetic declination failed numerically",
    "Fusing the airspeed failed numerically",
    "Fusing the assumption of no sideslip failed numerically",
    "Fusing the optical flow failed numerically",
    "Fusing the optical flow failed numerically",
    "Fusing the velocity to the north failed numerically",
    "Fusing the velocity to the east failed numerically",
    "Fusing the velocity down failed numerically",
    "Fusing the position to the north failed numerically",
    "Fusing the position to the east failed numerically",
    "Fusing the height failed numerically",
    "The estimator found its accelerometer biases to be bad",
    "The estimator found the vertical accelerometer data to be bad",
    "The estimator found the accelerometer at the end of its range",
];

/// The counters of resets in `vehicle_local_position`: the counter, the fields with the size of the last one, and what
/// jumped.
const RESETS: &[(&str, &[&str], State)] = &[
    (
        "xy_reset_counter",
        &["delta_xy[0]", "delta_xy[1]"],
        State::HorizontalPosition,
    ),
    ("z_reset_counter", &["delta_z"], State::Height),
    (
        "vxy_reset_counter",
        &["delta_vxy[0]", "delta_vxy[1]"],
        State::HorizontalVelocity,
    ),
    ("vz_reset_counter", &["delta_vz"], State::VerticalVelocity),
    ("heading_reset_counter", &["delta_heading"], State::Heading),
];

/// The topics with the fixes, from the best source to the worst. Releases after 1.18 have the first name.
const GNSS_TOPICS: [&str; 4] = ["vehicle_gnss", "vehicle_gps_position", "sensor_gnss", "sensor_gps"];

/// The bit of `control_mode_flags` that says that the estimator uses the position from GNSS.
const USES_GNSS: u32 = 2;
/// The bit of `control_mode_flags` that says that nothing holds the drift of the velocity back.
const DEAD_RECKONING: u32 = 29;
const DEAD_RECKONING_TEXT: &str = "Nothing held the drift of the velocity back: the estimator ran on the IMU alone";
/// The bit of `control_mode_flags` that says that the vehicle is in the air.
const IN_AIR: u32 = 7;
/// The lowest `fix_type` that is a fix in three dimensions.
const FIX_3D: f64 = 3.0;
/// `jamming_state` and `spoofing_state` from no attack over a suspected to a certain one. 0 is that nobody knows, and later
/// releases can have more.
const THREATS: [(f64, Threat); 3] = [(1.0, Threat::Absent), (2.0, Threat::Suspected), (3.0, Threat::Certain)];
/// The longest usual time between samples of the accelerometer that show how much it vibrates, in seconds.
const OFTEN: f64 = 0.012;
/// The longest time between two samples that are compared for the vibration, in seconds.
const CLOSE: f64 = 0.02;

/// What the ULog `log` of PX4 says about the navigation, or `None` if it has none of the topics.
pub(in crate::logs) fn flight(log: &Tables) -> Option<Flight> {
    let logged = logged(log)?;
    let primary = primary_estimator(log);
    let mut flight = Flight::unknown(Autopilot::Px4, logged);
    flight.version = version(log);
    flight.board = log.information.get("ver_hw").cloned();
    flight.airborne = airborne(log, primary, logged.end);
    (flight.innovations, flight.refusals) = innovations(log, primary);
    flight.has_events = log.table("estimator_status", primary).is_some();
    flight.events = events(log, primary, logged.end);
    flight.vibrations = log
        .all("vehicle_imu_status")
        .filter_map(|table| vibration(table, release_number(log)))
        .collect();
    if flight.vibrations.iter().all(|vibration| vibration.level.is_empty()) {
        flight.computed_vibration = log
            .table("sensor_combined", 0)
            .map_or_else(Series::new, computed_vibration);
    }
    flight.biases = biases(log, primary);
    flight.magnetic_strengths = magnetic_strength(log).into_iter().collect();
    flight.throttle = throttle(log);
    flight.current = series(log, "battery_status", 0, &["current_a", "current_filtered_a"], 1.0);
    flight.height = series(log, "vehicle_local_position", 0, &["z"], -1.0);
    flight.velocity = ["vx", "vy", "vz"].map(|field| series(log, "vehicle_local_position", 0, &[field], 1.0));
    flight.gnss = log.all(gnss_topic(log)).map(fixes).collect();
    flight.gnss_delay = gnss_delay(log);
    flight.streams = streams(log);
    flight.losses.clone_from(&log.losses);
    flight.damage = log.damage;
    Some(flight)
}

/// The first of the `fields` of a topic over time, or nothing.
fn series(log: &Tables, topic: &str, instance: u8, fields: &[&str], scale: f64) -> Series {
    log.table(topic, instance)
        .and_then(|table| table.series(fields, scale))
        .unwrap_or_default()
}

/// The estimator that was in charge for most of the log.
fn primary_estimator(log: &Tables) -> u8 {
    let selected = log.table("estimator_selector_status", 0);
    let instances = selected.and_then(|table| table.column(&["primary_instance"]));
    let count = |instance: &u8| {
        let instances = instances.unwrap_or_default().iter();
        instances.filter(|other| is_code(**other, f64::from(*instance))).count()
    };
    // The first of those with the highest count.
    (0..=u8::MAX).rev().max_by_key(count).unwrap_or(0)
}

/// The version, which PX4 writes as four bytes of one number: major, minor, patch and the kind of release.
fn release_number(log: &Tables) -> Option<[u8; 4]> {
    let number: u32 = log.information.get("ver_sw_release")?.parse().ok()?;
    Some(number.to_be_bytes())
}

/// The version in words.
fn version(log: &Tables) -> Option<String> {
    let [major, minor, patch, kind] = release_number(log)?;
    let kind = match kind {
        255 => "",
        192.. => " (release candidate)",
        128.. => " (beta)",
        64.. => " (alpha)",
        _ => " (development)",
    };
    Some(format!("{major}.{minor}.{patch}{kind}"))
}

/// When the vehicle was in the air, by its land detector or else by its estimator.
fn airborne(log: &Tables, primary: u8, end: f64) -> Option<Vec<crate::logs::Span>> {
    let by_detector = log
        .table("vehicle_land_detected", 0)
        .and_then(|table| table.series(&["landed"], 1.0))
        // Old logs have one row, from the start, or none if it stays the same.
        .filter(|landed| landed.len() > 1)
        .map(|landed| {
            landed
                .points()
                .map(|(time, landed)| (time, f64::from(u8::from(landed == 0.0))))
                .collect::<Series>()
        });
    let by_estimator = || {
        let flags = log
            .table("estimator_status", primary)?
            .series(&["control_mode_flags"], 1.0)?;
        Some(bit_of(&flags, IN_AIR))
    };
    let in_air = by_detector.or_else(by_estimator)?;
    Some(spans_of(&in_air, end))
}

/// 1 where the bit `bit` of `flags` is set, and 0 elsewhere.
fn bit_of(flags: &Series, bit: u32) -> Series {
    let weight = libm::exp2(f64::from(bit));
    flags
        .points()
        .map(|(time, flags)| (time, libm::floor(flags / weight) % 2.0))
        .collect()
}

/// The innovations, and which measurements were refused, from the newest topics that the log has.
fn innovations(log: &Tables, primary: u8) -> (Vec<Innovations>, Vec<Refusals>) {
    let from_sources = aid_sources(log, primary);
    if !from_sources.0.is_empty() {
        return from_sources;
    }
    let from_innovations = older_innovations(log, primary);
    if !from_innovations.0.is_empty() {
        return from_innovations;
    }
    (oldest_innovations(log), refusals_of_status(log, primary))
}

/// The innovations and refusals since 1.14.
fn aid_sources(log: &Tables, primary: u8) -> (Vec<Innovations>, Vec<Refusals>) {
    let mut all = (Vec::new(), Vec::new());
    for (name, measurement, axes) in AID_SOURCES {
        let Some(table) = log.table(&format!("estimator_aid_src_{name}"), primary) else {
            continue;
        };
        let is_used = |names: &[&str]| table.column(names).is_some_and(|flags| flags.contains(&1.0));
        let refused = &["innovation_rejected"];
        // PX4 compares some sensors with its prediction although it was told not to use them.
        if !is_used(&["fused", "fused[0]"]) && !is_used(refused) {
            continue;
        }
        for (index, axis) in axes.iter().enumerate() {
            let element = if axes.len() == 1 {
                String::new()
            } else {
                format!("[{index}]")
            };
            let raw = format!("innovation{element}");
            let variance = format!("innovation_variance{element}");
            all.0
                .extend(innovation(table, table, &raw, &variance, *measurement, axis));
        }
        if let Some(refused) = table.series(refused, 1.0) {
            all.1.push(Refusals {
                measurement: *measurement,
                refused,
            });
        }
    }
    all
}

/// The innovations in the field `raw` of `table`, whose variances are in the field `variance` of `variances`. `None` if
/// the estimator never had one.
fn innovation(
    table: &Table,
    variances: &Table,
    raw: &str,
    variance: &str,
    measurement: Measurement,
    axis: &'static str,
) -> Option<Innovations> {
    let raw = table.series(&[raw], 1.0)?;
    // Up to 1.13 the variances are a topic of their own, with other times and maybe fewer rows.
    let variance = variances.series(&[variance], 1.0)?;
    let mut last = None;
    let rows: Vec<[f64; 3]> = raw
        .points()
        .filter_map(|(time, raw)| Some((time, raw, variance.at(time, SLOWEST)?)))
        .filter(|(_, _, variance)| *variance > 0.0)
        // An innovation that stays the same to the last bit is an old one.
        .filter(|(_, raw, _)| last.replace(raw.to_bits()) != Some(raw.to_bits()))
        .map(|(time, raw, variance)| [time, raw, raw / libm::sqrt(variance)])
        .collect();
    (rows.len() > 1).then(|| Innovations {
        measurement,
        axis,
        raw: rows.iter().map(|[time, raw, _]| (*time, *raw)).collect(),
        normalized: rows.iter().map(|[time, _, normalized]| (*time, *normalized)).collect(),
        has_sign: true,
    })
}

/// The innovations and refusals from 1.11 to 1.13.
fn older_innovations(log: &Tables, primary: u8) -> (Vec<Innovations>, Vec<Refusals>) {
    let mut all = (Vec::new(), Vec::<Refusals>::new());
    let (Some(raw), Some(variances)) = (
        log.table("estimator_innovations", primary),
        log.table("estimator_innovation_variances", primary),
    ) else {
        return all;
    };
    let ratios = log.table("estimator_innovation_test_ratios", primary);
    for (field, ratio, measurement, axis) in INNOVATIONS {
        let Some(innovation) = innovation(raw, variances, field, field, *measurement, axis) else {
            continue;
        };
        all.0.push(innovation);
        let ratio = ratios.and_then(|table| table.series(&[ratio], 1.0));
        // The other elements of an array have the test ratio of the first one.
        let Some(ratio) = ratio.filter(|_| !field.ends_with("[1]") && !field.ends_with("[2]")) else {
            continue;
        };
        let refusals = above_one(*measurement, &ratio);
        match all.1.iter_mut().find(|other| other.measurement == *measurement) {
            Some(other) => other.refused = either(&other.refused, &refusals.refused),
            None => all.1.push(refusals),
        }
    }
    all
}

/// The innovations before 1.11.
fn oldest_innovations(log: &Tables) -> Vec<Innovations> {
    let Some(table) = log.table("ekf2_innovations", 0) else {
        return Vec::new();
    };
    // 0 is the barometer.
    let height = match log.parameter(&["EKF2_HGT_MODE"]) {
        Some(1.0) => Measurement::GnssHeight,
        Some(2.0) => Measurement::RangeHeight,
        Some(3.0) => Measurement::OutsideHeight,
        _ => Measurement::BaroHeight,
    };
    OLDEST_INNOVATIONS
        .iter()
        .filter_map(|(raw, variance, measurement, axis)| {
            let measurement = if *measurement == Measurement::BaroHeight {
                height
            } else {
                *measurement
            };
            innovation(table, table, raw, variance, measurement, axis)
        })
        .collect()
}

/// The refusals that the test ratios of `estimator_status` show.
fn refusals_of_status(log: &Tables, primary: u8) -> Vec<Refusals> {
    let Some(table) = log.table("estimator_status", primary) else {
        return Vec::new();
    };
    STATUS_RATIOS
        .iter()
        .filter_map(|(field, measurement)| {
            let ratio = table.series(&[field], 1.0)?;
            // Without the sensor, the ratio stays 0.
            let is_used = ratio.numbers().iter().any(|ratio| *ratio > 0.0);
            is_used.then(|| above_one(*measurement, &ratio))
        })
        .collect()
}

/// The refusals of a measurement whose test `ratio` is above 1 when it is refused.
fn above_one(measurement: Measurement, ratio: &Series) -> Refusals {
    Refusals {
        measurement,
        refused: ratio
            .points()
            .map(|(time, ratio)| (time, f64::from(u8::from(ratio > 1.0))))
            .collect(),
    }
}

/// 1 where at least one of two yes-or-no quantities is. At a time that only one of them has, that one counts.
fn either(one: &Series, other: &Series) -> Series {
    let both: Series = one.points().chain(other.points()).collect();
    let mut rows: Vec<(f64, f64)> = Vec::new();
    for (time, number) in both.points() {
        match rows.last_mut() {
            Some(last) if last.0 >= time => last.1 = last.1.max(number),
            _ => rows.push((time, number)),
        }
    }
    rows.into_iter().collect()
}

/// The resets and faults, in the order of time.
fn events(log: &Tables, primary: u8, end: f64) -> Vec<Event> {
    let mut events: Vec<Event> = log
        .table("vehicle_local_position", 0)
        .into_iter()
        .flat_map(|table| RESETS.iter().flat_map(|reset| resets(table, reset)))
        .collect();
    if let Some(flags) = log.table("estimator_status_flags", primary) {
        for (flag, text) in FAULT_FLAGS {
            let is_on = flags.series(&[flag], 1.0).unwrap_or_default();
            events.extend(lasting(&is_on, EventKind::Fault, text, end));
        }
        let is_alone = flags.series(&["cs_inertial_dead_reckoning"], 1.0).unwrap_or_default();
        events.extend(lasting(&is_alone, EventKind::DeadReckoning, DEAD_RECKONING_TEXT, end));
    } else if let Some(status) = log.table("estimator_status", primary) {
        let flags = status.series(&["filter_fault_flags"], 1.0).unwrap_or_default();
        for (bit, text) in (0_u32..).zip(FAULT_BITS) {
            events.extend(lasting(&bit_of(&flags, bit), EventKind::Fault, text, end));
        }
        let modes = status.series(&["control_mode_flags"], 1.0).unwrap_or_default();
        let is_alone = bit_of(&modes, DEAD_RECKONING);
        events.extend(lasting(&is_alone, EventKind::DeadReckoning, DEAD_RECKONING_TEXT, end));
    }
    events.extend(times_without_gnss(log, primary, end));
    events.extend(estimator_changes(log));
    events.sort_by(|one, other| one.time.total_cmp(&other.time));
    events
}

/// When the estimator didn't use the position from GNSS any more, after it had.
fn times_without_gnss(log: &Tables, primary: u8, end: f64) -> Vec<Event> {
    let modes = series(log, "estimator_status", primary, &["control_mode_flags"], 1.0);
    let without: Series = bit_of(&modes, USES_GNSS)
        .points()
        .skip_while(|(_, is_used)| *is_used < 1.0)
        .map(|(time, is_used)| (time, 1.0 - is_used))
        .collect();
    let text = "The estimator stopped using the position from GNSS";
    lasting(&without, EventKind::WithoutGnss, text, end).collect()
}

/// The resets that one counter of `vehicle_local_position` shows.
fn resets(table: &Table, (counter, sizes, state): &(&str, &[&str], State)) -> Vec<Event> {
    let Some(counter) = table.column(&[counter]) else {
        return Vec::new();
    };
    let sizes: Vec<&[f64]> = sizes.iter().filter_map(|size| table.column(&[size])).collect();
    let mut events = Vec::new();
    let mut last = None;
    for (row, (time, count)) in table.seconds().zip(counter).enumerate() {
        let before = last.replace(*count);
        if before.is_none_or(|before| is_code(before, *count)) {
            continue;
        }
        let square: f64 = sizes
            .iter()
            .filter_map(|size| size.get(row))
            .map(|size| size * size)
            .sum();
        events.push(Event::reset(time, *state, libm::sqrt(square)));
    }
    events
}

/// An event of this `kind` for each time in which `is_on` was on.
fn lasting(is_on: &Series, kind: EventKind, text: &str, end: f64) -> impl Iterator<Item = Event> {
    spans_of(is_on, end).into_iter().map(move |span| Event {
        time: span.start,
        duration: span.duration(),
        kind,
        text: text.to_owned(),
    })
}

/// When another one of several estimators took over.
fn estimator_changes(log: &Tables) -> Vec<Event> {
    let primary = series(log, "estimator_selector_status", 0, &["primary_instance"], 1.0).without_repeats();
    primary
        .points()
        // The first one is no change, and 255 stands for none.
        .skip(1)
        .filter(|(_, instance)| *instance < 255.0)
        .map(|(time, _)| Event {
            time,
            duration: 0.0,
            kind: EventKind::Handover,
            text: "PX4 changed to another estimator, because the one in charge looked worse".to_owned(),
        })
        .collect()
}

/// How much the IMU of one instance of `vehicle_imu_status` shook.
///
/// Until 1.12, the metric was that of the changes of the velocity, in m/s, so it can't be compared.
fn vibration(table: &Table, release: Option<[u8; 4]>) -> Option<Vibration> {
    let is_old = release.is_some_and(|release| release < [1, 13, 0, 0]);
    let level = table.series(&["accel_vibration_metric"], 1.0)?;
    let level = if is_old { Series::new() } else { level };
    let axes = ["accel_clipping[0]", "accel_clipping[1]", "accel_clipping[2]"].map(|axis| table.column(&[axis]));
    let clipped = match axes {
        [Some(x), Some(y), Some(z)] => {
            let sums = x.iter().zip(y).zip(z).map(|((x, y), z)| x + y + z);
            table.seconds().zip(sums).collect()
        }
        _ => Series::new(),
    };
    Some(Vibration {
        imu: table.instance,
        level,
        clipped,
    })
}

/// The vibration by the samples of an accelerometer: the mean of how far each is from the last, for each second.
///
/// PX4 does the same since 1.13, on the samples of each IMU before they are thinned out. On logs that have both, the two
/// numbers are nearly the same.
fn computed_vibration(table: &Table) -> Series {
    let axes = [0, 1, 2].map(|axis| table.column(&[&format!("accelerometer_m_s2[{axis}]")]));
    let [Some(x), Some(y), Some(z)] = axes else {
        return Series::new();
    };
    let samples: Vec<(f64, [f64; 3])> = table
        .seconds()
        .zip(x.iter().zip(y).zip(z))
        .map(|(time, ((x, y), z))| (time, [*x, *y, *z]))
        .collect();
    let steps: Vec<(f64, f64, f64)> = samples
        .iter()
        .zip(samples.iter().skip(1))
        .map(|((time, one), (next_time, next))| {
            let squares = one.iter().zip(next).map(|(one, next)| (next - one).powi(2));
            (*next_time, next_time - time, squares.sum::<f64>().sqrt())
        })
        .collect();
    let mut durations: Vec<f64> = steps.iter().map(|(_, duration, _)| *duration).collect();
    durations.sort_by(f64::total_cmp);
    if durations.get(durations.len() / 2).is_none_or(|usual| *usual > OFTEN) {
        return Series::new();
    }
    let close: Vec<(f64, f64)> = steps
        .into_iter()
        .filter(|(_, duration, size)| (0.0..CLOSE).contains(duration) && size.is_finite())
        .map(|(time, _, size)| (time, size))
        .collect();
    close
        .chunk_by(|(time, _), (next, _)| time.floor().total_cmp(&next.floor()).is_eq())
        .filter_map(|second| {
            let (time, _) = second.first()?;
            Some((
                *time,
                second.iter().map(|(_, size)| size).sum::<f64>() / second.len() as f64,
            ))
        })
        .collect()
}

/// The biases of the IMU, which the log has since 1.11.
fn biases(log: &Tables, primary: u8) -> Vec<Bias> {
    let Some(table) = log.table("estimator_sensor_bias", primary) else {
        return Vec::new();
    };
    let limit = |field: &str| {
        let limits = table.column(&[field])?;
        limits.last().copied().filter(|limit| *limit > 0.0)
    };
    let accel_limit = limit("accel_bias_limit").or_else(|| log.parameter(&["EKF2_ABL_LIM"]));
    let gyro_limit = limit("gyro_bias_limit");
    let mut biases = Vec::new();
    for (of, name, limit) in [
        (BiasOf::Gyro, "gyro_bias", gyro_limit),
        (BiasOf::Accelerometer, "accel_bias", accel_limit),
    ] {
        for (index, axis) in BODY.iter().enumerate() {
            let bias = table.series(&[&format!("{name}[{index}]")], 1.0);
            biases.extend(bias.map(|bias| Bias { of, axis, bias, limit }));
        }
    }
    biases
}

/// The strength of the magnetic field, which old logs have beside the IMU's data.
fn magnetic_strength(log: &Tables) -> Option<Series> {
    let table = log
        .table("vehicle_magnetometer", 0)
        .or_else(|| log.table("sensor_combined", 0))?;
    let fields = ["magnetometer_ga[0]", "magnetometer_ga[1]", "magnetometer_ga[2]"];
    Some(length(table, fields, 1.0)?.without_repeats())
}

/// The thrust that was asked for.
fn throttle(log: &Tables) -> Series {
    let setpoint = log
        .table("vehicle_thrust_setpoint", 0)
        .and_then(|table| length(table, ["xyz[0]", "xyz[1]", "xyz[2]"], 1.0));
    setpoint.unwrap_or_else(|| series(log, "actuator_controls_0", 0, &["control[3]"], 1.0))
}

/// The topic of this log that has the fixes.
fn gnss_topic(log: &Tables) -> &'static str {
    let [best, ..] = GNSS_TOPICS;
    GNSS_TOPICS
        .into_iter()
        .find(|name| log.all(name).next().is_some())
        .unwrap_or(best)
}

/// The fixes of one receiver.
fn fixes(table: &Table) -> Vec<GnssFix> {
    let field = |names: &[&str], row: usize| {
        // `vehicle_gnss` has the fields of the receiver one level further in.
        let nested = || {
            names
                .iter()
                .find_map(|name| table.column(&[&format!("receiver.{name}")]))
        };
        let number = table.column(names).or_else(nested)?.get(row).copied()?;
        number.is_finite().then_some(number)
    };
    // Until 1.13, places were whole numbers.
    let scaled =
        |new: &[&str], old: &str, scale: f64, row: usize| field(new, row).or_else(|| Some(field(&[old], row)? * scale));
    let threat = |name: &str, row: usize| {
        let state = field(&[name], row)?;
        THREATS
            .iter()
            .find(|(number, _)| is_code(state, *number))
            .map(|(_, threat)| *threat)
    };
    table
        .seconds()
        .enumerate()
        .map(|(row, time)| {
            let latitude = scaled(&["latitude_deg", "latitude"], "lat", 1e-7, row);
            let longitude = scaled(&["longitude_deg", "longitude"], "lon", 1e-7, row);
            let velocity = [
                field(&["vel_n_m_s", "vel_north"], row),
                field(&["vel_e_m_s", "vel_east"], row),
                field(&["vel_d_m_s", "vel_down"], row),
            ];
            // Old logs don't have this column, and their velocities count. It is a boolean, so a row can't be without a number.
            let is_velocity_valid = field(&["vel_ned_valid"], row).is_none_or(|valid| !is_code(valid, 0.0));
            GnssFix {
                time,
                is_3d: field(&["fix_type"], row).is_some_and(|kind| kind >= FIX_3D),
                place_deg: latitude.zip(longitude).map(<[f64; 2]>::from),
                height: scaled(&["altitude_msl_m", "altitude_msl"], "alt", 1e-3, row),
                ellipsoidal_height: scaled(
                    &["altitude_ellipsoid_m", "altitude_ellipsoid"],
                    "alt_ellipsoid",
                    1e-3,
                    row,
                ),
                velocity: match velocity {
                    [Some(north), Some(east), Some(down)] if is_velocity_valid => Some([north, east, down]),
                    _ => None,
                },
                satellites: field(&["satellites_used"], row),
                horizontal_accuracy: field(&["eph"], row),
                vertical_accuracy: field(&["epv"], row),
                speed_accuracy: field(&["s_variance_m_s", "speed_accuracy"], row),
                jamming: threat("jamming_state", row),
                spoofing: threat("spoofing_state", row),
            }
        })
        .collect()
}

/// The delay that the fixes are taken to have. Since 1.18, each receiver has its own, and the name changed again later.
fn gnss_delay(log: &Tables) -> Option<SetDelay> {
    ["SENS_GNSS0_DELAY", "SENS_GPS0_DELAY", "EKF2_GPS_DELAY"]
        .iter()
        .find_map(|name| {
            Some(SetDelay {
                parameter: (*name).to_owned(),
                delay: log.parameter(&[name])? / 1e3,
            })
        })
}

/// The times of the sensors' data. Only the IMU's are logged in full, and even they aren't in every log.
fn streams(log: &Tables) -> Vec<crate::logs::flight::Stream> {
    [
        "sensor_combined",
        gnss_topic(log),
        "vehicle_magnetometer",
        "vehicle_air_data",
    ]
    .into_iter()
    .flat_map(|name| {
        log.all(name)
            .map(move |table| stream(table, name == "sensor_combined", name == "sensor_combined"))
    })
    .collect()
}

/// What the IMU in use measured.
pub(in crate::logs) fn imu(log: &Tables) -> Vec<ImuSample> {
    let Some(table) = log.table("sensor_combined", 0) else {
        return Vec::new();
    };
    let rates = ["gyro_rad[0]", "gyro_rad[1]", "gyro_rad[2]"];
    let forces = [
        "accelerometer_m_s2[0]",
        "accelerometer_m_s2[1]",
        "accelerometer_m_s2[2]",
    ];
    imu_samples(table, rates, forces)
}

/// The attitude that the estimator had.
pub(in crate::logs) fn attitudes(log: &Tables) -> Vec<Attitude> {
    let Some(table) = log.table("vehicle_attitude", 0) else {
        return Vec::new();
    };
    let rows = numbers(table, ["q[0]", "q[1]", "q[2]", "q[3]"]);
    rows.map(|(time_us, quaternion)| Attitude { time_us, quaternion })
        .collect()
}

/// What the barometer, the magnetometer and the airspeed sensor in use measured.
pub(in crate::logs) fn aiding(log: &Tables) -> Vec<AidingSample> {
    let mut samples = Vec::new();
    if let Some(table) = log.table("vehicle_air_data", 0) {
        let table = at_sample_times(table);
        samples.extend(readings(&table, ["baro_pressure_pa"], |[pressure]| {
            Reading::Pressure(pressure)
        }));
    }
    if let Some(table) = log.table("vehicle_magnetometer", 0) {
        let axes = ["magnetometer_ga[0]", "magnetometer_ga[1]", "magnetometer_ga[2]"];
        samples.extend(readings(&at_sample_times(table), axes, Reading::Field));
    }
    samples.extend(airspeeds(log));
    samples
}

/// The airspeeds that the estimator gets: those that PX4 has checked and calibrated, or the raw ones if it checks none.
///
/// Without a sensor that works, PX4 can put the ground speed less the wind in its place, or an airspeed from the thrust.
/// The first of these is from GNSS, and neither is a measurement, so they are left out.
fn airspeeds(log: &Tables) -> Vec<AidingSample> {
    let Some(checked) = log.table("airspeed_validated", 0) else {
        return log.table("airspeed", 0).map_or_else(Vec::new, |table| {
            readings(&at_sample_times(table), ["indicated_airspeed_m_s"], |[airspeed]| {
                Reading::Airspeed(airspeed)
            })
            .collect()
        });
    };
    let mut checked = checked.clone();
    // Both fields were renamed.
    for (name, older) in [
        ("airspeed_source", "selected_airspeed_index"),
        ("calibrated_airspeed_m_s", "equivalent_airspeed_m_s"),
    ] {
        if let Some(column) = checked.columns.remove(older) {
            checked.columns.entry(name.to_owned()).or_insert(column);
        }
    }
    numbers(&checked, ["airspeed_source", "calibrated_airspeed_m_s"])
        .filter(|(_, [source, _])| AIRSPEED_SENSORS.contains(source))
        .map(|(time_us, [_, airspeed])| AidingSample {
            time_us,
            reading: Reading::Airspeed(airspeed),
        })
        .collect()
}

/// `table` at the times at which its rows were measured, where it has them, and not at those at which they were sent.
fn at_sample_times(table: &Table) -> Table {
    let mut table = table.clone();
    let sampled = table.columns.remove("timestamp_sample").unwrap_or_default();
    for (time, sampled) in table.time_us.iter_mut().zip(sampled) {
        let sampled = Micros::from_seconds(sampled / 1e6).filter(|sampled| sampled.0 > 0);
        *time = sampled.map_or(*time, |sampled| sampled.0.min(*time));
    }
    table
}
