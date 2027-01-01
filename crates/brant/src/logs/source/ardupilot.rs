//! What ArduPilot's messages mean, as its [guide](https://ardupilot.org/copter/docs/logmessages.html) describes them.
//!
//! The estimator EKF3 writes `XKF1` to `XKF4`, and the older EKF2 `NKF1` to `NKF4` with the same fields.

use strapdown::uom::si::angle;
use strapdown::uom::si::f64::Angle;
use strapdown::{Body, Micros, Ned, RollPitchHeading, Rot};

use crate::logs::aiding::{AidingSample, Reading};
use crate::logs::flight::{
    Autopilot, Bias, BiasOf, Event, EventKind, Flight, GnssFix, Innovations, Measurement, Refusals, SetDelay, State,
    Vibration, spans_of,
};
use crate::logs::recording::{Attitude, ImuSample};
use crate::logs::series::{Series, Span};
use crate::logs::table::{Table, Tables};

use super::{imu_samples, is_code, length, logged, numbers, readings, stream};

/// The messages that are read.
pub(in crate::logs) const MESSAGES: &[&str] = &[
    "ARM", "ARSP", "ATT", "BARO", "BAT", "CTUN", "ERR", "EV", "GPA", "GPS", "IMU", "MAG", "NKF1", "NKF2", "NKF3",
    "NKF4", "STAT", "VIBE", "XKF1", "XKF2", "XKF3", "XKF4",
];

/// The number of an `EV` message for the take-off.
const NOT_LANDED: f64 = 28.0;
/// The number of an `EV` message for the landing.
const LANDED: f64 = 18.0;
/// The number of an `EV` message for arming, and the one after it for disarming.
const ARMED: f64 = 10.0;
const DISARMED: f64 = 11.0;
/// How fast a vehicle moves over the ground that is flying, in m/s, if nothing better says so.
const MOVING: f64 = 3.0;
/// The lowest `Status` of a fix in three dimensions.
const FIX_3D: f64 = 3.0;
/// How far apart two messages of one moment can be, in seconds.
const SAME_MOMENT: f64 = 0.5;

/// The fields with the innovations along each axis, and the axes.
type Axes = &'static [(&'static str, &'static str)];

/// The measurements that `XKF4` has a ratio of: its field, the gate's parameter without the estimator, and the
/// innovations in `XKF3` that it is of, with their axes. The ratio is a size over the gate. That of the magnetometer is
/// the worst one of four, so it says nothing on a single one.
const RATIOS: &[(&str, &str, Measurement, Axes)] = &[
    (
        "SV",
        "VEL_I_GATE",
        Measurement::GnssVelocity,
        &[("IVN", "north"), ("IVE", "east"), ("IVD", "down")],
    ),
    (
        "SP",
        "POS_I_GATE",
        Measurement::GnssPosition,
        &[("IPN", "north"), ("IPE", "east")],
    ),
    ("SH", "HGT_I_GATE", Measurement::BaroHeight, &[("IPD", "")]),
    ("SM", "MAG_I_GATE", Measurement::Magnetometer, &[]),
    ("SVT", "EAS_I_GATE", Measurement::Airspeed, &[("IVT", "")]),
];

/// The bits of `FS` in `XKF4`, in words. The lowest bit is the first.
const FAULT_BITS: [&str; 7] = [
    "The attitude of the estimator was not a number",
    "The velocity of the estimator was not a number",
    "Fusing the magnetometer's x axis failed numerically",
    "Fusing the magnetometer's y axis failed numerically",
    "Fusing the magnetometer's z axis failed numerically",
    "Fusing the airspeed failed numerically",
    "Fusing the assumption of no sideslip failed numerically",
];

/// The bits of `TS` in `XKF4`, in words. Those of sensors that many vehicles lack are left out.
const TIMEOUT_BITS: [&str; 4] = [
    "The estimator had used no position for too long",
    "The estimator had used no velocity for too long",
    "The estimator had used no height for too long",
    "The estimator had used no magnetometer data for too long",
];

/// What `ERR` messages on the navigation mean: the subsystem, the code, and the words.
const ERRORS: &[(f64, f64, EventKind, &str)] = &[
    (3.0, 4.0, EventKind::Fault, "ArduPilot found its compass unhealthy"),
    (11.0, 2.0, EventKind::Fault, "ArduPilot found a GNSS glitch"),
    (
        16.0,
        2.0,
        EventKind::Fault,
        "ArduPilot found the variances of its estimator too large",
    ),
    (
        17.0,
        1.0,
        EventKind::Reaction,
        "ArduPilot's failsafe for a bad estimator took over",
    ),
    (18.0, 4.0, EventKind::Fault, "ArduPilot found its barometer unhealthy"),
    (
        29.0,
        1.0,
        EventKind::Reaction,
        "ArduPilot changed its height control to one that stands vibration",
    ),
];

/// Parts of messages in words that say that the estimator had to help itself.
const TELLING_WORDS: &[&str] = &["stopped aiding", "emergency yaw", "yaw re-aligned", "anomaly"];

/// Which estimator wrote the log.
#[derive(Clone, Copy, Debug)]
struct Estimator {
    /// The first letter of its messages.
    letter: char,
    /// The start of its parameters.
    parameters: &'static str,
    /// The core in charge.
    core: u8,
}

impl Estimator {
    /// The estimator that `log` has messages of. EKF3 is the default if there are both.
    fn of(log: &Tables) -> Self {
        let (letter, parameters) = if log.all("XKF1").chain(log.all("XKF4")).next().is_some() {
            ('X', "EK3_")
        } else {
            ('N', "EK2_")
        };
        let mut estimator = Self {
            letter,
            parameters,
            core: 0,
        };
        let primary = estimator.message(log, 4).and_then(|table| table.column(&["PI"]));
        let count = |core: &u8| {
            let cores = primary.unwrap_or_default().iter();
            cores.filter(|other| is_code(**other, f64::from(*core))).count()
        };
        estimator.core = (0..8).rev().max_by_key(count).unwrap_or(0);
        estimator
    }

    /// The messages with this `number`, such as 4 for `XKF4`, of the core in charge.
    fn message(self, log: &Tables, number: u8) -> Option<&Table> {
        log.table(&format!("{}KF{number}", self.letter), self.core)
    }

    /// The value of the parameter called `name` after the estimator's part.
    fn parameter(self, log: &Tables, name: &str) -> Option<f64> {
        log.parameter(&[&format!("{}{name}", self.parameters)])
    }
}

/// What the DataFlash `log` of ArduPilot says about the navigation, or `None` if it has none of the messages.
pub(in crate::logs) fn flight(log: &Tables) -> Option<Flight> {
    let logged = logged(log)?;
    let estimator = Estimator::of(log);
    let mut flight = Flight::unknown(Autopilot::ArduPilot, logged);
    flight.version = version(log);
    flight.gnss = log.all("GPS").map(|table| fixes(log, table)).collect();
    flight.airborne = airborne(log, &flight.gnss, logged.end);
    (flight.innovations, flight.refusals) = innovations(log, estimator);
    flight.has_events = estimator.message(log, 4).is_some();
    flight.events = events(log, estimator, logged.end);
    flight.vibrations = log.all("VIBE").filter_map(vibration).collect();
    flight.biases = biases(log, estimator);
    flight.magnetic_strengths = log
        .all("MAG")
        // The log has milligauss.
        .filter_map(|table| Some(length(table, ["MagX", "MagY", "MagZ"], 1e-3)?.without_repeats()))
        .collect();
    flight.throttle = throttle(log);
    flight.current = series(log.table("BAT", 0), &["Curr"], 1.0);
    let state = estimator.message(log, 1);
    flight.height = series(state, &["PD"], -1.0);
    if flight.height.is_empty() {
        flight.height = series(log.table("CTUN", 0), &["Alt"], 1.0);
    }
    flight.velocity = ["VN", "VE", "VD"].map(|field| series(state, &[field], 1.0));
    flight.gnss_delay = gnss_delay(log);
    flight.streams = ["IMU", "GPS", "MAG", "BARO"]
        .into_iter()
        .flat_map(|name| log.all(name).map(move |table| stream(table, false, name == "IMU")))
        .collect();
    flight.damage = log.damage;
    Some(flight)
}

/// The first of the `fields` of `table` over time, or nothing.
fn series(table: Option<&Table>, fields: &[&str], scale: f64) -> Series {
    table.and_then(|table| table.series(fields, scale)).unwrap_or_default()
}

/// The version, which is in one of the first messages in words, such as `ArduCopter V4.6.0 (1234abcd)`.
fn version(log: &Tables) -> Option<String> {
    let is_version = |text: &&str| {
        let mut words = text.split(' ');
        let named = words
            .next()
            .is_some_and(|name| name.starts_with("Ardu") || name == "Blimp");
        named && words.next().is_some_and(|version| version.starts_with('V'))
    };
    log.texts
        .iter()
        .map(|text| text.text.as_str())
        .find(is_version)
        .map(str::to_owned)
}

/// When the vehicle was in the air: by the messages of its land detector, or by a flag that planes have, or else when it
/// was armed and moved.
fn airborne(log: &Tables, gnss: &[Vec<GnssFix>], end: f64) -> Option<Vec<Span>> {
    if let Some(flying) = log.table("STAT", 0).and_then(|table| table.series(&["isFlying"], 1.0)) {
        return Some(spans_of(&flying, end));
    }
    let events = series(log.table("EV", 0), &["Id"], 1.0);
    let between = |begins: f64, ends: f64| {
        let is_on: Series = events
            .points()
            .filter(|(_, id)| is_code(*id, begins) || is_code(*id, ends))
            .map(|(time, id)| (time, f64::from(u8::from(is_code(id, begins)))))
            .collect();
        spans_of(&is_on, end)
    };
    let in_the_air = between(NOT_LANDED, LANDED);
    if !in_the_air.is_empty() {
        return Some(in_the_air);
    }
    let armed = series(log.table("ARM", 0), &["ArmState"], 1.0);
    let armed = if armed.is_empty() {
        between(ARMED, DISARMED)
    } else {
        spans_of(&armed, end)
    };
    let moving = |span: Span| {
        let speeds = gnss.first()?.iter().filter(|fix| span.contains(fix.time));
        let mut moving = speeds.filter(|fix| {
            fix.velocity
                .is_some_and(|[north, east, _]| libm::hypot(north, east) > MOVING)
        });
        let start = moving.next()?.time;
        let end = moving.next_back()?.time;
        Some(Span { start, end })
    };
    // Without a word on arming, nothing is known.
    (!armed.is_empty()).then(|| armed.into_iter().filter_map(moving).collect())
}

/// The innovations, and which measurements were refused.
fn innovations(log: &Tables, estimator: Estimator) -> (Vec<Innovations>, Vec<Refusals>) {
    let mut all = (Vec::new(), Vec::new());
    let raw = estimator.message(log, 3);
    for (field, gate, measurement, axes) in RATIOS {
        let ratio = series(estimator.message(log, 4), &[field], 1.0);
        // Without the sensor, the ratio stays 0.
        let is_used = ratio.numbers().iter().any(|ratio| *ratio > 0.0);
        if is_used {
            all.1.push(Refusals {
                measurement: *measurement,
                refused: ratio
                    .points()
                    .map(|(time, ratio)| (time, f64::from(u8::from(ratio > 1.0))))
                    .collect(),
            });
        }
        // The gate is in hundredths of a standard deviation.
        let gate = estimator.parameter(log, gate).map(|gate| gate / 1e2);
        let normalized = gate.filter(|_| is_used).map(|gate| {
            ratio
                .points()
                .map(|(time, ratio)| (time, ratio * gate))
                .collect::<Series>()
        });
        let with_axes = raw.map(|raw| along_axes(raw, normalized.as_ref(), *measurement, axes));
        match (with_axes.filter(|innovations| !innovations.is_empty()), normalized) {
            (Some(innovations), _) => all.0.extend(innovations),
            (None, Some(normalized)) if *measurement != Measurement::Magnetometer => all.0.push(Innovations {
                measurement: *measurement,
                axis: "",
                raw: Series::new(),
                normalized,
                has_sign: false,
            }),
            _ => {}
        }
    }
    all
}

/// The innovations of `measurement` along each of `axes`, from the message `raw`. `size` is the size of all together over
/// their standard deviation, which is taken to be the same for each.
fn along_axes(
    raw: &Table,
    size: Option<&Series>,
    measurement: Measurement,
    axes: &[(&str, &'static str)],
) -> Vec<Innovations> {
    // Not every release writes every field.
    let present: Vec<(&'static str, &[f64])> = axes
        .iter()
        .filter_map(|(field, axis)| Some((*axis, raw.column(&[field])?)))
        .collect();
    let rows = new_rows(raw, &present);
    let count = libm::sqrt(present.len() as f64);
    let normalized = |(time, numbers): &(f64, Vec<f64>), number: f64| {
        let length = libm::sqrt(numbers.iter().map(|number| number * number).sum());
        let size = size?.at(*time, SAME_MOMENT)?;
        (length > 0.0).then(|| (*time, number / length * size * count))
    };
    (0..)
        .zip(&present)
        .map(|(place, (axis, _))| {
            let along = || rows.iter().filter_map(move |row| Some((row, *row.1.get(place)?)));
            Innovations {
                measurement,
                axis,
                raw: along().map(|((time, _), number)| (*time, number)).collect(),
                normalized: along().filter_map(|(row, number)| normalized(row, number)).collect(),
                has_sign: true,
            }
        })
        // An axis that never changes isn't used.
        .filter(|innovations| innovations.raw.without_repeats().len() > 1)
        .collect()
}

/// The time and the numbers of each row of `table` in which at least one of `columns` is new. The estimator is logged
/// more often than it gets measurements. Rows with a number that isn't finite are left out.
fn new_rows(table: &Table, columns: &[(&'static str, &[f64])]) -> Vec<(f64, Vec<f64>)> {
    let mut rows: Vec<(f64, Vec<f64>)> = Vec::new();
    for (row, time) in table.seconds().enumerate() {
        let numbers: Option<Vec<f64>> = columns
            .iter()
            .map(|(_, column)| column.get(row).copied().filter(|number| number.is_finite()))
            .collect();
        let is_new = |numbers: &Vec<f64>| rows.last().is_none_or(|(_, last)| last != numbers);
        if let Some(numbers) = numbers.filter(is_new) {
            rows.push((time, numbers));
        }
    }
    rows
}

/// What happened to the estimator, in the order of time.
fn events(log: &Tables, estimator: Estimator, end: f64) -> Vec<Event> {
    let mut events = Vec::new();
    if let Some(status) = estimator.message(log, 4) {
        events.extend(flagged(status, "FS", &FAULT_BITS, end));
        events.extend(flagged(status, "TS", &TIMEOUT_BITS, end));
        events.extend(position_resets(status));
        events.extend(core_changes(status));
    }
    events.extend(log.table("ERR", 0).into_iter().flat_map(errors));
    let telling = log
        .texts
        .iter()
        .filter(|text| TELLING_WORDS.iter().any(|words| text.text.contains(words)));
    events.extend(telling.map(|text| Event {
        time: text.time,
        duration: 0.0,
        kind: EventKind::Fault,
        text: format!("ArduPilot said \u{201c}{}\u{201d}", text.text),
    }));
    events.sort_by(|one, other| one.time.total_cmp(&other.time));
    events
}

/// The times in which each bit of the field called `name` was set, in `words`.
fn flagged(status: &Table, name: &str, words: &[&str], end: f64) -> Vec<Event> {
    let flags = status.series(&[name], 1.0).unwrap_or_default();
    let mut events = Vec::new();
    for (bit, text) in (0_u32..).zip(words) {
        let weight = libm::exp2(f64::from(bit));
        let is_on: Series = flags
            .points()
            .map(|(time, flags)| (time, libm::floor(flags / weight) % 2.0))
            .collect();
        events.extend(spans_of(&is_on, end).into_iter().map(|span| Event {
            time: span.start,
            duration: span.duration(),
            kind: EventKind::Fault,
            text: (*text).to_owned(),
        }));
    }
    events
}

/// The resets of the position, whose newest size is in `OFN` and `OFE`.
fn position_resets(status: &Table) -> Vec<Event> {
    let (Some(north), Some(east)) = (status.column(&["OFN"]), status.column(&["OFE"])) else {
        return Vec::new();
    };
    let mut last = None;
    status
        .seconds()
        .zip(north.iter().zip(east))
        .filter(|(_, size)| last.replace(*size).is_some_and(|before| before != *size))
        .map(|(time, (north, east))| Event::reset(time, State::HorizontalPosition, libm::hypot(*north, *east)))
        .collect()
}

/// When another core of the estimator took over.
fn core_changes(status: &Table) -> Vec<Event> {
    let primary = status.series(&["PI"], 1.0).unwrap_or_default().without_repeats();
    primary
        .points()
        .skip(1)
        .map(|(time, _)| Event {
            time,
            duration: 0.0,
            kind: EventKind::Handover,
            text: "ArduPilot changed to another core of its estimator, because the one in charge looked worse"
                .to_owned(),
        })
        .collect()
}

/// What the `ERR` messages say on the navigation.
fn errors(table: &Table) -> Vec<Event> {
    let (Some(subsystems), Some(codes)) = (table.column(&["Subsys"]), table.column(&["ECode"])) else {
        return Vec::new();
    };
    table
        .seconds()
        .zip(subsystems.iter().zip(codes))
        .filter_map(|(time, (subsystem, code))| {
            let (_, _, kind, text) = ERRORS
                .iter()
                .find(|(other, wrong, _, _)| is_code(*subsystem, *other) && is_code(*code, *wrong))?;
            Some(Event {
                time,
                duration: 0.0,
                kind: *kind,
                text: (*text).to_owned(),
            })
        })
        .collect()
}

/// How much the IMU of one instance of `VIBE` shook: the worst axis.
fn vibration(table: &Table) -> Option<Vibration> {
    let [x, y, z] = ["VibeX", "VibeY", "VibeZ"].map(|axis| table.column(&[axis]));
    let worst = x?.iter().zip(y?).zip(z?).map(|((x, y), z)| x.max(*y).max(*z));
    Some(Vibration {
        imu: table.instance,
        level: table.seconds().zip(worst).collect(),
        clipped: series(Some(table), &["Clip"], 1.0),
    })
}

/// The biases of the IMU. The log has those of the gyroscope in degrees per second.
fn biases(log: &Tables, estimator: Estimator) -> Vec<Bias> {
    let limit = estimator.parameter(log, "ACC_BIAS_LIM");
    let gyro = [("GX", "x"), ("GY", "y"), ("GZ", "z")].map(|(field, axis)| {
        let scale = 1_f64.to_radians();
        (BiasOf::Gyro, estimator.message(log, 1), field, axis, scale, None)
    });
    let accelerometer = [("AX", "x"), ("AY", "y"), ("AZ", "z")].map(|(field, axis)| {
        let message = estimator.message(log, 2);
        (BiasOf::Accelerometer, message, field, axis, 1.0, limit)
    });
    gyro.into_iter()
        .chain(accelerometer)
        .filter_map(|(of, message, field, axis, scale, limit)| {
            let bias = message?.series(&[field], scale)?;
            Some(Bias { of, axis, bias, limit })
        })
        .collect()
}

/// The thrust that was asked for. Planes log it in percent.
fn throttle(log: &Tables) -> Series {
    let throttle = series(log.table("CTUN", 0), &["ThO"], 1.0);
    let is_percent = throttle.numbers().iter().any(|number| *number > 1.5);
    let scale = if is_percent { 1e-2 } else { 1.0 };
    throttle.points().map(|(time, number)| (time, number * scale)).collect()
}

/// The fixes in `table`, which is `GPS`. Their accuracy is in the messages `GPA`.
fn fixes(log: &Tables, table: &Table) -> Vec<GnssFix> {
    let accuracy = log.table("GPA", table.instance);
    let horizontal = series(accuracy, &["HAcc"], 1.0);
    let vertical = series(accuracy, &["VAcc"], 1.0);
    let speed = series(accuracy, &["SAcc"], 1.0);
    let field = |name: &str, row: usize| {
        let number = table.column(&[name])?.get(row).copied();
        number.filter(|number| number.is_finite())
    };
    let known = |accuracy: &Series, time: f64| accuracy.at(time, SAME_MOMENT).filter(|accuracy| *accuracy > 0.0);
    table
        .seconds()
        .enumerate()
        .map(|(row, time)| {
            let velocity = match (field("Spd", row), field("GCrs", row), field("VZ", row)) {
                (Some(speed), Some(course), Some(down)) => {
                    let course = course.to_radians();
                    Some([speed * libm::cos(course), speed * libm::sin(course), down])
                }
                _ => None,
            };
            GnssFix {
                time,
                is_3d: field("Status", row).is_some_and(|status| status >= FIX_3D),
                place_deg: field("Lat", row).zip(field("Lng", row)).map(<[f64; 2]>::from),
                height: field("Alt", row),
                ellipsoidal_height: None,
                velocity,
                satellites: field("NSats", row),
                horizontal_accuracy: known(&horizontal, time),
                vertical_accuracy: known(&vertical, time),
                speed_accuracy: known(&speed, time),
                jamming: None,
                spoofing: None,
            }
        })
        .collect()
}

/// The delay that the fixes are taken to have. 0 stands for one that the driver chooses, and which the log doesn't say.
fn gnss_delay(log: &Tables) -> Option<SetDelay> {
    ["GPS1_DELAY_MS", "GPS_DELAY_MS"].iter().find_map(|name| {
        let milliseconds = log.parameter(&[name]).filter(|delay| *delay > 0.0)?;
        Some(SetDelay {
            parameter: (*name).to_owned(),
            delay: milliseconds / 1e3,
        })
    })
}

/// What the first IMU measured.
pub(in crate::logs) fn imu(log: &Tables) -> Vec<ImuSample> {
    log.table("IMU", 0).map_or_else(Vec::new, |table| {
        imu_samples(table, ["GyrX", "GyrY", "GyrZ"], ["AccX", "AccY", "AccZ"])
    })
}

/// The attitude that the estimator had.
pub(in crate::logs) fn attitudes(log: &Tables) -> Vec<Attitude> {
    let Some(table) = log.table("ATT", 0) else {
        return Vec::new();
    };
    numbers(table, ["Roll", "Pitch", "Yaw"])
        .map(|(time_us, [roll, pitch, heading])| {
            let attitude = Rot::<Body, Ned>::from_roll_pitch_heading(RollPitchHeading {
                roll: Angle::new::<angle::degree>(roll),
                pitch: Angle::new::<angle::degree>(pitch),
                heading: Angle::new::<angle::degree>(heading),
            });
            let quaternion = attitude.raw();
            Attitude {
                time_us,
                quaternion: [quaternion.w, quaternion.i, quaternion.j, quaternion.k],
            }
        })
        .collect()
}

/// What the first barometer, magnetometer and airspeed sensor measured.
pub(in crate::logs) fn aiding(log: &Tables) -> Vec<AidingSample> {
    let mut samples = Vec::new();
    if let Some(table) = log.table("BARO", 0) {
        let table = at_sample_times(table, "SMS", 1000);
        samples.extend(readings(&table, ["Press"], |[pressure]| Reading::Pressure(pressure)));
    }
    if let Some(table) = log.table("MAG", 0) {
        let table = at_sample_times(table, "S", 1);
        // The log has milligauss.
        samples.extend(readings(&table, ["MagX", "MagY", "MagZ"], |field| {
            Reading::Field(field.map(|component| component * 1e-3))
        }));
    }
    if let Some(table) = log.table("ARSP", 0) {
        // It doesn't say when the sample was taken.
        samples.extend(readings(table, ["Airspeed"], |[airspeed]| Reading::Airspeed(airspeed)));
    }
    samples
}

/// `table` at the times at which its samples were taken, and not at those at which its rows were written.
///
/// The first are in `field`, in units of `microseconds`. Where it has none, or 0, the time of the row stays.
fn at_sample_times(table: &Table, field: &str, microseconds: u64) -> Table {
    let mut table = table.clone();
    let taken = table.columns.remove(field).unwrap_or_default();
    for (time, taken) in table.time_us.iter_mut().zip(taken) {
        *time = sample_time(*time, taken, microseconds).unwrap_or(*time);
    }
    table
}

/// When a sample was taken that was `written` at this time in microseconds, if `taken` says so, in units of `microseconds`.
///
/// `taken` can be a number of 32 bits, which starts again from 0 after 71 minutes if it counts microseconds. So only how
/// much older than its row a sample is comes from it.
fn sample_time(written: u64, taken: f64, microseconds: u64) -> Option<u64> {
    const TURN: u64 = 1 << 32;
    let taken = Micros::from_seconds(taken / 1e6).filter(|taken| taken.0 > 0)?.0;
    let written = written.checked_div(microseconds)?;
    let age = written.wrapping_sub(taken) % TURN;
    // More than half a turn is a sample from after its row, which can't be.
    (age < TURN / 2).then(|| written.saturating_sub(age).saturating_mul(microseconds))
}

#[cfg(test)]
mod tests {
    use super::sample_time;

    #[test]
    fn a_sample_is_older_than_its_row() {
        assert_eq!(sample_time(1_100_300, 1_093_300.0, 1), Some(1_093_300));
        assert_eq!(sample_time(1_100_300, 1050.0, 1000), Some(1_050_000));
    }

    #[test]
    fn the_time_of_a_sample_goes_on_after_32_bits_are_full() {
        let turn = 1_u64 << 32;
        // Both after the turn, and only the row after it.
        assert_eq!(sample_time(turn + 9000, 2000.0, 1), Some(turn + 2000));
        assert_eq!(sample_time(turn + 9000, (turn - 1000) as f64, 1), Some(turn - 1000));
        // A log with more bits.
        assert_eq!(sample_time(turn + 9000, (turn + 2000) as f64, 1), Some(turn + 2000));
    }

    #[test]
    fn no_time_and_one_after_the_row_are_not_used() {
        for taken in [0.0, f64::NAN, -5.0, 1_200_000.0] {
            assert_eq!(sample_time(1_100_000, taken, 1), None, "{taken}");
        }
    }
}
