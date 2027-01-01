//! What a log says about the navigation, as numbers over time with a name each.

use crate::logs::flight::{BiasOf, Flight, GnssFix, Measurement, Threat};
use crate::logs::recording::{Attitude, ImuSample};
use crate::logs::series::Series;

/// The axes of the vehicle: forward, right and down.
const BODY: [&str; 3] = ["x", "y", "z"];
/// The axes of a velocity.
const NED: [&str; 3] = ["north", "east", "down"];

/// A part of a sample of `T`: its name, its unit and how to get it.
type Part<T, N> = (&'static str, &'static str, fn(&T) -> N);

/// A number over time.
#[derive(Clone, Debug, PartialEq)]
pub(in crate::logs) struct Signal {
    /// Its name, such as `imu.rate.x`.
    pub name: String,
    /// Its unit, such as `rad/s`. Empty if it has none.
    pub unit: &'static str,
    pub series: Series,
}

impl Signal {
    fn new(name: impl Into<String>, unit: &'static str, series: impl IntoIterator<Item = (f64, f64)>) -> Self {
        Self {
            name: name.into(),
            unit,
            series: series.into_iter().collect(),
        }
    }
}

/// All signals that have a number. What the IMU measured and the attitude aren't part of the `flight`.
pub(in crate::logs) fn signals(flight: &Flight, imu: &[ImuSample], attitudes: &[Attitude]) -> Vec<Signal> {
    let mut signals = motion(imu, attitudes);
    signals.extend(vehicle(flight));
    signals.extend(estimator(flight));
    for (receiver, fixes) in flight.gnss.iter().enumerate() {
        signals.extend(receiver_signals(receiver, fixes));
    }
    signals.retain(|signal| !signal.series.is_empty());
    signals
}

fn seconds(time_us: u64) -> f64 {
    time_us as f64 * 1e-6
}

/// What the IMU measured, and the attitude of the autopilot's estimator.
fn motion(imu: &[ImuSample], attitudes: &[Attitude]) -> Vec<Signal> {
    let mut signals = Vec::new();
    let measured: [Part<ImuSample, [f64; 3]>; 2] = [
        ("rate", "rad/s", |sample| sample.rate),
        ("force", "m/s^2", |sample| sample.force),
    ];
    for (what, unit, along) in measured {
        for (index, axis) in BODY.into_iter().enumerate() {
            let points = imu
                .iter()
                .filter_map(|sample| Some((seconds(sample.time_us), *along(sample).get(index)?)));
            signals.push(Signal::new(format!("imu.{what}.{axis}"), unit, points));
        }
    }
    for (index, part) in ["w", "x", "y", "z"].into_iter().enumerate() {
        let points = attitudes
            .iter()
            .filter_map(|attitude| Some((seconds(attitude.time_us), *attitude.quaternion.get(index)?)));
        signals.push(Signal::new(format!("attitude.{part}"), "", points));
    }
    signals
}

/// How the vehicle moved, and what may have disturbed its sensors.
fn vehicle(flight: &Flight) -> Vec<Signal> {
    let mut signals = vec![
        Signal::new("height", "m", flight.height.points()),
        Signal::new("throttle", "", flight.throttle.points()),
        Signal::new("current", "A", flight.current.points()),
        Signal::new("vibration.computed", "m/s^2", flight.computed_vibration.points()),
    ];
    for (axis, velocity) in NED.into_iter().zip(&flight.velocity) {
        signals.push(Signal::new(format!("velocity.{axis}"), "m/s", velocity.points()));
    }
    for vibration in &flight.vibrations {
        let imu = vibration.imu;
        signals.push(Signal::new(
            format!("vibration.{imu}"),
            "m/s^2",
            vibration.level.points(),
        ));
        signals.push(Signal::new(format!("clipped.{imu}"), "", vibration.clipped.points()));
    }
    for (index, strength) in flight.magnetic_strengths.iter().enumerate() {
        signals.push(Signal::new(
            format!("magnetic_strength.{index}"),
            "gauss",
            strength.points(),
        ));
    }
    signals
}

/// What the autopilot's estimator made of the measurements.
fn estimator(flight: &Flight) -> Vec<Signal> {
    let mut signals = Vec::new();
    for innovations in &flight.innovations {
        let measurement = innovations.measurement;
        let mut name = snake_case(measurement);
        if !innovations.axis.is_empty() {
            name = format!("{name}.{}", innovations.axis.replace(' ', "_"));
        }
        let raw = innovations.raw.points();
        signals.push(Signal::new(format!("innovation.{name}"), measurement.unit(), raw));
        let normalized = innovations.normalized.points();
        signals.push(Signal::new(format!("normalized_innovation.{name}"), "", normalized));
    }
    for refusals in &flight.refusals {
        let name = format!("refused.{}", snake_case(refusals.measurement));
        signals.push(Signal::new(name, "", refusals.refused.points()));
    }
    for bias in &flight.biases {
        let (sensor, unit) = match bias.of {
            BiasOf::Gyro => ("gyro", "rad/s"),
            BiasOf::Accelerometer => ("accelerometer", "m/s^2"),
        };
        signals.push(Signal::new(
            format!("bias.{sensor}.{}", bias.axis),
            unit,
            bias.bias.points(),
        ));
    }
    signals
}

/// The name of a measurement, such as `gnss_position`.
fn snake_case(measurement: Measurement) -> String {
    measurement.to_string().to_lowercase().replace(' ', "_")
}

/// What one receiver said, at the times at which the autopilot got it.
fn receiver_signals(receiver: usize, fixes: &[GnssFix]) -> Vec<Signal> {
    let parts: [Part<GnssFix, Option<f64>>; 14] = [
        ("is_3d", "", |fix| Some(f64::from(u8::from(fix.is_3d)))),
        ("latitude", "deg", |fix| fix.place_deg.map(|[latitude, _]| latitude)),
        ("longitude", "deg", |fix| fix.place_deg.map(|[_, longitude]| longitude)),
        ("height", "m", |fix| fix.height),
        ("ellipsoidal_height", "m", |fix| fix.ellipsoidal_height),
        ("velocity.north", "m/s", |fix| fix.velocity.map(|[north, _, _]| north)),
        ("velocity.east", "m/s", |fix| fix.velocity.map(|[_, east, _]| east)),
        ("velocity.down", "m/s", |fix| fix.velocity.map(|[_, _, down]| down)),
        ("satellites", "", |fix| fix.satellites),
        ("horizontal_accuracy", "m", |fix| fix.horizontal_accuracy),
        ("vertical_accuracy", "m", |fix| fix.vertical_accuracy),
        ("speed_accuracy", "m/s", |fix| fix.speed_accuracy),
        ("jamming", "", |fix| fix.jamming.map(level)),
        ("spoofing", "", |fix| fix.spoofing.map(level)),
    ];
    parts
        .into_iter()
        .map(|(part, unit, of)| {
            let points = fixes.iter().filter_map(|fix| Some((fix.time, of(fix)?)));
            Signal::new(format!("gnss.{receiver}.{part}"), unit, points)
        })
        .collect()
}

/// 0 for no threat, 1 for a suspected one and 2 for a certain one.
const fn level(threat: Threat) -> f64 {
    match threat {
        Threat::Absent => 0.0,
        Threat::Suspected => 1.0,
        Threat::Certain => 2.0,
    }
}
