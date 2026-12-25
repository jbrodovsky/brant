//! A made-up flight of a multirotor, as PX4 would log it, with one thing wrong.

use std::f64::consts::TAU;

use rand_chacha::ChaCha8Rng;
use rand_core::SeedableRng;
use rand_distr::{Distribution, StandardNormal};

use super::UlogWriter;

/// When the vehicle takes off and lands, and when the log ends, in seconds.
const TAKE_OFF: f64 = 10.0;
const LANDING: f64 = 130.0;
const END_US: u64 = 140_000_000;
/// How long the fixes take to arrive, in seconds. It is PX4's default.
const DELAY: f64 = 0.11;
/// When something goes wrong that lasts for a while, in seconds.
const TROUBLE: std::ops::Range<f64> = 60.0..70.0;

/// What is wrong with a made-up flight.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Nothing.
    None,
    /// The velocity of GNSS has three times the noise that the estimator takes it to have.
    NoisyVelocity,
    /// The estimated height is always too high, by one standard deviation of the innovation.
    HeightOffset,
    /// The error of the position swings slowly.
    SwingingPosition,
    /// The receiver is 60 m off for 10 s. The estimator refuses this for 7 s, and then jumps there.
    GnssJump,
    /// The heading jumps by 40 degrees.
    HeadingReset,
    /// The IMU vibrates, and its accelerometer reaches the end of its range.
    Vibration,
    /// The bias of the accelerometer runs away.
    BiasDrift,
    /// The motors' current adds to the magnetic field.
    CompassInterference,
    /// The propellers' air changes the pressure at the barometer.
    BarometerWash,
    /// The fixes come 250 ms late instead of 110 ms.
    LateFixes,
    /// Samples of the IMU are missing for 150 ms.
    LostSamples,
    /// The receiver sends nothing for 10 s.
    GnssLoss,
}

/// The flight and its noise.
#[derive(Debug)]
struct Flight {
    fault: Fault,
    noise: ChaCha8Rng,
}

/// The ULog of a flight with this `fault`: two minutes in the air, with much acceleration, so that every rule of `brant
/// doctor` has what it needs. The same `fault` and `seed` give the same bytes.
pub fn px4_log(fault: Fault, seed: u64) -> Vec<u8> {
    let mut flight = Flight {
        fault,
        noise: ChaCha8Rng::seed_from_u64(seed),
    };
    let mut log = UlogWriter::new([1, 16, 0, 255]);
    log.parameter("EKF2_GPS_DELAY", 110);
    flight.add_vehicle(&mut log);
    flight.add_sensors(&mut log);
    flight.add_estimator(&mut log);
    flight.add_innovations(&mut log);
    log.finish()
}

/// Moments that are `step` microseconds apart, each also in seconds.
fn every(step: u64) -> impl Iterator<Item = (u64, f64)> {
    (0..)
        .map(move |count: u64| count.saturating_mul(step))
        .take_while(|time| *time < END_US)
        .map(|time| (time, time as f64 / 1e6))
}

/// 1 for yes, and 0 for no.
fn flag(is_on: bool) -> f64 {
    f64::from(u8::from(is_on))
}

fn is_flying(time: f64) -> bool {
    (TAKE_OFF..LANDING).contains(&time)
}

/// The height above the start, in m: a climb, a level part and a descent, at 3 m/s.
fn height(time: f64) -> f64 {
    (3.0 * (time - TAKE_OFF)).min(3.0 * (LANDING - time)).clamp(0.0, 30.0)
}

/// The velocity to the north and to the east, in m/s.
fn velocity(time: f64) -> [f64; 2] {
    if !is_flying(time) {
        return [0.0; 2];
    }
    [6.0 * libm::sin(TAU * time / 20.0), 4.0 * libm::sin(TAU * time / 13.0)]
}

/// The way to the north and to the east, in m, whose rate is the velocity.
fn place(time: f64) -> [f64; 2] {
    let time = time.clamp(TAKE_OFF, LANDING);
    let way = |speed: f64, period: f64| {
        let turn = |time: f64| libm::cos(TAU * time / period);
        speed * period / TAU * (turn(TAKE_OFF) - turn(time))
    };
    [way(6.0, 20.0), way(4.0, 13.0)]
}

fn throttle(time: f64) -> f64 {
    if is_flying(time) {
        0.5 + 0.15 * libm::sin(TAU * time / 7.0)
    } else {
        0.0
    }
}

/// How far the throttle is from that of a hover.
fn effort(time: f64) -> f64 {
    if is_flying(time) { throttle(time) - 0.5 } else { 0.0 }
}

impl Flight {
    fn has(&self, fault: Fault) -> bool {
        self.fault == fault
    }

    fn noise(&mut self, deviation: f64) -> f64 {
        let number: f64 = StandardNormal.sample(&mut self.noise);
        deviation * number
    }

    fn add_vehicle(&self, log: &mut UlogWriter) {
        log.topic(
            "vehicle_land_detected",
            &["landed"],
            every(1_000_000).map(|(time_us, time)| (time_us, vec![flag(!is_flying(time))])),
        );
        log.topic(
            "vehicle_thrust_setpoint",
            &["xyz[0]", "xyz[1]", "xyz[2]"],
            every(100_000).map(|(time_us, time)| (time_us, vec![0.0, 0.0, -throttle(time)])),
        );
        log.topic(
            "battery_status",
            &["current_a"],
            every(200_000).map(|(time_us, time)| (time_us, vec![1.0 + 40.0 * throttle(time)])),
        );
        let resets = |time: f64| {
            let heading = self.has(Fault::HeadingReset) && time >= TROUBLE.start;
            let position = self.has(Fault::GnssJump) && time >= TROUBLE.start + 7.0;
            [flag(heading), flag(position)]
        };
        let fields = [
            "vx",
            "vy",
            "vz",
            "z",
            "heading_reset_counter",
            "delta_heading",
            "xy_reset_counter",
            "delta_xy[0]",
            "delta_xy[1]",
        ];
        log.topic(
            "vehicle_local_position",
            &fields,
            every(100_000).map(|(time_us, time)| {
                let [north, east] = velocity(time);
                let [heading, position] = resets(time);
                let turn = 40_f64.to_radians() * heading;
                let climb = height(time + 0.05) - height(time - 0.05);
                let down = -climb / 0.1;
                let jump = 60.0 * position;
                (
                    time_us,
                    vec![north, east, down, -height(time), heading, turn, position, jump, 0.0],
                )
            }),
        );
    }

    fn add_sensors(&mut self, log: &mut UlogWriter) {
        let is_lost = |time: f64| self.has(Fault::LostSamples) && (60.0..60.15).contains(&time);
        log.topic(
            "sensor_combined",
            &["accelerometer_m_s2[2]"],
            every(5_000)
                .filter(|(_, time)| !is_lost(*time))
                .map(|(time_us, _)| (time_us, vec![-9.81])),
        );
        let interference = if self.has(Fault::CompassInterference) { 0.5 } else { 0.0 };
        let field: Vec<(u64, Vec<f64>)> = every(100_000)
            .map(|(time_us, time)| {
                let down = 0.4 + interference * effort(time) + self.noise(0.002);
                (time_us, vec![0.2, self.noise(0.002), down])
            })
            .collect();
        let fields = ["magnetometer_ga[0]", "magnetometer_ga[1]", "magnetometer_ga[2]"];
        log.topic("vehicle_magnetometer", &fields, field);
        self.add_fixes(log);
        let shakes = self.has(Fault::Vibration);
        let vibration: Vec<(u64, Vec<f64>)> = every(500_000)
            .map(|(time_us, time)| {
                let level = if is_flying(time) && shakes { 14.0 } else { 2.0 };
                let clipped = if shakes { 5.0 * (time - TAKE_OFF).max(0.0) } else { 0.0 };
                (time_us, vec![level + self.noise(0.2), 0.0, 0.0, libm::floor(clipped)])
            })
            .collect();
        let fields = [
            "accel_vibration_metric",
            "accel_clipping[0]",
            "accel_clipping[1]",
            "accel_clipping[2]",
        ];
        log.topic("vehicle_imu_status", &fields, vibration);
    }

    fn add_fixes(&mut self, log: &mut UlogWriter) {
        let delay = if self.has(Fault::LateFixes) { 0.25 } else { DELAY };
        let is_lost = |fault: Fault, time: f64| fault == Fault::GnssLoss && TROUBLE.contains(&time);
        let fault = self.fault;
        let fixes: Vec<(u64, Vec<f64>)> = every(200_000)
            .filter(|(_, time)| !is_lost(fault, *time))
            .map(|(time_us, time)| {
                let then = time - delay;
                let [mut north, east] = place(then);
                if self.has(Fault::GnssJump) && TROUBLE.contains(&time) {
                    north += 60.0;
                }
                let [north_speed, east_speed] = velocity(then).map(|speed| speed + self.noise(0.05));
                let latitude = 40.0 + (north + self.noise(0.1)) / 111_200.0;
                let longitude = -75.0 + (east + self.noise(0.1)) / (111_200.0 * libm::cos(40_f64.to_radians()));
                let height = 100.0 + height(then);
                let fix = vec![
                    3.0,
                    latitude,
                    longitude,
                    height,
                    north_speed,
                    east_speed,
                    0.0,
                    18.0,
                    0.8,
                    0.2,
                    1.0,
                    1.0,
                ];
                (time_us, fix)
            })
            .collect();
        let fields = [
            "fix_type",
            "latitude_deg",
            "longitude_deg",
            "altitude_msl_m",
            "vel_n_m_s",
            "vel_e_m_s",
            "vel_d_m_s",
            "satellites_used",
            "eph",
            "s_variance_m_s",
            "jamming_state",
            "spoofing_state",
        ];
        log.topic("vehicle_gps_position", &fields, fixes);
    }

    fn add_estimator(&mut self, log: &mut UlogWriter) {
        // Bit 2 is the use of GNSS, and bit 29 is that nothing holds the drift back.
        let modes = |time: f64| {
            if self.has(Fault::GnssLoss) && TROUBLE.contains(&time) {
                f64::from(1_u32 << 29)
            } else {
                4.0
            }
        };
        log.topic(
            "estimator_status",
            &["control_mode_flags", "filter_fault_flags"],
            every(200_000).map(|(time_us, time)| (time_us, vec![modes(time), 0.0])),
        );
        let runs_away = self.has(Fault::BiasDrift);
        let biases: Vec<(u64, Vec<f64>)> = every(1_000_000)
            .map(|(time_us, time)| {
                let learned = 0.05 * (1.0 - libm::exp(-time / 10.0));
                let drift = if runs_away { 0.006 * (time - 40.0).max(0.0) } else { 0.0 };
                let accelerometer = (learned + drift + self.noise(0.002)).min(0.4);
                (time_us, vec![0.001, 0.002, -0.001, accelerometer, 0.01, -0.02, 0.4])
            })
            .collect();
        let fields = [
            "gyro_bias[0]",
            "gyro_bias[1]",
            "gyro_bias[2]",
            "accel_bias[0]",
            "accel_bias[1]",
            "accel_bias[2]",
            "accel_bias_limit",
        ];
        log.topic("estimator_sensor_bias", &fields, biases);
    }

    fn add_innovations(&mut self, log: &mut UlogWriter) {
        let size = if self.has(Fault::NoisyVelocity) { 3.0 } else { 0.8 };
        self.add_source(log, "gnss_vel", 3, 0.3, |flight, _, _| flight.noise(size));
        let (swings, jumps) = (self.has(Fault::SwingingPosition), self.has(Fault::GnssJump));
        self.add_source(log, "gnss_pos", 2, 1.0, |flight, time, axis| {
            let swing = if swings {
                1.5 * libm::sin(TAU * time / 15.0)
            } else {
                0.0
            };
            // The prediction minus the measurement, until the estimator takes the measurement over.
            let is_off = jumps && axis == 0 && (TROUBLE.start..TROUBLE.start + 7.0).contains(&time);
            swing + flight.noise(0.5) - if is_off { 60.0 } else { 0.0 }
        });
        let offset = if self.has(Fault::HeightOffset) { 1.0 } else { 0.0 };
        let wash = if self.has(Fault::BarometerWash) { 8.0 } else { 0.0 };
        self.add_source(log, "baro_hgt", 1, 1.0, |flight, time, _| {
            offset + wash * effort(time) + flight.noise(0.5)
        });
        self.add_source(log, "mag", 3, 0.02, |flight, _, _| flight.noise(0.8));
    }

    /// Adds the innovations of one sensor along so many `axes`, whose standard deviation is `sigma`. `normalized` gives
    /// the one at a time along an axis, in standard deviations. One of more than 15 is refused.
    fn add_source(
        &mut self,
        log: &mut UlogWriter,
        name: &str,
        axes: usize,
        sigma: f64,
        normalized: impl Fn(&mut Self, f64, usize) -> f64,
    ) {
        let element = |field: &str, axis: usize| {
            if axes == 1 {
                field.to_owned()
            } else {
                format!("{field}[{axis}]")
            }
        };
        let mut fields: Vec<String> = (0..axes).map(|axis| element("innovation", axis)).collect();
        fields.extend((0..axes).map(|axis| element("innovation_variance", axis)));
        fields.extend(["innovation_rejected", "fused"].map(str::to_owned));
        let names: Vec<&str> = fields.iter().map(String::as_str).collect();
        let rows: Vec<(u64, Vec<f64>)> = every(200_000)
            .map(|(time_us, time)| {
                let numbers: Vec<f64> = (0..axes).map(|axis| normalized(self, time, axis)).collect();
                let is_refused = numbers.iter().any(|number| number.abs() > 15.0);
                let mut row: Vec<f64> = numbers.iter().map(|number| number * sigma).collect();
                row.extend(std::iter::repeat_n(sigma * sigma, axes));
                row.extend([flag(is_refused), flag(!is_refused)]);
                (time_us, row)
            })
            .collect();
        log.topic(&format!("estimator_aid_src_{name}"), &names, rows);
    }
}
