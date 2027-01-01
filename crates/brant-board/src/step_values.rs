//! What the autopilot made of one step, as numbers that two computers can be compared by.

use core::iter;

use brant_flight::CommanderStatus;
use strapdown::{Micros, NavSolution};

/// How many numbers there are for each step.
pub const VALUES: usize = 48;
/// How many bytes the values of one step take.
pub const STEP_BYTES: usize = 8 * VALUES;

/// What each of the values is, in their order.
pub const VALUE_NAMES: [&str; VALUES] = [
    "time [us]",
    "armed",
    "ready to arm",
    "mode",
    "item of the mission",
    "on the ground",
    "actuator 1",
    "actuator 2",
    "actuator 3",
    "actuator 4",
    "time of the solution [us]",
    "position x [m]",
    "position y [m]",
    "position z [m]",
    "velocity x [m/s]",
    "velocity y [m/s]",
    "velocity z [m/s]",
    "attitude w",
    "attitude x",
    "attitude y",
    "attitude z",
    "accelerometer bias forward [m/s^2]",
    "accelerometer bias right [m/s^2]",
    "accelerometer bias down [m/s^2]",
    "gyroscope bias forward [rad/s]",
    "gyroscope bias right [rad/s]",
    "gyroscope bias down [rad/s]",
    "position covariance north [m^2]",
    "position covariance east [m^2]",
    "position covariance down [m^2]",
    "position covariance north-east [m^2]",
    "position covariance north-down [m^2]",
    "position covariance east-down [m^2]",
    "velocity covariance north [m^2/s^2]",
    "velocity covariance east [m^2/s^2]",
    "velocity covariance down [m^2/s^2]",
    "velocity covariance north-east [m^2/s^2]",
    "velocity covariance north-down [m^2/s^2]",
    "velocity covariance east-down [m^2/s^2]",
    "attitude covariance north [rad^2]",
    "attitude covariance east [rad^2]",
    "attitude covariance down [rad^2]",
    "attitude covariance north-east [rad^2]",
    "attitude covariance north-down [rad^2]",
    "attitude covariance east-down [rad^2]",
    "noise of the IMU",
    "gave up",
    "failed",
];

/// What the autopilot made of one step.
///
/// They are compared bit by bit, so that even two zeros with different signs count as different.
#[derive(Clone, Copy, Debug)]
pub struct StepValues(pub [f64; VALUES]);

impl StepValues {
    /// Those of the step at `now`, after which the autopilot says `status`, sets the actuators to `actuators` in SI units
    /// and believes the `solution`.
    pub fn new(now: Micros, status: &CommanderStatus, actuators: [f64; 4], solution: Option<&NavSolution>) -> Self {
        let mut values = [0.0; VALUES];
        let numbers = status_values(now, status)
            .into_iter()
            .chain(actuators)
            .chain(solution_values(solution))
            .chain(trouble_values(status));
        for (value, number) in values.iter_mut().zip(numbers) {
            *value = number;
        }
        Self(values)
    }

    /// When the step was, in microseconds.
    pub const fn time_us(&self) -> f64 {
        self.0[0]
    }

    /// Whether the vehicle was armed after the step.
    pub fn is_armed(&self) -> bool {
        self.0[1] > 0.0
    }

    /// The bits of all values, the lowest byte first.
    pub fn to_bytes(&self) -> [u8; STEP_BYTES] {
        let mut bytes = [0; STEP_BYTES];
        let (numbers, _) = bytes.as_chunks_mut::<8>();
        for (number, value) in numbers.iter_mut().zip(&self.0) {
            *number = value.to_le_bytes();
        }
        bytes
    }

    /// The values with these bits.
    pub fn from_bytes(bytes: &[u8; STEP_BYTES]) -> Self {
        let mut values = [0.0; VALUES];
        let (numbers, _) = bytes.as_chunks::<8>();
        for (value, number) in values.iter_mut().zip(numbers) {
            *value = f64::from_le_bytes(*number);
        }
        Self(values)
    }

    /// The first value that isn't the same in `other`, bit by bit: its name, this one and the other one.
    pub fn first_difference(&self, other: &Self) -> Option<(&'static str, f64, f64)> {
        let pairs = self.0.iter().zip(&other.0);
        VALUE_NAMES
            .iter()
            .zip(pairs)
            .find(|(_, (own, other))| own.to_bits() != other.to_bits())
            .map(|(name, (own, other))| (*name, *own, *other))
    }
}

fn number(is_so: bool) -> f64 {
    f64::from(u8::from(is_so))
}

fn status_values(now: Micros, status: &CommanderStatus) -> [f64; 6] {
    let time = now.0 as f64;
    match status {
        CommanderStatus::Disarmed(disarmed) => [time, 0.0, number(disarmed.ready.is_ok()), 0.0, 0.0, 1.0],
        CommanderStatus::Armed(armed) => [
            time,
            1.0,
            0.0,
            f64::from(armed.stage.mode as u8),
            armed.stage.item as f64,
            number(armed.is_on_the_ground),
        ],
    }
}

fn trouble_values(status: &CommanderStatus) -> [f64; 3] {
    match status {
        CommanderStatus::Disarmed(disarmed) => [
            disarmed
                .noisy_imu
                .map_or(1.0, |noisy| noisy.excess.accel.max(noisy.excess.gyro)),
            number(disarmed.gave_up.is_some()),
            number(disarmed.failed.is_some()),
        ],
        CommanderStatus::Armed(_) => [1.0, 0.0, 0.0],
    }
}

/// Zeros, as long as there is no solution.
fn solution_values(solution: Option<&NavSolution>) -> [f64; 35] {
    let mut values = [0.0; 35];
    let Some(solution) = solution else {
        return values;
    };
    let attitude = solution.attitude.raw();
    let states = iter::once(solution.time.0 as f64)
        .chain(solution.position.si().iter().copied())
        .chain(solution.velocity.si().iter().copied())
        .chain([attitude.w, attitude.i, attitude.j, attitude.k])
        .chain(solution.accel_bias.si().iter().copied())
        .chain(solution.gyro_bias.si().iter().copied());
    let covariances = [
        solution.position_covariance.si(),
        solution.velocity_covariance.si(),
        solution.attitude_covariance.si(),
    ];
    let uncertain = covariances
        .into_iter()
        .flat_map(|matrix| [matrix.m11, matrix.m22, matrix.m33, matrix.m12, matrix.m13, matrix.m23]);
    for (value, number) in values.iter_mut().zip(states.chain(uncertain)) {
        *value = number;
    }
    values
}
