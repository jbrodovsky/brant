//! IMUs that fail in a simulated flight.

use strapdown::nalgebra::Vector3;
use strapdown::{ImuId, ImuIncrement, Micros, SensorEvent, SensorSample, SpareImuSample, Vec3};

use super::error::{FlightError, Section};
use super::world::simulator_source;
use crate::config::{FlightConfig, ImuFailureConfig, ImuFailureKind};

/// The IMUs that fail in a flight, for a program that lets another autopilot fly in the same
/// [world](super::multirotor_on_the_ground). [`run`](super::run) has them by itself.
#[derive(Clone, Debug, Default)]
pub struct ImuFailures(Vec<ImuFailure>);

/// One of them.
#[derive(Clone, Copy, Debug)]
struct ImuFailure {
    imu: ImuId,
    kind: ImuFailureKind,
    begin: Micros,
    end: Micros,
    /// In rad/s.
    gyro: Vector3<f64>,
    /// In m/s^2.
    accel: Vector3<f64>,
    /// The last sample before it began.
    last: Option<ImuIncrement>,
}

impl ImuFailures {
    /// The failures that `config` asks for.
    ///
    /// # Errors
    ///
    /// Returns a [`FlightError`] if one of them is of an IMU that the vehicle doesn't have, or has a number that can't be
    /// used.
    pub fn new(config: &FlightConfig) -> Result<Self, FlightError> {
        let source = simulator_source(&config.source)?;
        let imus = config.sensors_on_board().imu.len();
        (source.imu_failure.iter().zip(1..))
            .map(|(failure, number)| ImuFailure::new(failure, number, imus))
            .collect::<Result<_, _>>()
            .map(Self)
    }

    /// What comes of an `event`, or `None` if nothing does.
    pub fn change(&mut self, event: SensorEvent) -> Option<SensorEvent> {
        let (imu, increment) = match event.sample {
            SensorSample::Imu(increment) => (ImuId::FIRST, increment),
            SensorSample::SpareImu(sample) => (sample.imu, sample.increment),
            _ => return Some(event),
        };
        let mut failures = self.0.iter_mut().filter(|failure| failure.imu == imu);
        let increment = failures.try_fold(increment, |increment, failure| {
            failure.change(event.measured_at, increment)
        })?;
        let sample = if imu == ImuId::FIRST {
            SensorSample::Imu(increment)
        } else {
            SensorSample::SpareImu(SpareImuSample { imu, increment })
        };
        Some(SensorEvent { sample, ..event })
    }
}

impl ImuFailure {
    /// The failure with this `number`, counted from 1, of a vehicle with so many `imus`.
    fn new(config: &ImuFailureConfig, number: usize, imus: usize) -> Result<Self, FlightError> {
        let section = Section::new(&format!("`[[source.imu_failure]]` number {number}"));
        if usize::from(config.imu) >= imus {
            return Err(section.refuse(format!(
                "imu: the vehicle has {imus}, and the number of the first is 0, so there is no number {}",
                config.imu
            )));
        }
        let begin = section.zero_or_more("begin_s", config.begin_s)?;
        let micros = |key: &str, seconds| {
            Micros::from_seconds(seconds)
                .ok_or_else(|| section.refuse(format!("{key}: it can't be counted in microseconds")))
        };
        let end = match config.duration_s {
            None => Micros(u64::MAX),
            Some(duration) => micros("duration_s", begin + section.more_than_zero("duration_s", duration)?)?,
        };
        for (key, numbers) in [("gyro_rad_s", config.gyro_rad_s), ("accel_m_s2", config.accel_m_s2)] {
            for number in numbers {
                section.finite(key, number)?;
            }
        }
        let (gyro, accel) = (Vector3::from(config.gyro_rad_s), Vector3::from(config.accel_m_s2));
        let says_how_much = gyro != Vector3::zeros() || accel != Vector3::zeros();
        match config.kind {
            ImuFailureKind::Jumps | ImuFailureKind::Drifts if !says_how_much => {
                Err(section.refuse("gyro_rad_s or accel_m_s2: one of them has to say how far off the IMU is"))
            }
            ImuFailureKind::Stops | ImuFailureKind::Sticks if says_how_much => {
                Err(section.refuse("gyro_rad_s and accel_m_s2: they are only for an IMU that jumps or drifts"))
            }
            kind => Ok(Self {
                imu: ImuId(config.imu),
                kind,
                begin: micros("begin_s", begin)?,
                end,
                gyro,
                accel,
                last: None,
            }),
        }
    }

    /// What the IMU sends instead of the `sample` that ends at `time`.
    fn change(&mut self, time: Micros, sample: ImuIncrement) -> Option<ImuIncrement> {
        if time < self.begin || time >= self.end {
            self.last = Some(sample);
            return Some(sample);
        }
        let seconds = time.since(self.begin).unwrap_or_default().as_seconds();
        let times = match self.kind {
            ImuFailureKind::Stops => return None,
            ImuFailureKind::Sticks => return Some(self.last.unwrap_or(sample)),
            ImuFailureKind::Jumps => 1.0,
            ImuFailureKind::Drifts => seconds,
        };
        let times = times * sample.interval.as_seconds();
        Some(ImuIncrement {
            angle: sample.angle + Vec3::from_si(self.gyro * times),
            velocity: sample.velocity + Vec3::from_si(self.accel * times),
            ..sample
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const INTERVAL: Micros = Micros(4_000);

    /// A sample of this IMU that ends at `time`. Its size says which one it is.
    fn sample(imu: u8, time: u64) -> SensorEvent {
        let increment = ImuIncrement {
            angle: Vec3::from_si(Vector3::new(time as f64, 0.0, 0.0)),
            velocity: Vec3::zeros(),
            interval: INTERVAL,
        };
        let imu = ImuId(imu);
        SensorEvent {
            measured_at: Micros(time),
            available_at: Micros(time),
            sample: match imu {
                ImuId::FIRST => SensorSample::Imu(increment),
                _ => SensorSample::SpareImu(SpareImuSample { imu, increment }),
            },
        }
    }

    fn failing(kind: ImuFailureKind) -> ImuFailures {
        let config = ImuFailureConfig {
            imu: 1,
            kind,
            begin_s: 1.0,
            duration_s: Some(1.0),
            gyro_rad_s: [0.0; 3],
            accel_m_s2: match kind {
                ImuFailureKind::Jumps | ImuFailureKind::Drifts => [0.0, 0.0, 2.0],
                _ => [0.0; 3],
            },
        };
        ImuFailures(vec![ImuFailure::new(&config, 1, 2).unwrap()])
    }

    /// The angle and the velocity that are left of the sample of IMU 1 at `time`, in SI units.
    fn left(failures: &mut ImuFailures, time: u64) -> Option<(f64, f64)> {
        let SensorSample::SpareImu(sample) = failures.change(sample(1, time))?.sample else {
            panic!("it is from another IMU now");
        };
        Some((sample.increment.angle.si().x, sample.increment.velocity.si().z))
    }

    #[test]
    fn only_the_imu_that_fails_changes_and_only_then() {
        for kind in [
            ImuFailureKind::Stops,
            ImuFailureKind::Sticks,
            ImuFailureKind::Jumps,
            ImuFailureKind::Drifts,
        ] {
            let mut failures = failing(kind);
            for time in [996_000, 1_500_000, 2_000_000] {
                assert_eq!(failures.change(sample(0, time)), Some(sample(0, time)));
            }
            for time in [996_000, 2_000_000] {
                assert_eq!(failures.change(sample(1, time)), Some(sample(1, time)));
            }
        }
    }

    #[test]
    fn each_kind_does_what_it_says() {
        let at_first_and_later = |kind| {
            let mut failures = failing(kind);
            left(&mut failures, 996_000);
            [1_000_000, 1_500_000].map(|time| left(&mut failures, time))
        };
        assert_eq!(at_first_and_later(ImuFailureKind::Stops), [None, None]);
        assert_eq!(at_first_and_later(ImuFailureKind::Sticks), [Some((996_000.0, 0.0)); 2]);
        let jumps = [Some((1_000_000.0, 0.008)), Some((1_500_000.0, 0.008))];
        assert_eq!(at_first_and_later(ImuFailureKind::Jumps), jumps);
        let drifts = [Some((1_000_000.0, 0.0)), Some((1_500_000.0, 0.004))];
        assert_eq!(at_first_and_later(ImuFailureKind::Drifts), drifts);
    }
}
