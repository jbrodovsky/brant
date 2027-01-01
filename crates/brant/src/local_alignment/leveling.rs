//! How a vehicle leans, and the bias of its gyroscope, from an IMU at rest.

use strapdown::nalgebra::Matrix3;
use strapdown::uom::si::angle::radian;
use strapdown::uom::si::angular_velocity::radian_per_second;
use strapdown::uom::si::f64::{Acceleration, Angle, AngularVelocity, Length, MagneticFluxDensity};
use strapdown::{
    AngularRate, BiasSigmas, Body, HiddenMovement, ImuIncrement, InsNoise, LinearAcceleration, LinearVelocity, Micros,
    Missing, Movement, NavError, RotationVector, Standstill, Vec3,
};

use super::agreement::beyond_doubt;
use super::{check_deviation, check_more_than_zero};

/// How old the newest IMU data may be, so that the vehicle is still said to stand.
const IMU_SILENCE: Micros = Micros(500_000);
const SECOND: Micros = Micros(1_000_000);
/// For how many seconds a vehicle has to stand. The sentence of [`Missing::Time`] says the same.
const SECONDS: usize = 10;
/// How many of the first seconds are compared with as many of the newest.
const HALF: usize = 5;

/// What an IMU at rest is told for [`LocalAlignmentConfig::imu`](super::LocalAlignmentConfig::imu).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LevelingConfig {
    /// The noise of the IMU, as the estimator is told. That of the accelerometer has to be more than zero: without any,
    /// every reading would show a tilt.
    pub noise: InsNoise,
    /// How large the biases of the sensors can be. The start has them as its uncertainty, but for that of the gyroscope,
    /// which is measured.
    pub biases: BiasSigmas,
    /// What still counts as standing. If the vehicle isn't found to stand, [`Missing::Moving`] shows what it measured
    /// against these.
    pub limits: Movement,
}

impl LevelingConfig {
    /// The settings for an IMU with `noise` and `biases`, with the [limits](Movement::limits) that follow from them.
    pub fn new(noise: &InsNoise, biases: BiasSigmas) -> Self {
        Self {
            noise: *noise,
            biases,
            limits: Movement::limits(noise, &biases),
        }
    }

    /// Checks all but the limits, which [`Standstill::new`] checks.
    fn check(&self) -> Result<(), NavError> {
        let Self { noise, biases, .. } = self;
        check_more_than_zero(noise.accel.si(), "accelerometer noise")?;
        let named = [
            (noise.gyro.si(), "gyroscope noise"),
            (noise.accel_bias.si(), "accelerometer bias walk"),
            (noise.gyro_bias.si(), "gyroscope bias walk"),
            (biases.accel.value, "accelerometer bias sigma"),
            (biases.gyro.value, "gyroscope bias sigma"),
            (biases.baro.value, "barometer bias sigma"),
            (biases.mag.value, "magnetometer bias sigma"),
        ];
        named
            .into_iter()
            .try_for_each(|(deviation, what)| check_deviation(deviation, what))
    }
}

/// How a vehicle leans, and what its gyroscope reads although it stands.
pub(super) struct Level {
    /// When that was: at the end of the IMU data.
    pub(super) time: Micros,
    pub(super) roll: Angle,
    pub(super) pitch: Angle,
    /// The deviation of both.
    pub(super) tilt_sigma: Angle,
    pub(super) gyro_bias: Vec3<Body, AngularRate>,
    /// How uncertain the biases of all sensors are.
    pub(super) biases: BiasSigmas,
}

impl Level {
    /// That of a vehicle on a plane. Nothing there asks for a tilt or a bias, so these are zero.
    pub(super) fn on_a_plane(now: Micros) -> Self {
        Self {
            time: now,
            roll: Angle::default(),
            pitch: Angle::default(),
            tilt_sigma: Angle::default(),
            gyro_bias: Vec3::zeros(),
            biases: BiasSigmas {
                accel: Acceleration::default(),
                gyro: AngularVelocity::default(),
                baro: Length::default(),
                mag: MagneticFluxDensity::default(),
            },
        }
    }
}

/// IMU data added up over some time.
#[derive(Debug, Clone, Copy)]
struct ImuSum {
    angle: Vec3<Body, RotationVector>,
    velocity: Vec3<Body, LinearVelocity>,
    duration: Micros,
}

impl ImuSum {
    fn zero() -> Self {
        Self {
            angle: Vec3::zeros(),
            velocity: Vec3::zeros(),
            duration: Micros(0),
        }
    }

    fn of_all(parts: &[Self]) -> Self {
        parts.iter().fold(Self::zero(), |all, part| all.and(part))
    }

    fn and(&self, next: &Self) -> Self {
        Self {
            angle: self.angle + next.angle,
            velocity: self.velocity + next.velocity,
            duration: later(self.duration, next.duration),
        }
    }

    /// The mean. NaN if nothing was added.
    fn specific_force(&self) -> Vec3<Body, LinearAcceleration> {
        self.velocity / self.duration.as_time()
    }

    /// The mean. NaN if nothing was added.
    fn rate(&self) -> Vec3<Body, AngularRate> {
        self.angle / self.duration.as_time()
    }

    /// The variance that white noise of this density leaves in the mean.
    fn averaged(&self, density: f64) -> f64 {
        density * density / self.duration.as_seconds()
    }

    /// The variance of how far a random walk of this density is at the end from its mean over all this time.
    fn walked(&self, density: f64) -> f64 {
        density * density * self.duration.as_seconds() / 3.0
    }
}

impl From<&ImuIncrement> for ImuSum {
    fn from(increment: &ImuIncrement) -> Self {
        Self {
            angle: increment.angle,
            velocity: increment.velocity,
            duration: increment.interval,
        }
    }
}

const fn later(time: Micros, by: Micros) -> Micros {
    Micros(time.0.saturating_add(by.0))
}

/// What the IMU measured since the vehicle stands.
#[derive(Debug, Clone, Copy)]
pub(super) struct Rest {
    since: Micros,
    end: Micros,
    /// The movement that ended the rest before this one, if the IMU didn't show it at once.
    after: Option<HiddenMovement>,
    /// The first seconds, to compare the newest with.
    first: ImuSum,
    /// The newest full seconds. Those that are still to come are empty, and at the front.
    seconds: [ImuSum; SECONDS],
    /// The one that goes on.
    current: ImuSum,
}

impl Rest {
    fn since(since: Micros, after: Option<HiddenMovement>) -> Self {
        Self {
            since,
            end: since,
            after,
            first: ImuSum::zero(),
            seconds: [ImuSum::zero(); SECONDS],
            current: ImuSum::zero(),
        }
    }

    /// Adds what the IMU measured next. At the end of each second, it returns how far the vehicle has tilted since it
    /// came to stand, if the noise and the walk of the bias don't explain it.
    fn add(&mut self, increment: &ImuIncrement, noise: &InsNoise) -> Option<HiddenMovement> {
        self.current = self.current.and(&increment.into());
        self.end = later(self.end, increment.interval);
        if self.current.duration < SECOND {
            return None;
        }
        if self.first.duration.0 < SECOND.0.saturating_mul(HALF as u64) {
            self.first = self.first.and(&self.current);
        }
        self.seconds.rotate_left(1);
        let [.., newest] = &mut self.seconds;
        *newest = self.current;
        self.current = ImuSum::zero();
        self.tilted(noise)
    }

    fn tilted(&self, noise: &InsNoise) -> Option<HiddenMovement> {
        if !self.is_long_enough() {
            return None;
        }
        let newest = ImuSum::of_all(self.seconds.split_at(HALF).1);
        let [before, after] = [&self.first, &newest].map(|part| *part.specific_force().si());
        let averaged = self.first.averaged(noise.accel.si()) + newest.averaged(noise.accel.si());
        let walk = noise.accel_bias.si();
        let walked = walk * walk * self.stood().as_seconds();
        // For small angles, the turn from one to the other in radians.
        let turn = before.cross(&after) / before.norm_squared();
        let variance = Matrix3::from_diagonal_element((averaged + walked) / before.norm_squared());
        beyond_doubt(&turn, &variance).map(|turn| HiddenMovement::Tilt(Angle::new::<radian>(turn)))
    }

    const fn is_long_enough(&self) -> bool {
        let [oldest, ..] = &self.seconds;
        oldest.duration.0 > 0
    }

    pub(super) fn stood(&self) -> Micros {
        self.end.since(self.since).unwrap_or_default()
    }

    /// Why this rest is too short for a start, if it is.
    pub(super) fn too_short(&self) -> Option<Missing> {
        (!self.is_long_enough()).then(|| Missing::Time {
            stood: self.stood(),
            after: self.after,
        })
    }
}

/// Finds out whether a vehicle stands, and how it leans.
#[derive(Debug, Clone)]
pub(super) struct Leveling {
    config: LevelingConfig,
    standstill: Standstill,
    /// The end of the newest IMU data.
    time: Option<Micros>,
    /// What was measured since the vehicle stands, or why it isn't said to stand.
    standing: Result<Rest, Missing>,
}

impl Leveling {
    pub(super) fn new(config: LevelingConfig) -> Result<Self, NavError> {
        config.check()?;
        Ok(Self {
            standstill: Standstill::new(config.limits)?,
            config,
            time: None,
            standing: Err(Missing::ImuData),
        })
    }

    pub(super) fn start_over(&mut self) {
        self.time = None;
        self.start_over_because(Missing::ImuData);
    }

    /// Ends the rest because the vehicle moves in a way that the IMU doesn't show.
    pub(super) fn start_over_after(&mut self, movement: HiddenMovement) {
        self.start_over_because(Missing::HiddenMovement(movement));
    }

    fn start_over_because(&mut self, reason: Missing) {
        self.standstill.start_over();
        self.standing = Err(reason);
    }

    /// Whether the vehicle stands.
    pub(super) const fn stands(&self) -> bool {
        self.standing.is_ok()
    }

    /// Whether the vehicle stood at this time, and has ever since.
    pub(super) fn stood_at(&self, time: Micros) -> bool {
        self.standing.as_ref().is_ok_and(|rest| rest.since <= time)
    }

    /// Looks whether the vehicle stands, and adds the increment to what was measured at rest if it does. After an error,
    /// it starts over.
    pub(super) fn handle(&mut self, end: Micros, increment: &ImuIncrement) -> Result<(), NavError> {
        let expected = self.time.map(|time| later(time, increment.interval));
        let follows = expected
            .filter(|expected| *expected != end)
            .map_or(Ok(()), |expected| Err(NavError::TimeMismatch { expected, found: end }));
        if follows.is_err() {
            self.start_over();
        }
        self.standstill.update(increment).inspect_err(|_| self.start_over())?;
        self.time = Some(end);
        if self.standstill.is_still() {
            self.rest_on(end, increment);
        } else if let Some(movement) = self.standstill.movement() {
            self.standing = Err(Missing::Moving(movement));
        }
        follows
    }

    fn rest_on(&mut self, end: Micros, increment: &ImuIncrement) {
        if let Err(reason) = self.standing {
            let after = match reason {
                Missing::HiddenMovement(movement) => Some(movement),
                _ => None,
            };
            let since = Micros(end.0.saturating_sub(increment.interval.0));
            self.standing = Ok(Rest::since(since, after));
        }
        let rest = self.standing.as_mut().ok();
        if let Some(moved) = rest.and_then(|rest| rest.add(increment, &self.config.noise)) {
            self.start_over_after(moved);
        }
    }

    /// What was measured since the vehicle stands, or why it isn't said to stand `now`.
    pub(super) fn rest(&self, now: Micros) -> Result<&Rest, Missing> {
        // If the data are from much later than `now`, the clock has gone back.
        let is_silent = |since: &Micros| now.0.abs_diff(since.0) > IMU_SILENCE.0;
        if let Some(since) = self.time.filter(is_silent) {
            return Err(Missing::ImuSilent { since });
        }
        self.standing.as_ref().map_err(|reason| *reason)
    }

    /// Levels the vehicle with the mean specific force, which points up at rest.
    pub(super) fn level(&self, rest: &Rest) -> Level {
        let LevelingConfig { noise, biases, .. } = &self.config;
        let newest = ImuSum::of_all(&rest.seconds).and(&rest.current);
        let force = *newest.specific_force().si();
        let force_variance = newest.averaged(noise.accel.si()) + newest.walked(noise.accel_bias.si());
        let rate_variance = newest.averaged(noise.gyro.si()) + newest.walked(noise.gyro_bias.si());
        let tilt = libm::hypot(biases.accel.value, libm::sqrt(force_variance)) / force.norm();
        Level {
            time: rest.end,
            roll: Angle::new::<radian>(libm::atan2(-force.y, -force.z)),
            pitch: Angle::new::<radian>(libm::atan2(force.x, libm::hypot(force.y, force.z))),
            tilt_sigma: Angle::new::<radian>(tilt),
            gyro_bias: newest.rate(),
            biases: BiasSigmas {
                gyro: AngularVelocity::new::<radian_per_second>(libm::sqrt(rate_variance)),
                ..*biases
            },
        }
    }
}
