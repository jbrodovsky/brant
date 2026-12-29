//! Where a vehicle starts in a frame that is nowhere on the Earth.
//!
//! # Two ways to start
//!
//! | | strapdown's [`Alignment`](strapdown::Alignment) | [`LocalAlignment`] |
//! |---|---|---|
//! | Frame | [`Geodetic`](crate::NavigationFrame::Geodetic) | [`Local`](crate::NavigationFrame::Local) |
//! | Position | GNSS, or a source that knows its place on the Earth | a pose that you assign, or a source such as motion capture or tags |
//! | Heading | the magnetometer, a source, or stated | that pose, or a source |
//! | Tilt | an IMU at rest | the same, and none on a plane |
//! | Gyroscope's bias | what it reads at rest, less the Earth's rate | all that it reads at rest |
//! | Ready | after 12 s at rest | on a plane at once, otherwise after 12 s at rest |
//! | For | an [`Ins`](strapdown::Ins) | a navigator in a local frame, such as a [`PlanarNavigator`](strapdown::PlanarNavigator) on a [local plane](strapdown::TangentPlane::local) |
//!
//! Both are an [`Aligner`], so a [`Commander`](crate::Commander) takes either, and says what a vehicle still lacks. Its
//! [`frame`](crate::CommanderConfig::frame) has to be the same.
//!
//! # On a plane
//!
//! [`LocalAlignmentConfig::planar`] is for a robot, a car or a boat. Its pose is assigned, so there is nothing to wait for:
//! it needs no IMU, and doesn't look at one. The vehicle is said to be level.
//!
//! **Nothing checks the pose.** If the vehicle isn't there when it is armed, its navigation is wrong by as much. After a run, it
//! goes on from where the navigation has it by then, if [`start_over_after`](Aligner::start_over_after) says so, as a commander
//! does. With [`start_over`](Aligner::start_over) alone, it is the same pose again. If somebody carries the
//! vehicle in between, use a source.
//!
//! # In three dimensions
//!
//! [`LocalAlignmentConfig::spatial`] is for a multirotor. An IMU at rest shows how the vehicle leans, and what its gyroscope reads
//! although nothing turns. That takes 2 s to find out that it stands, and 10 s of rest. If it moves, or tilts slowly, it starts
//! over. Nothing at rest shows the heading, so that is assigned or from a source. The nose must not point straight up or down.
//!
//! The biases of the accelerometer, the barometer and the magnetometer can't be seen, so they are zero, with the uncertainty
//! that you state. The bias of the gyroscope has the Earth's rate in it, up to 0.004 degrees per second. That is right for a
//! navigator that knows nothing of the Earth, but only for the heading at the start.
//!
//! **A slow turn is taken for a bias of the gyroscope.** With an assigned heading, nothing finds it. A source of headings does
//! after a while, and the alignment starts over. In simulation, with ten headings a second, vehicles that turned for five minutes
//! still had a start for this much of the time. Its bias is then wrong by the rate of the turn, which is many times the stated
//! uncertainty:
//!
//! | Headings good to | 0.1 degrees per second | 0.2 | 0.3 |
//! |---|---|---|---|
//! | 0.5 degrees | 9 % | none | |
//! | 1 degree | 36 % | 9 % | 1 % |
//!
//! So make sure that the vehicle stands.
//!
//! # From a source
//!
//! [`LocalAlignmentConfig::position_from`] and [`heading_from`](LocalAlignmentConfig::heading_from) name one, which then has
//! to have been heard for 5 s, at least once every 5 s. In three dimensions, this only counts while the vehicle
//! stands. The start has the mean of about the last 5 s, and the uncertainty of a single measurement, because the errors
//! of a source can last. On a plane, the height is that of the assigned pose. In three dimensions, it is that of the source,
//! unless its positions [have none](PositionFix::has_height), as those of a lidar that scans level: then it is that of the
//! assigned pose, too.
//!
//! **If a measurement contradicts those before, the 5 s begin again,** whether the source is wrong or somebody carries the
//! vehicle. The same happens once the newest 5 s contradict the first: then the vehicle turns or drifts slowly, and the rest of its
//! IMU begins again, too. For a turn, each heading counts as if it had an error of its own, so state a larger deviation for a
//! source whose error wanders.
//!
//! **With a source for the position only, the heading is what the pose assumes:** north by default.
//!
//! **GNSS is never asked,** even if the [ranking](crate::ranking) of a commander has it first: it says nothing about a place in a
//! local frame.

mod agreement;
mod leveling;

use core::f64::consts::TAU;

use strapdown::nalgebra::{Matrix3, Vector3};
use strapdown::uom::si::angle::{degree, radian};
use strapdown::uom::si::f64::{Angle, Length, Velocity};
use strapdown::uom::si::length::meter;
use strapdown::uom::si::velocity::meter_per_second;
use strapdown::{
    Aligner, BiasSigmas, Body, ExcessNoise, HeadingFix, HiddenMovement, ImuId, InsNoise, Ltp, Micros, Missing,
    NavError, NavSolution, NotAligned, Position, PositionFix, PositionOrigin, RollPitchHeading, Rot, SensorEvent,
    SensorProblem, SensorSample, SourceId, StartBiases, StartSigmas, StartState, TangentPlane, Vec3,
};

use agreement::{Agreement, Disbelief, Errors, HEARD_ENOUGH, News, Stamps};
use leveling::{Level, Leveling, Rest};

pub use leveling::LevelingConfig;

/// The deviation of the velocity of a vehicle that stands, in m/s. As in an [`Alignment`](strapdown::Alignment).
const VELOCITY_SIGMA: f64 = 0.1;
/// The largest deviation of a heading, in degrees. The sentence of [`Missing::HeadingTooUncertain`] goes with it.
const MOST_UNCERTAIN_HEADING: f64 = 30.0;
/// How far a covariance may be from symmetric, over its largest number.
const ROUNDING: f64 = 1e-9;

/// A pose in a local frame that somebody knows, and how well.
///
/// The default is the origin, level and heading north, good to 1 cm and 1 degree. If the frame is wherever the vehicle starts,
/// there is no error in that. But a [`PlanarNavigator`](strapdown::PlanarNavigator) and an unscented filter can't start from a
/// deviation of zero, so that is refused.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LocalPose {
    /// Where the vehicle is, from the origin of the frame along its axes. Down is positive, so 2 m above the origin are -2 m.
    pub position: Vec3<Ltp, Position>,
    /// Where its forward axis points, from the first axis of the frame ("north") towards the second.
    pub heading: Angle,
    /// The standard deviation of the position along each axis. More than zero.
    pub position_sigma: Length,
    /// The standard deviation of the heading. More than zero.
    pub heading_sigma: Angle,
}

impl Default for LocalPose {
    fn default() -> Self {
        Self {
            position: Vec3::zeros(),
            heading: Angle::default(),
            position_sigma: Length::new::<meter>(0.01),
            heading_sigma: Angle::new::<degree>(1.0),
        }
    }
}

impl LocalPose {
    fn check(&self) -> Result<(), NavError> {
        if !is_finite(self.position.si()) {
            return Err(NavError::NonFinite { what: "start position" });
        }
        if !self.heading.is_finite() {
            return Err(NavError::NonFinite { what: "start heading" });
        }
        check_more_than_zero(self.position_sigma.value, "start position sigma")?;
        check_more_than_zero(self.heading_sigma.value, "start heading sigma")
    }

    /// Takes the position of `end`, but for the height if it `is_planar`.
    fn go_on_from_position(&mut self, end: &NavSolution, is_planar: bool) {
        let mut position = *TangentPlane::local().to_local(&end.position).si();
        let mut variances = end.position_covariance.si().diagonal();
        if is_planar {
            position.z = self.position.si().z;
            variances.z = 0.0;
        }
        let non_negative = variances.iter().all(|&variance| variance >= 0.0);
        let largest = variances.max();
        if is_finite(&position) && is_finite(&variances) && non_negative && largest > 0.0 {
            self.position = Vec3::from_si(position);
            self.position_sigma = Length::new::<meter>(libm::sqrt(largest));
        } else {
            self.position_sigma = Length::new::<meter>(f64::INFINITY);
        }
    }

    /// Takes the heading of `end`.
    fn go_on_from_heading(&mut self, end: &NavSolution) {
        let to_plane = TangentPlane::local().axes().inverse();
        let heading = (to_plane * end.attitude).roll_pitch_heading().heading;
        let variance = end.attitude_covariance.si().m33;
        if heading.is_finite() && variance.is_finite() && variance > 0.0 {
            self.heading = heading;
            self.heading_sigma = Angle::new::<radian>(libm::sqrt(variance));
        } else {
            self.heading_sigma = Angle::new::<radian>(f64::INFINITY);
        }
    }
}

/// The settings of a [`LocalAlignment`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LocalAlignmentConfig {
    /// Where the vehicle starts, as far as no source is to say so.
    pub pose: LocalPose,
    /// Which source says where the vehicle is, by each [`SensorSample::Position`]. `None` takes the `pose`.
    pub position_from: Option<SourceId>,
    /// Which source says where it points, by each [`SensorSample::Heading`]. `None` takes the `pose`, also if a
    /// source gives the position: the vehicle then has to point where the pose says.
    pub heading_from: Option<SourceId>,
    /// The IMU that shows how the vehicle leans, in three dimensions. `None` if it moves on a plane.
    pub imu: Option<LevelingConfig>,
}

impl LocalAlignmentConfig {
    /// For a vehicle on a plane that starts at `pose`.
    pub const fn planar(pose: LocalPose) -> Self {
        Self {
            pose,
            position_from: None,
            heading_from: None,
            imu: None,
        }
    }

    /// For a vehicle in three dimensions that starts at `pose`, with an IMU that has this `noise`, and sensors with these
    /// `biases`.
    pub fn spatial(pose: LocalPose, noise: &InsNoise, biases: BiasSigmas) -> Self {
        Self {
            imu: Some(LevelingConfig::new(noise, biases)),
            ..Self::planar(pose)
        }
    }
}

/// Finds the start of a vehicle in a frame that is nowhere on the Earth. The [module](self) says how.
///
/// The position of its [`StartState`] is that on a [local plane](TangentPlane::local), and the attitude is
/// along the axes of that.
///
/// It goes by the [first](ImuId::FIRST) IMU, and passes over spare ones. An IMU that is noisier than stated doesn't stand:
/// see [`Missing::Moving`].
///
/// # Examples
///
/// A robot that starts 2 m north of the corner of a room and points to the east:
///
/// ```
/// use brant_flight::strapdown::uom::si::f64::Angle;
/// use brant_flight::strapdown::uom::si::{angle, length};
/// use brant_flight::strapdown::{Aligner, Micros, SourceId, Vec3};
/// use brant_flight::{LocalAlignment, LocalAlignmentConfig, LocalPose};
///
/// let pose = LocalPose {
///     position: Vec3::north_east_down::<length::meter>(2.0, 0.0, 0.0),
///     heading: Angle::new::<angle::degree>(90.0),
///     ..LocalPose::default()
/// };
/// let config = LocalAlignmentConfig::planar(pose);
/// let start = LocalAlignment::new(config)?.start(Micros(0))?;
/// assert_eq!(start.position.get::<length::meter>().x, 2.0);
///
/// // The same robot where motion capture finds it.
/// let found = LocalAlignmentConfig {
///     position_from: Some(SourceId(1)),
///     heading_from: Some(SourceId(1)),
///     ..config
/// };
/// let missing = LocalAlignment::new(found)?.start(Micros(0)).unwrap_err();
/// assert_eq!(
///     missing.to_string(),
///     "nothing from position source 1 in the last 5 s; no heading: nothing from heading source 1 in the last 5 s"
/// );
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
#[derive(Debug, Clone)]
pub struct LocalAlignment {
    config: LocalAlignmentConfig,
    /// `None` on a plane.
    leveling: Option<Leveling>,
    positions: Agreement,
    /// From the point that is navigated to the one that the newest position is of.
    lever_arm: Vec3<Body, Position>,
    /// Whether the positions say how high that is.
    has_height: bool,
    /// The headings, each as the first of three numbers.
    headings: Agreement,
}

impl LocalAlignment {
    /// An alignment that has heard nothing yet.
    ///
    /// # Errors
    ///
    /// Returns [`NavError::NonFinite`] or [`NavError::Invalid`] if a number can't be used, and says which one.
    pub fn new(config: LocalAlignmentConfig) -> Result<Self, NavError> {
        config.pose.check()?;
        Ok(Self {
            leveling: config.imu.map(Leveling::new).transpose()?,
            config,
            positions: Agreement::new(Errors::Lasting),
            lever_arm: Vec3::zeros(),
            has_height: false,
            headings: Agreement::new(Errors::Independent),
        })
    }

    /// Starts over because a source shows that the vehicle moves. On a plane, only that source does.
    fn start_over_after_moving(&mut self, movement: HiddenMovement) {
        if let Some(leveling) = &mut self.leveling {
            leveling.start_over_after(movement);
            self.forget_sources();
        }
    }

    const fn forget_sources(&mut self) {
        self.positions.forget();
        self.headings.forget();
    }

    /// Whether what a source measured at this time says where the vehicle starts: always on a plane, and else at rest.
    fn counts(&self, measured_at: Micros) -> bool {
        self.leveling
            .as_ref()
            .is_none_or(|leveling| leveling.stood_at(measured_at))
    }

    fn hear_position(&mut self, stamps: Stamps, fix: &PositionFix) -> Result<(), NavError> {
        check_position(fix)?;
        if self.config.position_from != Some(fix.source)
            || !self.counts(stamps.measured_at)
            || self.positions.is_old(stamps)
        {
            return Ok(());
        }
        let has_height = self.leveling.is_some() && fix.has_height();
        if has_height != self.has_height {
            self.positions.forget();
            self.has_height = has_height;
        }
        let covariance = fix.covariance.si();
        let (position, covariance) = if has_height {
            (*fix.position.si(), *covariance)
        } else {
            along_ground(fix.position.si(), covariance)
        };
        let news = self.positions.hear(stamps, |from| position - from, &covariance);
        if news != News::Old {
            self.lever_arm = fix.lever_arm;
        }
        if let News::Moved(distance) = news {
            self.start_over_after_moving(HiddenMovement::Distance(Length::new::<meter>(distance)));
        }
        Ok(())
    }

    fn hear_heading(&mut self, stamps: Stamps, fix: &HeadingFix) -> Result<(), NavError> {
        check_heading(fix)?;
        if self.config.heading_from == Some(fix.source) && self.counts(stamps.measured_at) {
            let offset_from =
                |from: &Vector3<f64>| Vector3::new(half_turn_at_most(fix.heading.value - from.x), 0.0, 0.0);
            let variance = fix.sigma.value * fix.sigma.value;
            // The other two numbers are always zero, whatever their variance is.
            let covariance = Matrix3::from_diagonal(&Vector3::new(variance, 1.0, 1.0));
            if let News::Moved(angle) = self.headings.hear(stamps, offset_from, &covariance) {
                self.start_over_after_moving(HiddenMovement::Turn(Angle::new::<radian>(angle)));
            }
        }
        Ok(())
    }

    /// Where the vehicle points, and how uncertain that is.
    fn heading(&self, now: Micros) -> Result<(Angle, Angle), Missing> {
        let Some(source) = self.config.heading_from else {
            return Ok((self.config.pose.heading, self.config.pose.heading_sigma));
        };
        let off_by = |angle| SensorProblem::DisagreesOnHeading(Angle::new::<radian>(angle));
        let (mean, covariance) = self.headings.result(now).map_err(|reason| Missing::Headings {
            source,
            problem: problem(reason, off_by),
        })?;
        let sigma = Angle::new::<radian>(libm::sqrt(covariance.m11));
        if sigma > Angle::new::<degree>(MOST_UNCERTAIN_HEADING) {
            return Err(Missing::HeadingTooUncertain { source, sigma });
        }
        Ok((Angle::new::<radian>(mean.x), sigma))
    }

    /// Where the vehicle is, or what the source sees of it.
    fn marker(&self, now: Micros) -> Result<Marker, Missing> {
        let pose = &self.config.pose;
        let Some(source) = self.config.position_from else {
            return Ok(Marker {
                position: pose.position,
                lever_arm: Vec3::zeros(),
                sigma: pose.position_sigma,
            });
        };
        let off_by = |distance| SensorProblem::Disagrees(Length::new::<meter>(distance));
        let (mean, covariance) = self.positions.result(now).map_err(|reason| Missing::Positions {
            source,
            problem: problem(reason, off_by),
        })?;
        // One number holds for every axis, so it has to cover the worst one.
        let along_ground = covariance.m11.max(covariance.m22);
        let sigma = |variance| Length::new::<meter>(libm::sqrt(variance));
        Ok(Marker {
            position: Vec3::from_si(mean),
            lever_arm: self.lever_arm,
            sigma: if self.has_height {
                sigma(along_ground.max(covariance.m33))
            } else if self.leveling.is_some() {
                sigma(along_ground).max(pose.position_sigma)
            } else {
                sigma(along_ground)
            },
        })
    }

    /// Puts the parts together.
    fn state(&self, level: &Level, marker: &Marker, (heading, heading_sigma): (Angle, Angle)) -> StartState {
        let attitude = Rot::<Body, Ltp>::from_roll_pitch_heading(RollPitchHeading {
            roll: level.roll,
            pitch: level.pitch,
            heading,
        });
        let offset = *(attitude * marker.lever_arm).si();
        let mut position = *marker.position.si() - offset;
        if self.config.position_from.is_some() && !self.has_height {
            position.z = self.config.pose.position.si().z;
        }
        let position_sigma = position_sigma_with_lever_arm(marker.sigma, &offset, level.tilt_sigma, heading_sigma);
        let plane = TangentPlane::local();
        StartState {
            time: level.time,
            position: plane.to_ecef(&Vec3::from_si(position)),
            velocity: Vec3::zeros(),
            attitude: plane.axes() * attitude,
            biases: StartBiases {
                gyro: level.gyro_bias,
                ..StartBiases::default()
            },
            sigmas: StartSigmas {
                position: position_sigma,
                velocity: Velocity::new::<meter_per_second>(VELOCITY_SIGMA),
                tilt: level.tilt_sigma,
                heading: heading_sigma,
                accel_bias: level.biases.accel,
                gyro_bias: level.biases.gyro,
                baro_bias: level.biases.baro,
                mag_bias: level.biases.mag,
            },
        }
    }
}

/// What a position is of, and how uncertain it is along each axis.
struct Marker {
    position: Vec3<Ltp, Position>,
    /// From the point that is navigated to it.
    lever_arm: Vec3<Body, Position>,
    sigma: Length,
}

impl Aligner for LocalAlignment {
    type Start = StartState;

    /// Takes in one event. Only the IMU, positions and headings matter, and only those that the settings ask for.
    ///
    /// # Errors
    ///
    /// The next good event is accepted after all of these.
    ///
    /// - [`NavError::NonFinite`] if a position, a heading or an IMU sample holds a NaN or an infinity.
    /// - [`NavError::TimeMismatch`] if IMU data don't follow on from those before.
    /// - [`NavError::Invalid`] if an IMU interval is empty, or if the uncertainty of a position or a heading can't be one.
    ///
    /// On a plane, no IMU sample gives an error. In three dimensions, a bad one makes the alignment start over.
    fn handle(&mut self, event: &SensorEvent) -> Result<(), NavError> {
        let handled = match (&event.sample, &mut self.leveling) {
            (SensorSample::Position(fix), _) => return self.hear_position(event.into(), fix),
            (SensorSample::Heading(fix), _) => return self.hear_heading(event.into(), fix),
            (SensorSample::Imu(increment), Some(leveling)) => leveling.handle(event.measured_at, increment),
            (SensorSample::ImuGap { .. }, Some(leveling)) => {
                leveling.start_over();
                Ok(())
            }
            _ => return Ok(()),
        };
        if self.leveling.as_ref().is_some_and(|leveling| !leveling.stands()) {
            self.forget_sources();
        }
        handled
    }

    /// The start: at the end of the newest IMU data in three dimensions, and `now` on a plane.
    ///
    /// # Errors
    ///
    /// Returns all that is still missing for it. While the vehicle doesn't stand, and in the first 5 s after it came
    /// to stand, that is the only reason.
    fn start(&self, now: Micros) -> Result<StartState, NotAligned> {
        let rest = self.leveling.as_ref().map(|leveling| leveling.rest(now)).transpose();
        let rest = rest.map_err(NotAligned::because)?;
        let too_short = rest.and_then(Rest::too_short);
        if let Some(time) = too_short.filter(|_| rest.is_some_and(|rest| rest.stood() < HEARD_ENOUGH)) {
            // The sources haven't had the time to be heard.
            return Err(NotAligned::because(time));
        }
        let (marker, heading) = (self.marker(now), self.heading(now));
        if let Some(missing) = all_of([too_short, marker.as_ref().err().copied(), heading.err()]) {
            return Err(missing);
        }
        let marker = marker.map_err(NotAligned::because)?;
        let heading = heading.map_err(NotAligned::because)?;
        let level = match (&self.leveling, rest) {
            (Some(leveling), Some(rest)) => leveling.level(rest),
            _ => Level::on_a_plane(now),
        };
        Ok(self.state(&level, &marker, heading))
    }

    fn start_over(&mut self) {
        if let Some(leveling) = &mut self.leveling {
            leveling.start_over();
        }
        self.forget_sources();
    }

    /// Starts over after a run that ended with the solution `end`. What is assigned goes on from there, with the uncertainty
    /// that the solution states: the position if no source is asked for it, and the heading likewise. On a plane, the height
    /// stays as it was assigned. All that a source says is measured anew.
    ///
    /// If the solution isn't a number, nobody knows where the vehicle is. The uncertainty is infinite then, which a navigator
    /// refuses. [`start_over`](Aligner::start_over) doesn't change that: make a new alignment, with the pose that the vehicle has.
    fn start_over_after(&mut self, end: &NavSolution) {
        self.start_over();
        let is_planar = self.leveling.is_none();
        let pose = &mut self.config.pose;
        if self.config.position_from.is_none() {
            pose.go_on_from_position(end, is_planar);
        }
        if self.config.heading_from.is_none() {
            pose.go_on_from_heading(end);
        }
    }

    /// Takes the position from `origin` from now on. **[`PositionOrigin::Gnss`] changes nothing,** and neither does any origin
    /// if the position is [assigned](LocalAlignmentConfig::position_from).
    fn take_positions_from(&mut self, origin: PositionOrigin) {
        if let (PositionOrigin::Other(source), Some(before)) = (origin, &mut self.config.position_from)
            && source != *before
        {
            *before = source;
            self.positions.forget();
        }
    }

    /// Where the position comes from at the moment. If it is assigned, this is [`PositionOrigin::Gnss`], because there is
    /// no word for that. GNSS isn't asked all the same. A commander says it with a [`starts_from`](crate::Disarmed::starts_from) of
    /// `None`.
    fn position_from(&self) -> PositionOrigin {
        self.config
            .position_from
            .map_or(PositionOrigin::Gnss, PositionOrigin::Other)
    }

    /// Always `None`: an IMU that is noisier than stated isn't allowed here.
    fn excess_noise(&self) -> Option<(ImuId, ExcessNoise)> {
        None
    }
}

/// All the `reasons` in one. `None` if there are none.
fn all_of(reasons: [Option<Missing>; 3]) -> Option<NotAligned> {
    let mut reasons = reasons.into_iter().flatten();
    let first = NotAligned::because(reasons.next()?);
    Some(reasons.fold(first, NotAligned::and))
}

fn problem(reason: Disbelief, off_by: impl Fn(f64) -> SensorProblem) -> SensorProblem {
    match reason {
        Disbelief::Silent => SensorProblem::Silent,
        Disbelief::HeardFor(time) => SensorProblem::HeardFor(time),
        Disbelief::Disagrees(distance) => off_by(distance),
    }
}

/// The position uncertainty of a vehicle located from a marker at `offset` in the local frame, including what the
/// uncertainty of the attitude adds through that lever arm.
fn position_sigma_with_lever_arm(
    marker_sigma: Length,
    offset: &Vector3<f64>,
    tilt_sigma: Angle,
    heading_sigma: Angle,
) -> Length {
    let horizontal_squared = offset.x * offset.x + offset.y * offset.y;
    let down_squared = offset.z * offset.z;
    let tilt_variance = tilt_sigma.value * tilt_sigma.value;
    let heading_variance = heading_sigma.value * heading_sigma.value;
    // Largest directional variance of `[offset]× diag(tilt², tilt², heading²) [offset]×ᵀ`.
    let from_attitude = horizontal_squared * heading_variance.max(tilt_variance) + down_squared * tilt_variance;
    Length::new::<meter>(libm::hypot(marker_sigma.value, libm::sqrt(from_attitude)))
}

/// The same position with nothing said about its height.
fn along_ground(position: &Vector3<f64>, covariance: &Matrix3<f64>) -> (Vector3<f64>, Matrix3<f64>) {
    let mut padded = Matrix3::identity();
    padded
        .fixed_view_mut::<2, 2>(0, 0)
        .copy_from(&covariance.fixed_view::<2, 2>(0, 0));
    (Vector3::new(position.x, position.y, 0.0), padded)
}

/// The same angle in radians, from -180 to 180 degrees.
fn half_turn_at_most(angle: f64) -> f64 {
    libm::remainder(angle, TAU)
}

fn is_finite(vector: &Vector3<f64>) -> bool {
    vector.iter().all(|component| component.is_finite())
}

/// Checks that `number` can be a standard deviation. An error calls it `what`.
fn check_deviation(number: f64, what: &'static str) -> Result<(), NavError> {
    if !number.is_finite() {
        return Err(NavError::NonFinite { what });
    }
    if number < 0.0 {
        return Err(NavError::Invalid { what });
    }
    Ok(())
}

/// The same for one that has to be more than zero.
fn check_more_than_zero(number: f64, what: &'static str) -> Result<(), NavError> {
    check_deviation(number, what)?;
    if number <= 0.0 {
        return Err(NavError::Invalid { what });
    }
    Ok(())
}

/// Checks that all numbers of a fix are some, and that its covariance can be one.
fn check_position(fix: &PositionFix) -> Result<(), NavError> {
    for (vector, what) in [
        (fix.position.si(), "position fix"),
        (fix.lever_arm.si(), "position fix lever arm"),
    ] {
        if !is_finite(vector) {
            return Err(NavError::NonFinite { what });
        }
    }
    let covariance = if fix.has_height() {
        *fix.covariance.si()
    } else {
        along_ground(fix.position.si(), fix.covariance.si()).1
    };
    let what = "position fix covariance";
    if !covariance.iter().all(|number| number.is_finite()) {
        return Err(NavError::NonFinite { what });
    }
    let asymmetry = (covariance - covariance.transpose()).amax();
    if asymmetry > ROUNDING * covariance.amax() || covariance.cholesky().is_none() {
        return Err(NavError::Invalid { what });
    }
    Ok(())
}

/// The same for a [`HeadingFix`].
fn check_heading(fix: &HeadingFix) -> Result<(), NavError> {
    if !fix.heading.is_finite() {
        return Err(NavError::NonFinite { what: "heading fix" });
    }
    check_more_than_zero(fix.sigma.value, "heading fix sigma")
}
