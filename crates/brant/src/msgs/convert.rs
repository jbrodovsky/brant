//! From the autopilot's types to those of the line, and back. What only the vehicle sends goes one way.

use strapdown::uom::si::f64::{Angle, AngularVelocity, Length, Time, Velocity};
use strapdown::uom::si::{angle, angular_velocity, length, time, velocity};
use strapdown::{
    Body, Covariance, Ecef, Geodetic, HeadingFix, LatitudeLongitude, Micros, NavError, NavQuantity, NavSolution, Ned,
    Position, PositionFix, RollPitchHeading, Rot, SensorEvent, SensorSample, SourceId, StartState, TangentPlane, Vec3,
    VelocityFix,
};

use crate as autopilot;
use crate::NavigationFrame;
use brant_msgs::message::{
    Aid, Armed, CommanderStatus, Disarmed, Doubted, Doubts, Failsafe, Failure, Failures, Fault, GnssUse, MOST_AIDS,
    MOST_OBSTACLES, MOST_RECEIVERS, Manoeuvre, MissionItem, MissionRefusal, Mode, NoisyImu, NotReady, Obstacle,
    OutsideAid, OutsideFix, OutsideMeasurement, OutsideStatus, OutsideTrouble, Place, PositionSource, Refusal, Request,
    Solution, Stage, Status, Stick,
};

/// Seven digits are enough for all numbers but a latitude, a longitude and those of a mission.
fn single(number: f64) -> f32 {
    strapdown::nalgebra::convert(number)
}

fn degrees(angle: Angle) -> f32 {
    single(angle.get::<angle::degree>())
}

fn meters(length: Length) -> f32 {
    single(length.get::<length::meter>())
}

/// The number of an item. A mission has at most 32.
fn item_number(item: usize) -> u8 {
    u8::try_from(item).unwrap_or(u8::MAX)
}

// ---- Requests and refusals ----

impl From<autopilot::Request> for Request {
    fn from(request: autopilot::Request) -> Self {
        match request {
            autopilot::Request::Arm => Self::Arm,
            autopilot::Request::Disarm => Self::Disarm,
            autopilot::Request::Hold => Self::Hold,
            autopilot::Request::Continue => Self::Continue,
            autopilot::Request::Return => Self::Return,
            autopilot::Request::Land => Self::Land,
        }
    }
}

impl From<Request> for autopilot::Request {
    fn from(request: Request) -> Self {
        match request {
            Request::Arm => Self::Arm,
            Request::Disarm => Self::Disarm,
            Request::Hold => Self::Hold,
            Request::Continue => Self::Continue,
            Request::Return => Self::Return,
            Request::Land => Self::Land,
        }
    }
}

impl From<autopilot::Refusal> for Refusal {
    fn from(refusal: autopilot::Refusal) -> Self {
        match refusal {
            autopilot::Refusal::Disarmed => Self::Disarmed,
            autopilot::Refusal::Armed => Self::Armed,
            autopilot::Refusal::OnTheGround => Self::OnTheGround,
            autopilot::Refusal::InTheAir => Self::InTheAir,
            autopilot::Refusal::Committed => Self::Committed,
            autopilot::Refusal::NothingHeld => Self::NothingHeld,
            autopilot::Refusal::OutsideFence => Self::OutsideFence,
            autopilot::Refusal::Already(mode) => Self::Already(mode.into()),
            autopilot::Refusal::NotReady(reasons) => Self::NotReady(reasons.into()),
            autopilot::Refusal::Fault(fault) => Self::Fault(fault.into()),
        }
    }
}

// ---- Missions ----

impl From<&autopilot::MissionItem> for MissionItem {
    fn from(item: &autopilot::MissionItem) -> Self {
        let meters = |length: Length| length.get::<length::meter>();
        match *item {
            autopilot::MissionItem::TakeOff { height } => Self::TakeOff {
                height_m: meters(height),
            },
            autopilot::MissionItem::Waypoint { north, east, height } => Self::Waypoint {
                north_m: meters(north),
                east_m: meters(east),
                height_m: meters(height),
            },
            autopilot::MissionItem::Loiter { duration, radius } => Self::Loiter {
                duration_s: duration.get::<time::second>(),
                radius_m: meters(radius),
            },
            autopilot::MissionItem::Return => Self::Return,
            autopilot::MissionItem::Land => Self::Land,
        }
    }
}

impl From<&MissionItem> for autopilot::MissionItem {
    fn from(item: &MissionItem) -> Self {
        let meters = Length::new::<length::meter>;
        match *item {
            MissionItem::TakeOff { height_m } => Self::TakeOff {
                height: meters(height_m),
            },
            MissionItem::Waypoint {
                north_m,
                east_m,
                height_m,
            } => Self::Waypoint {
                north: meters(north_m),
                east: meters(east_m),
                height: meters(height_m),
            },
            MissionItem::Loiter { duration_s, radius_m } => Self::Loiter {
                duration: Time::new::<time::second>(duration_s),
                radius: meters(radius_m),
            },
            MissionItem::Return => Self::Return,
            MissionItem::Land => Self::Land,
        }
    }
}

impl From<autopilot::MissionError> for MissionRefusal {
    fn from(error: autopilot::MissionError) -> Self {
        Self::Invalid {
            item: error.item.map(item_number),
        }
    }
}

/// What a commander says to a mission that it doesn't take.
impl From<autopilot::Refusal> for MissionRefusal {
    fn from(refusal: autopilot::Refusal) -> Self {
        Self::NotNow(refusal.into())
    }
}

// ---- Status ----

/// What a commander says after its step at the time `now`.
pub fn status(now: Micros, status: &autopilot::CommanderStatus) -> Status {
    Status {
        time_us: now.0,
        commander: match status {
            autopilot::CommanderStatus::Disarmed(disarmed) => CommanderStatus::Disarmed(disarmed.into()),
            autopilot::CommanderStatus::Armed(armed) => CommanderStatus::Armed(armed.into()),
        },
    }
}

impl From<&autopilot::Disarmed> for Disarmed {
    fn from(disarmed: &autopilot::Disarmed) -> Self {
        Self {
            ready: disarmed.ready.map_err(NotReady::from),
            starts_from: disarmed.starts_from.map(PositionSource::from),
            noisy_imu: disarmed.noisy_imu.map(NoisyImu::from),
            gave_up: disarmed.gave_up.map(Doubts::from),
            failed: disarmed.failed.map(Failure::from),
        }
    }
}

impl From<autopilot::NoisyImu> for NoisyImu {
    fn from(noisy: autopilot::NoisyImu) -> Self {
        Self {
            imu: noisy.imu.0,
            accel: single(noisy.excess.accel),
            gyro: single(noisy.excess.gyro),
        }
    }
}

impl From<&autopilot::Armed> for Armed {
    fn from(armed: &autopilot::Armed) -> Self {
        Self {
            stage: armed.stage.into(),
            held: armed.held.map(Stage::from),
            failsafe: armed.failsafe.map(Failsafe::from),
            is_on_the_ground: armed.is_on_the_ground,
            is_committed: armed.is_committed,
            doubts: armed.doubts.into(),
            refused_leg: armed.refused_leg.map(Failure::from),
            failures: (&armed.autopilot).into(),
        }
    }
}

impl From<autopilot::Failsafe> for Failsafe {
    fn from(failsafe: autopilot::Failsafe) -> Self {
        match failsafe {
            autopilot::Failsafe::PartFails(failure) => Self::PartFails(failure.into()),
            autopilot::Failsafe::NavigationLost(_) => Self::NavigationLost,
            autopilot::Failsafe::CannotFollow(failure) => Self::CannotFollow(failure.into()),
            autopilot::Failsafe::LosesHeight => Self::LosesHeight,
            autopilot::Failsafe::OutsideFence { fence } => Self::OutsideFence {
                fence: item_number(fence),
            },
            autopilot::Failsafe::AboveCeiling => Self::AboveCeiling,
            autopilot::Failsafe::BelowFloor => Self::BelowFloor,
        }
    }
}

impl From<autopilot::Stage> for Stage {
    fn from(stage: autopilot::Stage) -> Self {
        Self {
            mode: stage.mode.into(),
            item: item_number(stage.item),
            manoeuvre: stage.manoeuvre.into(),
        }
    }
}

impl From<autopilot::Mode> for Mode {
    fn from(mode: autopilot::Mode) -> Self {
        match mode {
            autopilot::Mode::TakeOff => Self::TakeOff,
            autopilot::Mode::Mission => Self::Mission,
            autopilot::Mode::Hold => Self::Hold,
            autopilot::Mode::Return => Self::Return,
            autopilot::Mode::Land => Self::Land,
            autopilot::Mode::Descend => Self::Descend,
        }
    }
}

impl From<Mode> for autopilot::Mode {
    fn from(mode: Mode) -> Self {
        match mode {
            Mode::TakeOff => Self::TakeOff,
            Mode::Mission => Self::Mission,
            Mode::Hold => Self::Hold,
            Mode::Return => Self::Return,
            Mode::Land => Self::Land,
            Mode::Descend => Self::Descend,
        }
    }
}

impl From<autopilot::Manoeuvre> for Manoeuvre {
    fn from(manoeuvre: autopilot::Manoeuvre) -> Self {
        match manoeuvre {
            autopilot::Manoeuvre::Wait => Self::Wait,
            autopilot::Manoeuvre::TakeOff { .. } => Self::TakeOff,
            autopilot::Manoeuvre::Line { .. } => Self::Line,
            autopilot::Manoeuvre::Loiter { .. } => Self::Loiter,
            autopilot::Manoeuvre::Climb { .. } => Self::Climb,
            autopilot::Manoeuvre::Land { .. } => Self::Land,
            autopilot::Manoeuvre::Descend => Self::Descend,
        }
    }
}

impl From<autopilot::Doubts> for Doubts {
    fn from(doubts: autopilot::Doubts) -> Self {
        let doubted = |quantity| {
            let found = doubts.iter().find(|doubted| doubted.quantity == quantity)?;
            Some(Doubted {
                since_us: found.since.0,
                doubt: found.doubt.into(),
            })
        };
        Self {
            position: doubted(NavQuantity::Position),
            height: doubted(NavQuantity::Height),
            velocity: doubted(NavQuantity::Velocity),
            tilt: doubted(NavQuantity::Tilt),
            heading: doubted(NavQuantity::Heading),
        }
    }
}

impl From<&autopilot::Status> for Failures {
    fn from(status: &autopilot::Status) -> Self {
        Self {
            event: status.event.map(Failure::from),
            state: status.state.map(Failure::from),
            path: status.path.map(Failure::from),
            command: status.command.map(Failure::from),
            attitude: status.attitude.map(Failure::from),
            allocation: status.allocation.map(Failure::from),
            airspeed: status.airspeed.map(Failure::from),
        }
    }
}

impl From<autopilot::Failure> for Failure {
    fn from(failure: autopilot::Failure) -> Self {
        Self {
            since_us: failure.since.0,
            fault: failure.fault.into(),
        }
    }
}

impl From<autopilot::ControlFault> for Fault {
    fn from(fault: autopilot::ControlFault) -> Self {
        match fault {
            autopilot::ControlFault::Control(_) => Self::Control,
            autopilot::ControlFault::Guidance(_) => Self::Guidance,
            autopilot::ControlFault::Navigation(_) => Self::Navigation,
            autopilot::ControlFault::Path(_) => Self::Path,
            autopilot::ControlFault::Setting(_) => Self::Setting,
            autopilot::ControlFault::AirspeedMissing => Self::AirspeedMissing,
            autopilot::ControlFault::AirspeedNotBelieved => Self::AirspeedNotBelieved,
        }
    }
}

// ---- What keeps a vehicle from being armed ----

impl From<autopilot::NotReady> for NotReady {
    fn from(not_ready: autopilot::NotReady) -> Self {
        let mut obstacles = [None; MOST_OBSTACLES];
        // There are places for all reasons. If there ever are more, the last ones show up when the first are gone.
        for (place, reason) in obstacles.iter_mut().zip(not_ready.reasons()) {
            *place = Some(reason.into());
        }
        Self(obstacles)
    }
}

impl From<autopilot::Obstacle> for Obstacle {
    fn from(obstacle: autopilot::Obstacle) -> Self {
        match obstacle {
            autopilot::Obstacle::Alignment(missing) => Self::Alignment(missing.into()),
            autopilot::Obstacle::NoMission => Self::NoMission,
            autopilot::Obstacle::CannotFly { stage, fault } => Self::CannotFly {
                stage: stage.into(),
                fault: fault.into(),
            },
            autopilot::Obstacle::CrossesFence { item, fence } => Self::CrossesFence {
                item: item_number(item),
                fence: item_number(fence),
            },
            autopilot::Obstacle::FencesInOtherFrame => Self::FencesInOtherFrame,
            autopilot::Obstacle::StartInOtherFrame => Self::StartInOtherFrame,
            autopilot::Obstacle::StartUnknown => Self::StartUnknown,
            autopilot::Obstacle::HeadingTooUncertain { sigma, limit } => Self::HeadingTooUncertain {
                sigma_deg: degrees(sigma),
                limit_deg: degrees(limit),
            },
            autopilot::Obstacle::BelowFloor { item } => Self::BelowFloor {
                item: item_number(item),
            },
            autopilot::Obstacle::AboveCeiling { item } => Self::AboveCeiling {
                item: item_number(item),
            },
            autopilot::Obstacle::ReturnsAboveCeiling => Self::ReturnsAboveCeiling,
            autopilot::Obstacle::ReturnsAcrossFence { item, fence } => Self::ReturnsAcrossFence {
                item: item_number(item),
                fence: item_number(fence),
            },
        }
    }
}

// ---- Solution ----

/// Where `position` is, which is in this `frame`.
///
/// # Errors
///
/// Returns an error if the position isn't finite, or has no latitude on the Earth because it is near its centre.
pub fn place(position: &Vec3<Ecef, Position>, frame: NavigationFrame) -> Result<Place, NavError> {
    Ok(match frame {
        NavigationFrame::Geodetic => {
            let place = Geodetic::from_ecef(position)?;
            Place::Geodetic {
                latitude_deg: place.latitude().get::<angle::degree>(),
                longitude_deg: place.longitude().get::<angle::degree>(),
                height_m: meters(place.height()),
            }
        }
        NavigationFrame::Local => {
            // This says whether the position is finite.
            frame.height_of(position)?;
            let place = TangentPlane::local().to_local(position);
            Place::Local {
                position_ned_m: <[f64; 3]>::from(place.get::<length::meter>()).map(single),
            }
        }
    })
}

/// What to send of the `solution` of an estimator that navigates in this `frame`.
///
/// # Errors
///
/// Returns an error if the position isn't finite, or has no latitude on the Earth because it is near its centre.
pub fn solution(solution: &NavSolution, frame: NavigationFrame) -> Result<Solution, NavError> {
    let to_ned = frame.ned_to_ecef(&solution.position)?.inverse();
    let velocity = to_ned * solution.velocity;
    let attitude: Rot<Body, Ned> = to_ned * solution.attitude;
    let RollPitchHeading { roll, pitch, heading } = attitude.roll_pitch_heading();
    let position_sigma = solution.position_covariance.standard_deviations::<length::meter>();
    let velocity_sigma = solution
        .velocity_covariance
        .standard_deviations::<velocity::meter_per_second>();
    let attitude_sigma = solution.attitude_covariance.standard_deviations::<angle::degree>();
    Ok(Solution {
        time_us: solution.time.0,
        place: place(&solution.position, frame)?,
        velocity_ned_m_s: <[f64; 3]>::from(velocity.get::<velocity::meter_per_second>()).map(single),
        roll_deg: degrees(roll),
        pitch_deg: degrees(pitch),
        heading_deg: degrees(heading),
        position_sigma_ned_m: position_sigma.map(single),
        velocity_sigma_ned_m_s: velocity_sigma.map(single),
        attitude_sigma_ned_deg: attitude_sigma.map(single),
    })
}

/// What to send of a vehicle on the ground that would start here, in this `frame`.
///
/// # Errors
///
/// Those of [`solution`].
pub fn solution_at_start(start: &StartState, frame: NavigationFrame) -> Result<Solution, NavError> {
    let sigmas = &start.sigmas;
    let solution = NavSolution {
        time: start.time,
        position: start.position,
        velocity: start.velocity,
        attitude: start.attitude,
        accel_bias: start.biases.accel,
        gyro_bias: start.biases.gyro,
        position_covariance: Covariance::from_standard_deviations::<length::meter>(
            [sigmas.position.get::<length::meter>(); 3],
        ),
        velocity_covariance: Covariance::from_standard_deviations::<velocity::meter_per_second>(
            [sigmas.velocity.get::<velocity::meter_per_second>(); 3],
        ),
        attitude_covariance: Covariance::from_standard_deviations::<angle::radian>(
            [sigmas.tilt, sigmas.tilt, sigmas.heading].map(|sigma| sigma.get::<angle::radian>()),
        ),
    };
    self::solution(&solution, frame)
}

// ---- From outside ----

/// From which deviation on a height in a local frame is none, in metres. No room is this high, and an autopilot would count such a
/// height as shown, and take off by it.
const NO_HEIGHT_FROM: f32 = 100.0;

/// The deviations of a position in a local frame. That of a height which nobody knows becomes infinite, as
/// [`PositionFix::has_height`] wants it.
fn local_deviations([north, east, down]: [f32; 3]) -> [f64; 3] {
    let down = if down >= NO_HEIGHT_FROM { f32::INFINITY } else { down };
    [north, east, down].map(f64::from)
}

/// A position that an autopilot refuses.
fn nowhere() -> Vec3<Ecef, Position> {
    Vec3::earth_fixed::<length::meter>(f64::NAN, f64::NAN, f64::NAN)
}

impl From<Stick> for autopilot::StickInput {
    fn from(stick: Stick) -> Self {
        let speed = |number: f32| Velocity::new::<velocity::meter_per_second>(f64::from(number));
        Self {
            ahead: speed(stick.ahead_m_s),
            right: speed(stick.right_m_s),
            up: speed(stick.up_m_s),
            turn_rate: AngularVelocity::new::<angular_velocity::radian_per_second>(f64::from(stick.turn_rate_rad_s)),
        }
    }
}

/// The event for an autopilot that navigates in this `frame`, if this has come `now`.
///
/// It is made of any numbers, however wrong they are. A place that doesn't exist becomes one that isn't a number, and so does
/// one in another frame. The autopilot refuses that, and says so in the status of the source.
///
/// A [local position](OutsideMeasurement::LocalPosition) whose height is only good to 100 m or worse
/// [has none](PositionFix::has_height).
pub fn event(fix: &OutsideFix, now: Micros, frame: NavigationFrame) -> SensorEvent {
    let source = SourceId(fix.source);
    let [forward, right, down] = fix.lever_arm_frd_m.map(f64::from);
    let lever_arm = Vec3::forward_right_down::<length::meter>(forward, right, down);
    let sample = match fix.measured {
        OutsideMeasurement::Position {
            latitude_deg,
            longitude_deg,
            height_m,
            sigma_ned_m,
        } => {
            let place = LatitudeLongitude {
                latitude: Angle::new::<angle::degree>(latitude_deg),
                longitude: Angle::new::<angle::degree>(longitude_deg),
            };
            let place = Geodetic::new(place, Length::new::<length::meter>(height_m.into())).ok();
            let place = place.filter(|_| frame == NavigationFrame::Geodetic);
            SensorSample::Position(PositionFix {
                source,
                position: place.map_or_else(nowhere, |place| place.to_ecef()),
                covariance: Covariance::from_standard_deviations::<length::meter>(sigma_ned_m.map(f64::from)),
                lever_arm,
                // Which source goes first is for the vehicle to say.
                is_reference: false,
            })
        }
        OutsideMeasurement::LocalPosition {
            position_ned_m,
            sigma_ned_m,
        } => {
            let [north, east, down] = position_ned_m.map(f64::from);
            let place = TangentPlane::local().to_ecef(&Vec3::north_east_down::<length::meter>(north, east, down));
            SensorSample::Position(PositionFix {
                source,
                position: if frame == NavigationFrame::Local {
                    place
                } else {
                    nowhere()
                },
                covariance: Covariance::from_standard_deviations::<length::meter>(local_deviations(sigma_ned_m)),
                lever_arm,
                is_reference: false,
            })
        }
        OutsideMeasurement::Velocity {
            velocity_ned_m_s,
            sigma_ned_m_s,
        } => {
            let [north, east, down] = velocity_ned_m_s.map(f64::from);
            let sigmas = sigma_ned_m_s.map(f64::from);
            SensorSample::Velocity(VelocityFix {
                source,
                velocity: Vec3::north_east_down::<velocity::meter_per_second>(north, east, down),
                covariance: Covariance::from_standard_deviations::<velocity::meter_per_second>(sigmas),
                lever_arm,
            })
        }
        OutsideMeasurement::Heading { heading_deg, sigma_deg } => SensorSample::Heading(HeadingFix {
            source,
            heading: Angle::new::<angle::degree>(heading_deg.into()),
            sigma: Angle::new::<angle::degree>(sigma_deg.into()),
        }),
    };
    SensorEvent {
        measured_at: Micros(fix.measured_at_us),
        available_at: now,
        sample,
    }
}

/// What to send of an autopilot's `status` at the time `now`. That a receiver is
/// [left out](OutsideStatus::with_receivers_left_out) isn't in it.
pub fn outside_status(now: Micros, status: &autopilot::Status) -> OutsideStatus {
    let mut all = status.outside.iter().map(OutsideAid::from);
    OutsideStatus {
        time_us: now.0,
        position_source: status.position_source.map(Into::into),
        gnss: status.gnss.map(Into::into),
        aids: [(); MOST_AIDS].map(|()| all.next()),
        receivers_left_out_us: [None; MOST_RECEIVERS],
    }
}

impl From<autopilot::PositionSource> for PositionSource {
    fn from(source: autopilot::PositionSource) -> Self {
        match source {
            autopilot::PositionSource::Gnss => Self::Gnss,
            autopilot::PositionSource::Outside(source) => Self::Outside(source.0),
        }
    }
}

impl From<autopilot::GnssUse> for GnssUse {
    fn from(gnss: autopilot::GnssUse) -> Self {
        match gnss {
            autopilot::GnssUse::InUse => Self::InUse,
            autopilot::GnssUse::InReserve => Self::InReserve,
            autopilot::GnssUse::Doubted => Self::Doubted,
            autopilot::GnssUse::LeftOut => Self::LeftOut,
        }
    }
}

impl From<&autopilot::OutsideAid> for OutsideAid {
    fn from(aid: &autopilot::OutsideAid) -> Self {
        Self {
            source: aid.source.0,
            aid: match aid.aid {
                autopilot::Aid::Position => Aid::Position,
                autopilot::Aid::Velocity => Aid::Velocity,
            },
            is_in_reserve: aid.is_in_reserve,
            used_at_us: aid.used_at.map(|time| time.0),
            trouble: aid.trouble.map(Into::into),
            since_us: aid.since.0,
        }
    }
}

impl From<autopilot::OutsideTrouble> for OutsideTrouble {
    fn from(trouble: autopilot::OutsideTrouble) -> Self {
        match trouble {
            autopilot::OutsideTrouble::Silent => Self::Silent,
            autopilot::OutsideTrouble::LeftOut => Self::LeftOut,
            autopilot::OutsideTrouble::FromTheFuture => Self::FromTheFuture,
            autopilot::OutsideTrouble::TooOld => Self::TooOld,
            autopilot::OutsideTrouble::OutOfOrder => Self::OutOfOrder,
            autopilot::OutsideTrouble::Refused(_) => Self::Refused,
            autopilot::OutsideTrouble::Rejected => Self::Rejected,
            autopilot::OutsideTrouble::Unused => Self::Unused,
            autopilot::OutsideTrouble::ContradictsImu => Self::ContradictsImu,
        }
    }
}
