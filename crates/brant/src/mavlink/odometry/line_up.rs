//! Turns the poses of a program with a frame of its own into the frame that the vehicle knows.
//!
//! Such a program begins to count where it was started, and doesn't know where north is. All that its frame has in common with
//! the vehicle's is the direction of gravity. So one place and one heading are enough to line the two up. They come from the
//! settings before the first flight, and from the vehicle afterwards. A program without an IMU doesn't even know that direction. Then
//! roll and pitch are lined up, too.
//!
//! Such programs also drift. The position gets more uncertain with the way that the vehicle has gone since.
//!
//! Whatever frame a message is in, it comes out in `LOCAL_NED`, with the attitude of the vehicle in the place of that of the
//! sensor.

use brant_msgs::message::{Place, Solution};
use mavlink::dialects::common::{MavFrame, ODOMETRY_DATA};
use strapdown::TangentPlane;
use strapdown::nalgebra::{Matrix3, UnitQuaternion, Vector3};

use super::{Useless, attitude, attitude_variances, block};
use crate::mavlink::settings::{OdometryErrors, OdometrySensor, OdometrySettings, OdometryStart, Origin};

/// Where the variances of roll, pitch and yaw are among the 21 numbers of a covariance.
const ATTITUDE_VARIANCES: [usize; 3] = [15, 18, 20];

/// How many programs with a frame of their own can be followed.
const MOST_SOURCES: usize = 4;

/// Where the vehicle is and where its nose points, in the frame of the `ODOMETRY` messages.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(in crate::mavlink) struct KnownPose {
    pub(in crate::mavlink) position_ned_m: Vector3<f64>,
    pub(in crate::mavlink) heading_rad: f64,
    /// Its roll and pitch.
    pub(in crate::mavlink) lean_rad: [f64; 2],
    /// How uncertain that is. Zero if somebody has set it.
    pub(in crate::mavlink) position_variances: Vector3<f64>,
    pub(in crate::mavlink) heading_variance: f64,
}

impl KnownPose {
    /// A solution of the vehicle can be this much older or newer than the pose to which it is moved, in microseconds.
    const LONGEST_GAP: u64 = 500_000;

    /// Where the vehicle believes that it was at `time_us`. `None` if it hasn't said so lately, or if it is in another frame than
    /// `plane`.
    pub(in crate::mavlink) fn of_the_vehicle(solution: &Solution, time_us: u64, plane: &TangentPlane) -> Option<Self> {
        let gap = time_us.abs_diff(solution.time_us);
        if gap > Self::LONGEST_GAP {
            return None;
        }
        let later = f64::from(u32::try_from(gap).ok()?) * if time_us < solution.time_us { -1e-6 } else { 1e-6 };
        let position = match solution.place {
            Place::Local { position_ned_m } if plane.is_local() => Vector3::from(position_ned_m.map(f64::from)),
            Place::Geodetic {
                latitude_deg,
                longitude_deg,
                height_m,
            } if !plane.is_local() => {
                let place = Origin {
                    latitude_deg,
                    longitude_deg,
                    height_m: f64::from(height_m),
                };
                *plane.to_local(&place.to_geodetic().ok()?.to_ecef()).si()
            }
            _ => return None,
        };
        let square = |sigma: f32| f64::from(sigma) * f64::from(sigma);
        let [_, _, heading_sigma_deg] = solution.attitude_sigma_ned_deg;
        Some(Self {
            position_ned_m: position + Vector3::from(solution.velocity_ned_m_s.map(f64::from)) * later,
            heading_rad: f64::from(solution.heading_deg).to_radians(),
            lean_rad: [solution.roll_deg, solution.pitch_deg].map(|angle| f64::from(angle).to_radians()),
            position_variances: Vector3::from(solution.position_sigma_ned_m.map(square)),
            heading_variance: square(heading_sigma_deg.to_radians()),
        })
    }
}

impl From<OdometryStart> for KnownPose {
    fn from(start: OdometryStart) -> Self {
        Self {
            position_ned_m: Vector3::from(start.position_ned_m),
            heading_rad: start.heading_deg.to_radians(),
            lean_rad: [0.0; 2],
            position_variances: Vector3::zeros(),
            heading_variance: 0.0,
        }
    }
}

/// How the frame of one program lies in the vehicle's.
#[derive(Debug, Clone, Copy, PartialEq)]
struct LineUp {
    source: u8,
    /// The number that the program changes when it begins anew.
    reset_counter: u8,
    /// Whether the program has gone astray since, so that the next message has to be lined up anew.
    is_over: bool,
    turn: UnitQuaternion<f64>,
    shift: Vector3<f64>,
    /// What the frames were lined up with.
    known: KnownPose,
    way: Way,
}

/// How far the vehicle has gone.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Way {
    length_m: f64,
    /// Where it was when the length was last added to.
    last: Vector3<f64>,
}

impl Way {
    /// A shorter step can be noise, which would add up while the vehicle stands still, in metres.
    const SHORTEST_STEP: f64 = 0.1;

    const fn from(start: Vector3<f64>) -> Self {
        Self {
            length_m: 0.0,
            last: start,
        }
    }

    /// What isn't a number, such as the height of a source without one, adds nothing.
    fn go_to(&mut self, place: &Vector3<f64>) {
        let step = (place - self.last).map(|part| if part.is_finite() { part } else { 0.0 });
        let length = step.norm();
        if length >= Self::SHORTEST_STEP {
            *self = Self {
                length_m: self.length_m + length,
                last: self.last + step,
            };
        }
    }
}

/// What became of a message.
#[derive(Debug, Clone, PartialEq)]
pub(in crate::mavlink) struct Turned {
    /// It counts from the origin of the settings, to the north, to the east and down.
    pub(in crate::mavlink) odometry: ODOMETRY_DATA,
    /// Whether the program has begun anew, and has been lined up with the vehicle again.
    pub(in crate::mavlink) is_after_reset: bool,
}

/// The programs that have a frame of their own.
#[derive(Debug, Clone, Copy, Default)]
pub(in crate::mavlink) struct LineUps([Option<LineUp>; MOST_SOURCES]);

impl LineUps {
    /// Turns the message of `source`. `known` is asked where the vehicle was at that time, if that is needed.
    pub(in crate::mavlink) fn turn(
        &mut self,
        odometry: &ODOMETRY_DATA,
        source: u8,
        settings: &OdometrySettings,
        known: impl FnOnce() -> Option<KnownPose>,
    ) -> Result<Turned, Useless> {
        let has_own_frame = odometry.frame_id != MavFrame::MAV_FRAME_LOCAL_NED;
        let level = level(&with_errors(odometry, &settings.errors), &settings.sensor)?;
        if !has_own_frame && settings.errors.drift == 0.0 {
            return Ok(Turned {
                odometry: level,
                is_after_reset: false,
            });
        }
        let before = self.0.iter().flatten().find(|line_up| line_up.source == source);
        let is_after_reset = has_own_frame
            && before.is_some_and(|before| before.is_over || before.reset_counter != odometry.reset_counter);
        let mut line_up = match before {
            Some(before) if !is_after_reset => *before,
            _ if has_own_frame => {
                let known = known().ok_or(Useless::NoLineUp)?;
                LineUp::new(&level, source, settings, known)?
            }
            _ => LineUp::as_it_is(&level, source),
        };
        let odometry = line_up.apply(&level, settings.errors.drift);
        self.keep(line_up)?;
        Ok(Turned {
            odometry,
            is_after_reset,
        })
    }

    /// Lines `source` up with the vehicle again when its next message comes, if it has a frame of its own.
    pub(in crate::mavlink) fn begin_anew(&mut self, source: u8) {
        let line_up = self.0.iter_mut().flatten().find(|line_up| line_up.source == source);
        if let Some(line_up) = line_up {
            line_up.is_over = true;
        }
    }

    fn keep(&mut self, line_up: LineUp) -> Result<(), Useless> {
        let is_its = |place: &Option<LineUp>| place.is_none_or(|kept| kept.source == line_up.source);
        // Its own place comes before a free one, because the places fill up from the front and none is ever given up.
        let place = self.0.iter_mut().find(|place| is_its(place)).ok_or(Useless::TooMany)?;
        *place = Some(line_up);
        Ok(())
    }
}

impl LineUp {
    /// Lines the frame up so that the vehicle is where it is `known` to be. In `odometry`, z points down.
    fn new(
        odometry: &ODOMETRY_DATA,
        source: u8,
        settings: &OdometrySettings,
        known: KnownPose,
    ) -> Result<Self, Useless> {
        let attitude = attitude(odometry).ok_or(Useless::NoLineUpWithoutAttitude)?;
        let turn = if settings.is_level {
            let (_, _, heading) = attitude.euler_angles();
            UnitQuaternion::from_axis_angle(&Vector3::z_axis(), known.heading_rad - heading)
        } else {
            let [roll, pitch] = known.lean_rad;
            UnitQuaternion::from_euler_angles(roll, pitch, known.heading_rad) * attitude.inverse()
        };
        let place = position(odometry);
        if !place.iter().all(|number| number.is_finite()) {
            return Err(Useless::Position);
        }
        let lever_arm = turn * attitude * Vector3::from(settings.sensor.position_frd_m);
        Ok(Self {
            source,
            reset_counter: odometry.reset_counter,
            is_over: false,
            turn,
            shift: known.position_ned_m + lever_arm - turn * place,
            known,
            way: Way::from(known.position_ned_m + lever_arm),
        })
    }

    /// For a program that counts from the vehicle's own origin.
    fn as_it_is(odometry: &ODOMETRY_DATA, source: u8) -> Self {
        let place = position(odometry).map(|number| if number.is_finite() { number } else { 0.0 });
        Self {
            source,
            reset_counter: odometry.reset_counter,
            is_over: false,
            turn: UnitQuaternion::identity(),
            shift: Vector3::zeros(),
            known: KnownPose {
                position_ned_m: place,
                heading_rad: 0.0,
                lean_rad: [0.0; 2],
                position_variances: Vector3::zeros(),
                heading_variance: 0.0,
            },
            way: Way::from(place),
        }
    }

    fn apply(&mut self, odometry: &ODOMETRY_DATA, drift: f64) -> ODOMETRY_DATA {
        let mut lined_up = turned(odometry, &self.turn);
        let place = position(&lined_up) + self.shift;
        set_position(&mut lined_up, &place);
        // A wrong heading at the start moves the vehicle to the side by the more, the further it goes.
        let way = place - self.known.position_ned_m;
        let aside = self.known.heading_variance * way.xy().norm_squared();
        self.way.go_to(&place);
        let drifted = drift * self.way.length_m;
        let more = self.known.position_variances + Vector3::new(aside, aside, 0.0).add_scalar(drifted * drifted);
        for (place, more) in [0, 6, 11].into_iter().zip(more.iter()) {
            add(&mut lined_up.pose_covariance, place, *more);
        }
        add(&mut lined_up.pose_covariance, 20, self.known.heading_variance);
        lined_up
    }
}

/// The same message with z down and the attitude of the vehicle, in a frame that isn't lined up yet.
fn level(odometry: &ODOMETRY_DATA, sensor: &OdometrySensor) -> Result<ODOMETRY_DATA, Useless> {
    let to_level = match odometry.frame_id {
        MavFrame::MAV_FRAME_LOCAL_NED => return Ok(of_the_vehicle(odometry, sensor)),
        MavFrame::MAV_FRAME_LOCAL_FRD => UnitQuaternion::identity(),
        MavFrame::MAV_FRAME_LOCAL_FLU => UnitQuaternion::from_axis_angle(&Vector3::x_axis(), core::f64::consts::PI),
        _ => return Err(Useless::Frame),
    };
    let mut level = of_the_vehicle(&turned(odometry, &to_level), sensor);
    if odometry.child_frame_id == MavFrame::MAV_FRAME_LOCAL_NED {
        // The program doesn't know where north is, so this can't be.
        level.child_frame_id = odometry.frame_id;
    }
    Ok(level)
}

/// The same message with the errors that the program doesn't state itself.
fn with_errors(odometry: &ODOMETRY_DATA, errors: &OdometryErrors) -> ODOMETRY_DATA {
    const POSITION_VARIANCES: [usize; 3] = [0, 6, 11];
    /// A program that knows nothing has to send a NaN first, and many send zeros.
    fn is_unknown(covariance: &[f32; 21]) -> bool {
        covariance.first().is_none_or(|first| first.is_nan()) || covariance.iter().all(|number| *number == 0.0)
    }
    /// Zero stands for a deviation that isn't known here either.
    fn fill(covariance: &mut [f32; 21], places: [usize; 3], sigma: Option<f64>) {
        let sigma = sigma.unwrap_or(0.0);
        for place in places {
            set(covariance, place, sigma * sigma);
        }
    }
    let mut result = odometry.clone();
    if is_unknown(&odometry.pose_covariance) && (errors.position_m.or(errors.attitude_deg)).is_some() {
        result.pose_covariance = [0.0; 21];
        fill(&mut result.pose_covariance, POSITION_VARIANCES, errors.position_m);
        let attitude = errors.attitude_deg.map(f64::to_radians);
        fill(&mut result.pose_covariance, ATTITUDE_VARIANCES, attitude);
    }
    if is_unknown(&odometry.velocity_covariance) && errors.velocity_m_s.is_some() {
        result.velocity_covariance = [0.0; 21];
        fill(&mut result.velocity_covariance, POSITION_VARIANCES, errors.velocity_m_s);
    }
    result
}

/// The same message with the attitude of the vehicle, and with the velocity along the vehicle's axes.
fn of_the_vehicle(odometry: &ODOMETRY_DATA, sensor: &OdometrySensor) -> ODOMETRY_DATA {
    let to_vehicle = sensor.to_vehicle();
    let mut result = odometry.clone();
    if to_vehicle == UnitQuaternion::identity() {
        return result;
    }
    if let Some(attitude) = attitude(odometry) {
        set_attitude(&mut result, &(attitude * to_vehicle.inverse()));
    }
    if odometry.child_frame_id == MavFrame::MAV_FRAME_BODY_FRD {
        turn_velocity(&mut result, &to_vehicle);
    }
    // The uncertainties of roll, pitch and yaw are those of the sensor. Which of them is about which axis of the vehicle
    // depends on how both are turned, so each gets the largest.
    let variances = attitude_variances(odometry);
    let largest = if variances.iter().any(|variance| variance.is_nan()) {
        f64::NAN
    } else {
        variances.into_iter().fold(0.0, f64::max)
    };
    for place in ATTITUDE_VARIANCES {
        set(&mut result.pose_covariance, place, largest);
    }
    result
}

/// The same message in a frame into which `turn` leads. A velocity along the axes of the body stays as it is.
fn turned(odometry: &ODOMETRY_DATA, turn: &UnitQuaternion<f64>) -> ODOMETRY_DATA {
    let mut result = odometry.clone();
    set_position(&mut result, &(turn * position(odometry)));
    turn_block(&mut result.pose_covariance, turn);
    if let Some(attitude) = attitude(odometry) {
        set_attitude(&mut result, &(turn * attitude));
    }
    if odometry.child_frame_id == odometry.frame_id {
        turn_velocity(&mut result, turn);
        result.child_frame_id = MavFrame::MAV_FRAME_LOCAL_NED;
    }
    result.frame_id = MavFrame::MAV_FRAME_LOCAL_NED;
    result
}

fn position(odometry: &ODOMETRY_DATA) -> Vector3<f64> {
    Vector3::new(odometry.x, odometry.y, odometry.z).map(f64::from)
}

fn set_position(odometry: &mut ODOMETRY_DATA, position: &Vector3<f64>) {
    [odometry.x, odometry.y, odometry.z] = position.map(single).into();
}

fn set_attitude(odometry: &mut ODOMETRY_DATA, attitude: &UnitQuaternion<f64>) {
    odometry.q = [attitude.w, attitude.i, attitude.j, attitude.k].map(single);
}

fn turn_velocity(odometry: &mut ODOMETRY_DATA, turn: &UnitQuaternion<f64>) {
    let velocity = turn * Vector3::new(odometry.vx, odometry.vy, odometry.vz).map(f64::from);
    [odometry.vx, odometry.vy, odometry.vz] = velocity.map(single).into();
    turn_block(&mut odometry.velocity_covariance, turn);
}

/// Turns the first three rows and columns of a covariance. How they go together with the other three is dropped, because
/// nobody asks for it.
fn turn_block(covariance: &mut [f32; 21], turn: &UnitQuaternion<f64>) {
    let turn = turn.to_rotation_matrix();
    let turned: Matrix3<f64> = turn.matrix() * block(covariance) * turn.matrix().transpose();
    let numbers = [
        (0, turned.m11),
        (1, turned.m12),
        (2, turned.m13),
        (6, turned.m22),
        (7, turned.m23),
        (11, turned.m33),
    ];
    for (place, number) in numbers {
        set(covariance, place, number);
    }
}

fn set(covariance: &mut [f32; 21], place: usize, number: f64) {
    if let Some(entry) = covariance.get_mut(place) {
        *entry = single(number);
    }
}

fn add(covariance: &mut [f32; 21], place: usize, more: f64) {
    if let Some(entry) = covariance.get_mut(place) {
        *entry += single(more);
    }
}

fn single(number: f64) -> f32 {
    strapdown::nalgebra::convert(number)
}
