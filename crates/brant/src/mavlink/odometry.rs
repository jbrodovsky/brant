//! Positions, velocities and headings from outside, as MAVLink's `ODOMETRY` has them.
//!
//! A vehicle needs to know how far off a measurement can be, along north, east and down. MAVLink sends a covariance, and
//! the line to the vehicle has room for three standard deviations. These are chosen so that they claim **no more** than
//! the covariance does, in any direction.

mod line_up;

use core::fmt;

use brant_msgs::message::{OutsideFix, OutsideMeasurement};
use mavlink::dialects::common::{MavFrame, ODOMETRY_DATA};
use strapdown::nalgebra::{Matrix3, Quaternion, UnitQuaternion, Vector3};
use strapdown::uom::si::{angle, length};
use strapdown::{Body, Geodetic, Ned, Rot, TangentPlane, Vec3};

pub(super) use line_up::{KnownPose, LineUps, Turned};

use crate::mavlink::settings::OdometrySensor;

/// How far the time of a message can be off the vehicle's clock, in microseconds. The vehicle itself is stricter. This
/// is only for clocks that count from another day.
const LONGEST_GAP: u64 = 10_000_000;

/// Why the vehicle doesn't get an `ODOMETRY` message, or a part of it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Useless {
    NoOrigin,
    OtherFrame,
    Frame,
    Failed,
    Clock,
    PositionUncertainty,
    Position,
    Velocity,
    VelocityFrame,
    VelocityUncertainty,
    Attitude,
    NoLineUp,
    NoLineUpWithoutAttitude,
    TooMany,
}

impl fmt::Display for Useless {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::NoOrigin => "no origin is set for it",
            Self::OtherFrame => "its origin isn't in the vehicle's frame",
            Self::Frame => "its frame has to be LOCAL_NED, LOCAL_FRD or LOCAL_FLU",
            Self::Failed => "it says that it has failed",
            Self::Clock => "its time isn't on the vehicle's clock, which TIMESYNC tells",
            Self::PositionUncertainty => "it doesn't say how uncertain its position is",
            Self::Position => "its position is no place",
            Self::Velocity => "its velocity isn't finite",
            Self::VelocityFrame => "the frame of its velocity has to be BODY_FRD or that of its position",
            Self::VelocityUncertainty => "it doesn't say how uncertain its velocity is",
            Self::Attitude => "its velocity needs an attitude, with its uncertainty",
            Self::NoLineUp => "the vehicle doesn't know yet where its frame begins",
            Self::NoLineUpWithoutAttitude => "its frame can't be lined up without an attitude",
            Self::TooMany => "too many programs have a frame of their own",
        })
    }
}

/// What the vehicle gets for one message.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub(super) struct Fixes {
    pub(super) position: Option<OutsideFix>,
    pub(super) velocity: Option<OutsideFix>,
    pub(super) heading: Option<OutsideFix>,
    /// Why there is one less than there could be.
    pub(super) useless: Option<Useless>,
}

impl Fixes {
    pub(super) fn none(useless: Useless) -> Self {
        Self {
            useless: Some(useless),
            ..Self::default()
        }
    }
}

/// Why nothing in a message of odometry can be used, whatever its numbers are. The `clock` is that of the vehicle, in
/// microseconds.
pub(super) fn check(
    odometry: &ODOMETRY_DATA,
    clock: u64,
    plane: &TangentPlane,
    vehicle_is_local: Option<bool>,
) -> Result<(), Useless> {
    if vehicle_is_local.is_some_and(|is_local| is_local != plane.is_local()) {
        return Err(Useless::OtherFrame);
    }
    if odometry.quality < 0 {
        return Err(Useless::Failed);
    }
    if odometry.time_usec.abs_diff(clock) > LONGEST_GAP {
        return Err(Useless::Clock);
    }
    Ok(())
}

/// Turns the message of `source` into fixes. It has to be in `LOCAL_NED`, and [checked](check).
pub(super) fn fixes(odometry: &ODOMETRY_DATA, source: u8, plane: &TangentPlane, sensor: &OdometrySensor) -> Fixes {
    let fix = |measured| OutsideFix {
        source,
        measured_at_us: odometry.time_usec,
        lever_arm_frd_m: sensor.position_frd_m.map(strapdown::nalgebra::convert),
        measured,
    };
    let position = position(odometry, plane).transpose();
    let velocity = velocity(odometry).transpose();
    Fixes {
        useless: position.err().or_else(|| velocity.err()),
        position: position.ok().flatten().map(fix),
        velocity: velocity.ok().flatten().map(fix),
        heading: heading(odometry).map(fix),
    }
}

/// The position, if there is one.
fn position(odometry: &ODOMETRY_DATA, plane: &TangentPlane) -> Option<Result<OutsideMeasurement, Useless>> {
    let place = [odometry.x, odometry.y, odometry.z];
    // This is how a source says that it knows only its velocity.
    if place.iter().all(|number| number.is_nan()) {
        return None;
    }
    Some(measured_position(odometry, place, plane))
}

fn measured_position(
    odometry: &ODOMETRY_DATA,
    place: [f32; 3],
    plane: &TangentPlane,
) -> Result<OutsideMeasurement, Useless> {
    let covariance = block(&odometry.pose_covariance);
    // Only in its own frame can the vehicle do without the height.
    let has_no_height = plane.is_local() && covariance.m33 == f64::INFINITY;
    let sigma_ned_m = if has_no_height {
        deviations_without_height(covariance)
    } else {
        standard_deviations(&covariance)
    };
    let sigma_ned_m = sigma_ned_m.ok_or(Useless::PositionUncertainty)?;
    let local = Vec3::from_si(Vector3::from(place.map(f64::from)));
    if plane.is_local() {
        // These are the axes and the origin of the vehicle's own frame.
        let (position_ned_m, is_place) = if has_no_height {
            let down = if place[2].is_nan() { 0.0 } else { place[2] };
            (
                [place[0], place[1], down],
                place[0].is_finite() && place[1].is_finite() && down.is_finite(),
            )
        } else {
            (place, place.iter().all(|number| number.is_finite()))
        };
        return is_place
            .then_some(OutsideMeasurement::LocalPosition {
                position_ned_m,
                sigma_ned_m,
            })
            .ok_or(Useless::Position);
    }
    let place = Geodetic::from_ecef(&plane.to_ecef(&local)).map_err(|_| Useless::Position)?;
    Ok(OutsideMeasurement::Position {
        latitude_deg: place.latitude().get::<angle::degree>(),
        longitude_deg: place.longitude().get::<angle::degree>(),
        height_m: strapdown::nalgebra::convert(place.height().get::<length::meter>()),
        sigma_ned_m,
    })
}

/// The velocity, if there is one.
fn velocity(odometry: &ODOMETRY_DATA) -> Option<Result<OutsideMeasurement, Useless>> {
    let velocity = [odometry.vx, odometry.vy, odometry.vz].map(f64::from);
    if velocity.iter().all(|number| number.is_nan()) {
        return None;
    }
    Some(measured_velocity(odometry, Vector3::from(velocity)))
}

fn measured_velocity(odometry: &ODOMETRY_DATA, velocity: Vector3<f64>) -> Result<OutsideMeasurement, Useless> {
    if !velocity.iter().all(|number| number.is_finite()) {
        return Err(Useless::Velocity);
    }
    let covariance = block(&odometry.velocity_covariance);
    let (velocity, covariance) = match odometry.child_frame_id {
        MavFrame::MAV_FRAME_LOCAL_NED => (velocity, covariance),
        MavFrame::MAV_FRAME_BODY_FRD => from_body(odometry, &velocity, &covariance)?,
        _ => return Err(Useless::VelocityFrame),
    };
    Ok(OutsideMeasurement::Velocity {
        velocity_ned_m_s: velocity.map(strapdown::nalgebra::convert).into(),
        sigma_ned_m_s: standard_deviations(&covariance).ok_or(Useless::VelocityUncertainty)?,
    })
}

/// Turns a velocity along the body's axes to north, east and down. An error of the attitude turns it by as much, so that
/// adds to its uncertainty.
fn from_body(
    odometry: &ODOMETRY_DATA,
    velocity: &Vector3<f64>,
    covariance: &Matrix3<f64>,
) -> Result<(Vector3<f64>, Matrix3<f64>), Useless> {
    let attitude = attitude(odometry).ok_or(Useless::Attitude)?.to_rotation_matrix();
    let of_attitude = attitude_variances(odometry);
    if !of_attitude
        .iter()
        .all(|variance| variance.is_finite() && *variance >= 0.0)
    {
        return Err(Useless::Attitude);
    }
    let from_attitude = Matrix3::identity() * (velocity.norm_squared() * of_attitude.iter().sum::<f64>());
    let turned = attitude.matrix() * covariance * attitude.matrix().transpose();
    Ok((attitude * velocity, turned + from_attitude))
}

/// Where the nose points. `None` if the message doesn't say it with its uncertainty: few need it, so that is no complaint.
fn heading(odometry: &ODOMETRY_DATA) -> Option<OutsideMeasurement> {
    let attitude: Rot<Body, Ned> = Rot::from_raw(attitude(odometry)?);
    let [_, _, variance] = attitude_variances(odometry);
    (variance.is_finite() && variance > 0.0).then(|| OutsideMeasurement::Heading {
        heading_deg: strapdown::nalgebra::convert(attitude.roll_pitch_heading().heading.get::<angle::degree>()),
        sigma_deg: strapdown::nalgebra::convert(libm::sqrt(variance).to_degrees()),
    })
}

/// The variances of roll, pitch and yaw, in rad^2. All are NaN if the first number of the covariance is: this is how a
/// source says that it knows none of it, whatever the other numbers are.
fn attitude_variances(odometry: &ODOMETRY_DATA) -> [f64; 3] {
    let [first, .., roll, _, _, pitch, _, yaw] = odometry.pose_covariance.map(f64::from);
    if first.is_nan() {
        return [f64::NAN; 3];
    }
    [roll, pitch, yaw]
}

/// The turn from the body's axes to north, east and down. `None` if there is none.
fn attitude(odometry: &ODOMETRY_DATA) -> Option<UnitQuaternion<f64>> {
    let [w, x, y, z] = odometry.q.map(f64::from);
    let attitude = Quaternion::new(w, x, y, z);
    (0.99..1.01)
        .contains(&attitude.norm())
        .then(|| UnitQuaternion::from_quaternion(attitude))
}

/// The first three rows and columns of a covariance, of which MAVLink sends the upper right half.
fn block(covariance: &[f32; 21]) -> Matrix3<f64> {
    let [xx, xy, xz, _, _, _, yy, yz, _, _, _, zz, ..] = covariance.map(f64::from);
    Matrix3::new(xx, xy, xz, xy, yy, yz, xz, yz, zz)
}

/// Three standard deviations without any correlation that claim no more than `covariance`. `None` if it is none.
///
/// The variance along each axis is the sum over the sizes of its row. The difference between this and the covariance has
/// a diagonal that outweighs the rest of its row, and no such matrix has a negative eigenvalue.
fn standard_deviations(covariance: &Matrix3<f64>) -> Option<[f32; 3]> {
    let is_right = covariance.iter().all(|number| number.is_finite())
        && covariance.diagonal().iter().all(|variance| *variance > 0.0);
    is_right.then(|| {
        let sums = covariance.map(f64::abs).column_sum();
        sums.map(|variance| strapdown::nalgebra::convert(libm::sqrt(variance)))
            .into()
    })
}

/// The same for a position without a height, whose third deviation is infinite. How its error depends on the others means nothing.
fn deviations_without_height(mut covariance: Matrix3<f64>) -> Option<[f32; 3]> {
    covariance.fill_row(2, 0.0);
    covariance.fill_column(2, 0.0);
    covariance.m33 = 1.0;
    standard_deviations(&covariance).map(|[north, east, _]| [north, east, f32::INFINITY])
}
