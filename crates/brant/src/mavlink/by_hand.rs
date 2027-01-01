//! A person flies the vehicle: what a joystick at the ground station says, or a program that sends velocities.

use brant_msgs::message::Stick;
use mavlink::dialects::common::{
    MANUAL_CONTROL_DATA, MavFrame, PositionTargetTypemask, SET_POSITION_TARGET_LOCAL_NED_DATA,
};
use strapdown::Micros;

use crate::mavlink::settings::VehicleKind;

/// A stick that is this far over is all the way there.
const ALL_THE_WAY: f32 = 1_000.0;
/// The lever for the thrust is in the middle here, and between zero and [`ALL_THE_WAY`].
const MIDDLE_OF_THRUST: f32 = 500.0;
/// MAVLink's number for an axis that the sender doesn't have.
const NOT_THERE: i16 = i16::MAX;
/// So close to the middle, a stick counts as let go: many joysticks don't come back to zero.
const SLACK: f32 = 0.05;
/// For so long after a stick has come back to the middle, the vehicle is told to stand still. After that it is told nothing, so
/// that it holds its place. A boat would otherwise drift away.
const TIME_TO_STOP: Micros = Micros(1_500_000);

/// How fast a vehicle goes with the stick all the way over.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FullStick {
    /// Ahead and backwards, in m/s. An aircraft with wings has no use for it: it keeps the airspeed of its missions.
    pub ahead_m_s: f32,
    /// To each side, in m/s.
    pub sideways_m_s: f32,
    /// Up and down, in m/s.
    pub up_m_s: f32,
    /// Turning, in rad/s.
    pub turn_rate_rad_s: f32,
}

impl FullStick {
    /// Numbers with which most vehicles of this kind are easy to fly. The vehicle does less if this is more than it can.
    pub const fn new(vehicle: VehicleKind) -> Self {
        let (ahead_m_s, sideways_m_s, up_m_s, turn_rate_rad_s) = match vehicle {
            VehicleKind::Multirotor => (5.0, 5.0, 2.0, 1.0),
            VehicleKind::FixedWing => (0.0, 0.0, 3.0, 0.4),
            VehicleKind::Boat => (1.5, 0.0, 0.0, 0.3),
            VehicleKind::Rover => (0.8, 0.0, 0.0, 1.0),
        };
        Self {
            ahead_m_s,
            sideways_m_s,
            up_m_s,
            turn_rate_rad_s,
        }
    }

    /// Whether all of it is finite, and nothing goes the other way.
    pub(super) fn is_possible(&self) -> bool {
        [self.ahead_m_s, self.sideways_m_s, self.up_m_s, self.turn_rate_rad_s]
            .iter()
            .all(|speed| speed.is_finite() && *speed >= 0.0)
    }

    /// What the sticks of `control` say to a vehicle of this kind.
    ///
    /// Everywhere, forward, right and a turn to the right are positive. An aircraft with wings turns with the stick for the bank or
    /// with that for the yaw, and climbs if the stick is pulled. A vehicle on the ground or on the water turns with either, too.
    fn stick(&self, vehicle: VehicleKind, control: &MANUAL_CONTROL_DATA) -> Stick {
        let [forward, right, yaw] = [control.x, control.y, control.r].map(|number| part(number, 0.0, ALL_THE_WAY));
        let thrust = thrust(control);
        let either = (right + yaw).clamp(-1.0, 1.0);
        let (ahead, sideways, up, turn) = match vehicle {
            VehicleKind::Multirotor => (forward, right, thrust, yaw),
            VehicleKind::FixedWing => (0.0, 0.0, -forward, either),
            VehicleKind::Boat | VehicleKind::Rover => (forward, 0.0, 0.0, either),
        };
        Stick {
            ahead_m_s: ahead * self.ahead_m_s,
            right_m_s: sideways * self.sideways_m_s,
            up_m_s: up * self.up_m_s,
            turn_rate_rad_s: turn * self.turn_rate_rad_s,
        }
    }
}

/// How far the lever for the thrust is from its middle, from -1 to 1.
fn thrust(control: &MANUAL_CONTROL_DATA) -> f32 {
    part(control.z, MIDDLE_OF_THRUST, MIDDLE_OF_THRUST)
}

/// How far a stick is from its `middle`, from -1 to 1, if `all` is all the way. Without its slack, it begins at zero. One that isn't
/// there is in the middle.
fn part(number: i16, middle: f32, all: f32) -> f32 {
    if number == NOT_THERE {
        return 0.0;
    }
    let part = ((f32::from(number) - middle) / all).clamp(-1.0, 1.0);
    let beyond = part.abs() - SLACK;
    if beyond > 0.0 {
        beyond.copysign(part) / (1.0 - SLACK)
    } else {
        0.0
    }
}

/// Notices when somebody has let go.
#[derive(Debug, Clone, Copy, Default)]
pub(super) struct Hand {
    /// When a stick was away from the middle for the last time.
    moved_at: Option<Micros>,
    /// Whether the lever for the thrust has ever been in the middle. Before that, nobody knows if it is where somebody has put it.
    has_centred: bool,
}

/// What to do with what the sticks say.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) enum Moved {
    /// Nobody has a hand on them.
    LetGo,
    /// The vehicle is to move like this.
    To(Stick),
}

impl Hand {
    /// What is wrong with the lever for the thrust, for a vehicle that has a use for it. A joystick that sends -1000 to 1000 rests at
    /// zero, which would mean to sink as fast as it can.
    pub(super) fn trouble_with_thrust(
        &self,
        vehicle: VehicleKind,
        control: &MANUAL_CONTROL_DATA,
    ) -> Option<&'static str> {
        if vehicle != VehicleKind::Multirotor {
            None
        } else if control.z < 0 {
            Some("The throttle must be from 0 to 1000, with 500 in the middle")
        } else {
            (!self.has_centred).then_some("Centre the throttle, at 500, to climb and sink")
        }
    }

    pub(super) fn hear(
        &mut self,
        now: Micros,
        vehicle: VehicleKind,
        full: &FullStick,
        control: &MANUAL_CONTROL_DATA,
    ) -> Moved {
        self.has_centred |= thrust(control) == 0.0;
        let mut stick = full.stick(vehicle, control);
        if vehicle == VehicleKind::Multirotor && !self.has_centred {
            stick.up_m_s = 0.0;
        }
        if stick != STILL {
            self.moved_at = Some(now);
        }
        let stops = |at: Micros| now.since(at).is_none_or(|age| age < TIME_TO_STOP);
        if self.moved_at.is_some_and(stops) {
            Moved::To(stick)
        } else {
            self.moved_at = None;
            Moved::LetGo
        }
    }
}

const STILL: Stick = Stick {
    ahead_m_s: 0.0,
    right_m_s: 0.0,
    up_m_s: 0.0,
    turn_rate_rad_s: 0.0,
};

/// The frames whose first axis is where the nose points: `BODY_NED`, `BODY_OFFSET_NED` and `BODY_FRD`. The first two are deprecated,
/// and most programs still send them.
const ALONG_THE_NOSE: [u32; 3] = [8, 9, 12];

/// Why a vehicle can't move as a program asks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum NoVelocity {
    /// It asks for something else, such as a place, or in a frame that nobody here knows.
    SomethingElse,
    /// A number isn't finite.
    NotFinite,
    /// It asks for a direction on the ground, and the vehicle doesn't know yet where its nose points.
    NoHeading,
}

/// The velocity that a program asks for, as seen from a vehicle with its nose at `heading_deg`.
///
/// The direction on the ground counts for the moment. If the vehicle turns too, it takes the direction along until the next message.
pub(super) fn wanted_velocity(
    target: &SET_POSITION_TARGET_LOCAL_NED_DATA,
    heading_deg: Option<f32>,
) -> Result<Stick, NoVelocity> {
    let needed = PositionTargetTypemask::POSITION_TARGET_TYPEMASK_VX_IGNORE
        | PositionTargetTypemask::POSITION_TARGET_TYPEMASK_VY_IGNORE
        | PositionTargetTypemask::POSITION_TARGET_TYPEMASK_VZ_IGNORE;
    let left_out = PositionTargetTypemask::POSITION_TARGET_TYPEMASK_X_IGNORE
        | PositionTargetTypemask::POSITION_TARGET_TYPEMASK_Y_IGNORE
        | PositionTargetTypemask::POSITION_TARGET_TYPEMASK_Z_IGNORE
        | PositionTargetTypemask::POSITION_TARGET_TYPEMASK_AX_IGNORE
        | PositionTargetTypemask::POSITION_TARGET_TYPEMASK_AY_IGNORE
        | PositionTargetTypemask::POSITION_TARGET_TYPEMASK_AZ_IGNORE
        | PositionTargetTypemask::POSITION_TARGET_TYPEMASK_YAW_IGNORE;
    if target.type_mask.intersects(needed) || !target.type_mask.contains(left_out) {
        return Err(NoVelocity::SomethingElse);
    }
    let turns = !target
        .type_mask
        .contains(PositionTargetTypemask::POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE);
    let turn_rate_rad_s = if turns { target.yaw_rate } else { 0.0 };
    if ![target.vx, target.vy, target.vz, turn_rate_rad_s]
        .iter()
        .all(|number| number.is_finite())
    {
        return Err(NoVelocity::NotFinite);
    }
    let (ahead_m_s, right_m_s) = match target.coordinate_frame {
        MavFrame::MAV_FRAME_LOCAL_NED | MavFrame::MAV_FRAME_LOCAL_OFFSET_NED => {
            let (sine, cosine) = libm::sincosf(heading_deg.ok_or(NoVelocity::NoHeading)?.to_radians());
            (
                target.vx * cosine + target.vy * sine,
                target.vy * cosine - target.vx * sine,
            )
        }
        frame if ALONG_THE_NOSE.contains(&(frame as u32)) => (target.vx, target.vy),
        _ => return Err(NoVelocity::SomethingElse),
    };
    Ok(Stick {
        ahead_m_s,
        right_m_s,
        up_m_s: -target.vz,
        turn_rate_rad_s,
    })
}
