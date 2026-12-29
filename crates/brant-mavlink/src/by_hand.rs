//! A person flies the vehicle: what a joystick at the ground station says, or a program that sends velocities.

use brant_msgs::message::Stick;
use mavlink::dialects::common::{
    MANUAL_CONTROL_DATA, MavFrame, PositionTargetTypemask, SET_POSITION_TARGET_LOCAL_NED_DATA,
};
use strapdown::Micros;

use crate::settings::VehicleKind;

/// A stick that is this far over is all the way there.
const ALL_THE_WAY: f32 = 1_000.0;
/// The lever for the thrust is in the middle here, and between zero and [`ALL_THE_WAY`].
const MIDDLE_OF_THRUST: f32 = 500.0;
/// So close to the middle, a stick counts as let go: many joysticks don't come back to zero.
const SLACK: f32 = 0.05;
/// For so long after a stick has come back to the middle, the vehicle is told to stand still. After that it is told nothing, so
/// that it holds its place. A boat would otherwise drift away.
const TIME_TO_STOP: Micros = Micros(1_500_000);

/// How fast a vehicle goes with the stick all the way over.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FullStick {
    /// Ahead and backwards, in m/s. Zero for a vehicle that keeps its speed.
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

    pub(crate) const fn is_finite(&self) -> bool {
        self.ahead_m_s.is_finite()
            && self.sideways_m_s.is_finite()
            && self.up_m_s.is_finite()
            && self.turn_rate_rad_s.is_finite()
    }

    /// What the sticks of `control` say to a vehicle of this kind.
    ///
    /// Everywhere, forward, right and a turn to the right are positive. An aircraft with wings turns with the stick for the bank or
    /// with that for the yaw, and climbs if the stick is pulled. A vehicle on the ground or on the water turns with either, too.
    fn stick(&self, vehicle: VehicleKind, control: &MANUAL_CONTROL_DATA) -> Stick {
        let [forward, right, yaw] =
            [control.x, control.y, control.r].map(|number| part(f32::from(number), ALL_THE_WAY));
        let thrust = part(f32::from(control.z) - MIDDLE_OF_THRUST, MIDDLE_OF_THRUST);
        let either = (right + yaw).clamp(-1.0, 1.0);
        let (sideways, up, turn) = match vehicle {
            VehicleKind::Multirotor => (right, thrust, yaw),
            VehicleKind::FixedWing => (0.0, -forward, either),
            VehicleKind::Boat | VehicleKind::Rover => (0.0, 0.0, either),
        };
        Stick {
            ahead_m_s: forward * self.ahead_m_s,
            right_m_s: sideways * self.sideways_m_s,
            up_m_s: up * self.up_m_s,
            turn_rate_rad_s: turn * self.turn_rate_rad_s,
        }
    }
}

/// How far a stick is over, from -1 to 1, if `all` is all the way. Without its slack, it begins at zero.
fn part(number: f32, all: f32) -> f32 {
    let part = (number / all).clamp(-1.0, 1.0);
    let beyond = part.abs() - SLACK;
    if beyond > 0.0 {
        beyond.copysign(part) / (1.0 - SLACK)
    } else {
        0.0
    }
}

/// Notices when somebody has let go.
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct Hand {
    /// When a stick was away from the middle for the last time.
    moved_at: Option<Micros>,
}

/// What to do with what the sticks say.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) enum Moved {
    /// Nobody has a hand on them.
    LetGo,
    /// The vehicle is to move like this.
    To(Stick),
}

impl Hand {
    pub(crate) fn hear(
        &mut self,
        now: Micros,
        vehicle: VehicleKind,
        full: &FullStick,
        control: &MANUAL_CONTROL_DATA,
    ) -> Moved {
        let stick = full.stick(vehicle, control);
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

/// The velocity that a program asks for, as seen from a vehicle with its nose at `heading_deg`. `None` if it asks for anything
/// else, such as a place.
pub(crate) fn wanted_velocity(target: &SET_POSITION_TARGET_LOCAL_NED_DATA, heading_deg: f32) -> Option<Stick> {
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
        return None;
    }
    let (ahead_m_s, right_m_s) = match target.coordinate_frame {
        MavFrame::MAV_FRAME_LOCAL_NED | MavFrame::MAV_FRAME_LOCAL_OFFSET_NED => {
            let (sine, cosine) = libm::sincosf(heading_deg.to_radians());
            (
                target.vx * cosine + target.vy * sine,
                target.vy * cosine - target.vx * sine,
            )
        }
        frame if ALONG_THE_NOSE.contains(&(frame as u32)) => (target.vx, target.vy),
        _ => return None,
    };
    let turns = !target
        .type_mask
        .contains(PositionTargetTypemask::POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE);
    Some(Stick {
        ahead_m_s,
        right_m_s,
        up_m_s: -target.vz,
        turn_rate_rad_s: if turns { target.yaw_rate } else { 0.0 },
    })
}
