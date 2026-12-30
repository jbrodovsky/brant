//! Short names for the quantities that several unit tests need.

use strapdown::uom::si::f64::{AngularVelocity, Length, Time, Velocity};
use strapdown::uom::si::{angular_velocity, length, time, velocity};

use crate::{MissionItem, StickInput};

pub(crate) fn meters(number: f64) -> Length {
    Length::new::<length::meter>(number)
}

pub(crate) fn seconds(number: f64) -> Time {
    Time::new::<time::second>(number)
}

/// A stick that wants so many m/s ahead and up, and a turn with so many rad/s.
pub(crate) fn stick(ahead: f64, up: f64, turn_rate: f64) -> StickInput {
    let speed = Velocity::new::<velocity::meter_per_second>;
    StickInput {
        ahead: speed(ahead),
        right: speed(0.0),
        up: speed(up),
        turn_rate: AngularVelocity::new::<angular_velocity::radian_per_second>(turn_rate),
    }
}

pub(crate) fn waypoint(north: f64, east: f64, height: f64) -> MissionItem {
    MissionItem::Waypoint {
        north: meters(north),
        east: meters(east),
        height: meters(height),
    }
}

/// The mission of the design's demo.
pub(crate) fn demo_mission() -> [MissionItem; 5] {
    [
        MissionItem::TakeOff { height: meters(60.0) },
        waypoint(800.0, 300.0, 100.0),
        MissionItem::Loiter {
            duration: seconds(60.0),
            radius: meters(120.0),
        },
        MissionItem::Return,
        MissionItem::Land,
    ]
}
