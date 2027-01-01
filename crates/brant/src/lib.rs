//! From sensor events to actuator settings, with parts that can be swapped.
//!
//! A [`Commander`] takes a vehicle through a whole [`Mission`], from disarmed on the ground to disarmed on the ground.
//! The [`commander`] module shows its layers, from what a person asks for down to the actuators. The lowest one is an
//! [`Autopilot`], which can also be used alone: it follows one leg or holds one command.
//!
//! An [`Autopilot`] puts these parts together: an estimator from [`strapdown`], a path follower, an attitude controller
//! and a vehicle. Its [`step`](Autopilot::step) is called with every IMU sample. The [`autopilot`] module says what
//! it does, also when a part fails.
//!
//! It can also use positions and velocities from [`outside`], such as those of a program on a companion computer. It flies
//! the same without any.
//!
//! The parts can be used without it, too. One round of control of an aircraft goes through three of them:
//!
//! 1. A [`Vehicle`] turns its command into a wanted attitude and thrust ([`AttitudeThrust`]).
//! 2. An attitude controller turns that into a torque ([`TorqueThrust`]). It is any [`AttitudeLaw`], and
//!    [`torque_and_thrust`] calls it. The [`attitude`] module says which there are.
//! 3. The [`Vehicle`] turns the torque and thrust into settings of its actuators ([`Allocated`]). The torque that
//!    these could not give goes back to the attitude controller, with [`AttitudeLaw::hold_integrals`].
//!
//! A boat or a rover goes the same way with a [`HeadingSpeed`] and a [`YawThrust`] instead, and [`PidSteering`] between
//! them. A small robot whose wheels hold their own speed has the parts in [`wheels`], and needs no IMU, and a
//! [`CollisionGuard`] stops it before it runs into something. The [`motion`]
//! module says how all kinds fit into one [`Autopilot`].
//!
//! The command can come from a [`PathFollower`]. It follows a line or an orbit with any [`CourseLaw`], and the
//! [`path`] module says which there are.
//!
//! A [`Geofence`] says where a vehicle may be, and how far a straight leg stays from the border of that area.
//!
//! The [`PathFollower`], [`PidAttitude`], [`PidSteering`] and the motion of a [`Multirotor`] and of a [`FixedWing`] are block diagrams, made with
//! [`blocks`]. Each has a constant `DIAGRAM` with a drawing.
//!
//! All of them work on a [`FlightState`], which comes from a `strapdown` navigation solution. A part that fails
//! returns a [`ControlFault`], and the autopilot's [`Status`] says which one that is, and since when.
//!
//! Four classes of vehicle are in here, the [`Multirotor`], the [`FixedWing`], the [`DifferentialRobot`] on wheels and the
//! [`PropellerBoat`]. For one of each but the robot, the [`x500`], the [`aerosonde`] and the [`otter`], there are settings of
//! every part.
//!
//! [`strapdown`], [`regulate`] and [`orientate`] appear in the public API, so all three are re-exported: use
//! these re-exports to get matching versions. The general control and guidance laws are theirs. What depends
//! on the kind of vehicle is here.
//!
//! # Features
//!
//! Without any, this crate is the autopilot. It is `no_std` and has no heap, so it runs on a microcontroller. Each feature adds
//! the module of the same name:
//!
//! | Feature | What it adds | Where it runs |
//! |---|---|---|
//! | `msgs` | The vehicle's end of a line to a computer that plans, with the messages of `brant-msgs` | anywhere |
//! | `mavlink` | An adapter for ground stations, with `msgs` | anywhere |
//! | `board` | Test support, no part of the autopilot: flies a recorded mission again, to compare a microcontroller with a desktop computer, with `msgs` | anywhere |
//! | `map` | Maps and SLAM from the scans of a 2D lidar | a computer |
//! | `route` | Drives a robot to a place on such a map, with `map` | a computer |
//! | `tags` | Finds AprilTags in the pictures of a camera, and where the vehicle is by them | a computer |
//! | `world` | Simulated rooms, with a lidar and a robot that carries it, with `map` | a computer |
//! | `devices` | Simulated devices that send the same bytes as real ones, with `map` | a computer |
//! | `logs` | Reads flight logs of PX4, ArduPilot and Brant | a computer |
//! | `doctor` | Finds what is wrong with the navigation in such a log, with `logs` | a computer |
//!
//! `signals` adds no module: the control loops then keep what was on their wires, for a viewer. What is for a computer needs `std` and
//! a heap, and nothing of the autopilot uses it.
//!
//! # Parts of one's own
//!
//! No part knows which others it works with, so each can be swapped alone:
//!
//! | Part | What to implement | Example |
//! |---|---|---|
//! | Estimator | [`Estimator`](strapdown::Estimator), or only [a part of it](strapdown::Estimator#an-estimator-of-ones-own) | `tests/closed_loop/own_estimators.rs` |
//! | Path law | `orientate`'s [`Guidance`](orientate::Guidance) | at [`CourseLaw`] |
//! | Attitude law | `regulate`'s [`Controller`](regulate::Controller), and [`AttitudeLaw`] | at [`AttitudeLaw`] |
//! | Aircraft | [`Vehicle`], and [`FromPath`] for its command | at [`Vehicle`] |
//! | Boat or rover | [`Vehicle`] | at [`HeadingSpeed`] |
//! | Law for another kind of vehicle | [`Motion`] and [`MotionLaw`] | [`HeadingSpeed`] and [`PidSteering`] |
//! | Vehicle for whole missions | [`Manoeuvres`] as well | at [`Manoeuvres`] |
//!
//! The settings do depend on each other. The attitude law must be fast enough for the vehicle, as
//! [`MultirotorResponse`] says, and [`aerosonde::path_laws`] says what its path laws need.

#![cfg_attr(not(feature = "std"), no_std)]

// The code that `diagram!` makes names this crate, also where it is used in here.
extern crate self as brant;

#[cfg(all(test, not(feature = "std")))]
extern crate std;

pub mod aerosonde;
pub mod arming;
pub mod attitude;
pub mod autopilot;
pub mod blocks;
#[cfg(feature = "board")]
pub mod board;
pub mod boat;
pub mod collision_guard;
pub mod commander;
#[cfg(feature = "devices")]
pub mod devices;
#[cfg(feature = "doctor")]
pub mod doctor;
pub mod doubts;
pub mod failsafe;
pub mod fault;
pub mod fences;
pub mod fixed_wing;
mod flight;
pub mod geofence;
mod ground_watch;
mod health_watch;
pub mod height_limits;
mod height_watch;
pub mod local_alignment;
#[cfg(feature = "logs")]
pub mod logs;
pub mod loops;
pub mod manoeuvre;
#[cfg(feature = "map")]
pub mod map;
#[cfg(feature = "mavlink")]
pub mod mavlink;
pub mod measured_start;
pub mod mission;
pub mod mode;
pub mod motion;
mod motion_check;
#[cfg(feature = "msgs")]
pub mod msgs;
pub mod multirotor;
pub mod navigation_frame;
pub mod otter;
pub mod outside;
pub mod path;
mod pose_memory;
pub mod ranking;
#[cfg(feature = "route")]
pub mod route;
pub mod stages;
mod start_source;
pub mod state;
pub mod steering;
pub mod stick;
#[cfg(feature = "tags")]
pub mod tags;
#[cfg(test)]
mod testing;
pub mod vehicle;
pub mod wheels;
#[cfg(feature = "world")]
pub mod world;
pub mod x500;

pub use arming::{NotReady, Obstacle};
pub use attitude::{AttitudeLaw, AttitudeTuning, PidAttitude, torque_and_thrust, torque_limits};
pub use autopilot::{Autopilot, AutopilotConfig, Failure, Output, Status};
pub use boat::pilot::{PropellerBoatManoeuvres, PropellerBoatMemory, PropellerBoatPilot};
pub use boat::{PropellerBoat, PropellerBoatProperties, PropellerSpeeds};
pub use collision_guard::{CollisionGuard, CollisionGuardConfig, Echo, GuardReason, Guarded, RobotShape};
pub use commander::{Commander, CommanderConfig, CommanderOutput, CommanderStatus, Disarmed, NoisyImu};
pub use doubts::{Doubted, Doubts, LASTING_DOUBT};
pub use failsafe::{Failsafe, LASTING_FAILURE, LostLimits, indoor_health_limits, indoor_lost_limits, lost_limits};
pub use fault::ControlFault;
pub use fences::{Fences, MOST_FENCES};
pub use fixed_wing::{
    CourseSpeedHeight, FixedWing, FixedWingActuators, FixedWingCommand, FixedWingMemory, FixedWingPilot,
    FixedWingProcedures, FixedWingProperties, FixedWingResponse, LandingProcedure, LevelFlight,
};
pub use flight::Armed;
pub use geofence::{Geofence, GeofenceError, MOST_CORNERS, Place};
pub use height_limits::{HeightLimits, HeightLimitsError};
pub use local_alignment::{LevelingConfig, LocalAlignment, LocalAlignmentConfig, LocalPose};
pub use loops::ControlLoop;
pub use manoeuvre::{Instruction, Manoeuvre, Manoeuvres, Progress, Situation};
pub use measured_start::{MeasuredAlignment, MeasuredStart};
pub use mission::{MOST_ITEMS, Mission, MissionError, MissionItem};
pub use mode::{Mode, Refusal, Request};
pub use motion::{Motion, MotionLaw};
pub use multirotor::{
    Multirotor, MultirotorCommand, MultirotorManoeuvres, MultirotorMemory, MultirotorPilot, MultirotorProperties,
    MultirotorResponse, TrajectoryPoint,
};
pub use navigation_frame::NavigationFrame;
pub use orientate;
pub use outside::{Aid, GnssUse, OutsideAid, OutsideAids, OutsideLimits, OutsideTrouble};
pub use path::{CourseLaw, FromPath, Leg, LegDistance, PathFollower, PathLaws, PathPoint, PathSetpoint, Turn};
pub use ranking::{PositionSource, SourceRanking};
pub use regulate;
pub use stages::Stage;
pub use state::FlightState;
pub use steering::{HeadingSpeed, PidSteering, YawThrust};
pub use stick::{MovingPoint, PointLimits, StickInput};
pub use strapdown;
pub use vehicle::{Allocated, AttitudeThrust, TorqueThrust, Vehicle};
pub use wheels::pilot::{DifferentialRobotManoeuvres, DifferentialRobotMemory, DifferentialRobotPilot};
pub use wheels::{DifferentialRobot, DifferentialRobotProperties, SpeedTurn, TurnToHeading, WheelMotion};

/// The README, so that its examples are compiled with the documentation tests.
#[cfg(doctest)]
#[doc = include_str!("../README.md")]
struct Readme;
