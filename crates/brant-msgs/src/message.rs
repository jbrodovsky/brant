//! Every message that can cross the line, with all that is in it.
//!
//! Linux sends a [`ToVehicle`], and the vehicle sends a [`FromVehicle`]. Nothing else exists.
//!
//! These types are only what goes over the line. They are separate from those of `strapdown` and `brant-flight`,
//! so that a change there doesn't change the line, and conversions lead from one to the other. The unit of a number
//! is in its name. **All times are those of the vehicle's clock**, in microseconds.
//!
//! The order of the variants and of the fields is what the bytes mean. So whoever changes anything here also counts up
//! [`VERSION`](crate::VERSION).

use serde::{Deserialize, Serialize};

/// A message, with the way that it goes.
///
/// A line can bring back what was sent on it, as one with a single pair of wires does. So each side takes only what is
/// meant for it.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum Message {
    /// From Linux to the vehicle.
    ToVehicle(ToVehicle),
    /// From the vehicle to Linux.
    FromVehicle(FromVehicle),
}

/// What Linux sends. There is no actuator setting among it, and no command that goes past the vehicle's own rules.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum ToVehicle {
    /// Linux is there, and has nothing else to say.
    ///
    /// The vehicle notes the time, as it does with every message.
    Heartbeat,
    /// Linux asks the vehicle to do something.
    ///
    /// The vehicle gives it to its `Commander`, and sends the answer: a [`FromVehicle::RequestAnswer`].
    Request(Request),
    /// One item of a mission.
    ///
    /// The vehicle gives it to its [`Upload`](crate::Upload). With the last missing one, it gives the mission to its
    /// `Commander`, and sends the answer: a [`FromVehicle::MissionAnswer`].
    MissionItem(NumberedItem),
    /// Where the vehicle is or how fast it moves, from a source that Linux has.
    ///
    /// The vehicle checks it and uses it if it can. There is no answer: [`FromVehicle::Outside`] says how the source is
    /// getting on. The vehicle never needs any.
    Outside(OutsideFix),
    /// How a person wants a vehicle to move that [holds](Mode::Hold).
    ///
    /// The vehicle does that for [`STICK_LASTS`](crate::STICK_LASTS), and then holds again. So send it at least five times a second as
    /// long as somebody has a hand on the stick. There is no answer: the vehicle ignores it unless it holds, which its status says.
    Stick(Stick),
}

/// What the vehicle sends. Linux shows it, writes it to its log and plans with it.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum FromVehicle {
    /// What became of a request.
    RequestAnswer(RequestAnswer),
    /// What became of a mission.
    MissionAnswer(MissionAnswer),
    /// What the vehicle is doing.
    Status(Status),
    /// Where the vehicle is and how it moves. While it is disarmed, this is where it would start from, and there is none
    /// until it knows that.
    Solution(Solution),
    /// Where the position comes from, and how the sources of [`ToVehicle::Outside`] are getting on. There is none while the vehicle is disarmed.
    Outside(OutsideStatus),
}

// ---- Requests ----

/// What Linux can ask for. The table in `brant_flight::mode` says when the vehicle does it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Request {
    /// Arm, and fly the mission as soon as the navigation can be trusted.
    Arm,
    /// Disarm on the ground.
    Disarm,
    /// Stay where it is.
    Hold,
    /// Go on with what a hold has interrupted.
    Continue,
    /// Fly back to the start and land there.
    Return,
    /// Land where it is.
    Land,
}

/// What the vehicle says to a [`Request`].
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct RequestAnswer {
    /// What it was asked.
    pub request: Request,
    /// `Ok` if it does that, or why it doesn't. Then it goes on as if nothing had been asked.
    pub result: Result<(), Refusal>,
}

/// Why the vehicle doesn't do what it was asked.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum Refusal {
    /// It is disarmed.
    Disarmed,
    /// It is armed already.
    Armed,
    /// It is armed, but still or again on the ground.
    OnTheGround,
    /// It is in the air.
    InTheAir,
    /// It is in the air, and can't break off what it does now. A little later, it may do what it was asked.
    Committed,
    /// It doesn't hold, so there is nothing to go on with.
    NothingHeld,
    /// It is doing that already, or it comes down and can do nothing else.
    Already(Mode),
    /// It can't be armed yet, for all these reasons.
    NotReady(NotReady),
    /// Its estimator or its autopilot couldn't be made. A setting is wrong.
    Fault(Fault),
    /// It is on the wrong side of a fence, so it can only return or land.
    OutsideFence,
}

// ---- Missions ----

/// One item of a mission, and which one of how many it is.
///
/// Each item says to which mission it belongs. So it doesn't matter in which order the items come, whether one comes
/// twice, or how often Linux begins again.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct NumberedItem {
    /// The [checksum](crate::mission_checksum) over all items of the mission. It also stands for the mission: items
    /// with another one belong to another mission.
    pub mission: u32,
    /// How many items the mission has.
    pub count: u8,
    /// The number of this one. The first is number 1.
    pub number: u8,
    /// The item.
    pub item: MissionItem,
}

/// One part of a mission. Places and heights are given from the start, which is where the vehicle is armed.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum MissionItem {
    /// Take off, and climb to a height.
    TakeOff {
        /// The height.
        height_m: f64,
    },
    /// Fly straight from the place before to this one.
    Waypoint {
        /// How far it is to the north.
        north_m: f64,
        /// How far it is to the east.
        east_m: f64,
        /// Its height.
        height_m: f64,
    },
    /// Stay at the place before for a while.
    Loiter {
        /// For how long.
        duration_s: f64,
        /// The radius of the circle, for a vehicle that has to circle.
        radius_m: f64,
    },
    /// Fly the waypoints backwards to the start.
    Return,
    /// Land at the place before.
    Land,
}

/// What the vehicle says to a mission of which it has all items.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct MissionAnswer {
    /// Which mission this is about: the [`NumberedItem::mission`] of its items.
    pub mission: u32,
    /// `Ok` if the vehicle has stored it for its next flight, in the place of the one before.
    ///
    /// **That doesn't mean that the vehicle can fly it.** The next [`Status`] says that: either [`Disarmed::ready`] has
    /// an [`Obstacle::CannotFly`], or it can.
    pub result: Result<(), MissionRefusal>,
}

/// Why the vehicle doesn't take a mission. It keeps the one that it has.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum MissionRefusal {
    /// All items are there, but they don't have the checksum that came with them. They have to be sent again.
    WrongChecksum,
    /// No vehicle can fly this. `brant_flight::Mission::new` says why, and Linux can ask it too.
    Invalid {
        /// The number of the item that is wrong. `None` if it is the mission as a whole.
        item: Option<u8>,
    },
    /// The vehicle takes no mission now, because it is [armed](Refusal::Armed).
    NotNow(Refusal),
}

// ---- Status ----

/// What the vehicle is doing.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Status {
    /// The time for which this holds.
    pub time_us: u64,
    /// What its commander says.
    pub commander: CommanderStatus,
}

/// What the commander of the vehicle says.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum CommanderStatus {
    /// The vehicle is disarmed.
    Disarmed(Disarmed),
    /// The vehicle is armed.
    Armed(Armed),
}

/// How a disarmed vehicle is getting on.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Disarmed {
    /// Whether it can be armed now, or all that keeps it from that.
    pub ready: Result<(), NotReady>,
    /// The source of positions that it would start from now. `None` if it starts at a pose that somebody has assigned.
    pub starts_from: Option<PositionSource>,
    /// If an IMU is noisier than stated, which one and by how much. It can be armed all the same.
    pub noisy_imu: Option<NoisyImu>,
    /// If it gave up its last take-off, what it couldn't trust.
    pub gave_up: Option<Doubts>,
    /// If its last flight ended because a part failed, how that was. **It may have been in the air.**
    pub failed: Option<Failure>,
}

/// An IMU that is noisier than stated. Of several, it is the noisiest.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct NoisyImu {
    /// Its number. The first one is 0.
    pub imu: u8,
    /// How many times the stated noise its accelerometer has.
    pub accel: f32,
    /// The same for its gyroscope.
    pub gyro: f32,
}

/// How an armed vehicle is getting on.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct Armed {
    /// How far the flight is.
    pub stage: Stage,
    /// While it holds: what it did before, and does again after a [`Request::Continue`].
    pub held: Option<Stage>,
    /// Why it does something else than it was asked to do.
    pub failsafe: Option<Failsafe>,
    /// Whether it stands on the ground. Then it can be disarmed.
    pub is_on_the_ground: bool,
    /// Whether it can't break off what it does now. Then it refuses every request.
    pub is_committed: bool,
    /// What can't be trusted of its navigation.
    pub doubts: Doubts,
    /// It can't follow the leg that it has come to. **It flies on along the old one, past its end.** If that lasts, it
    /// [comes down](Failsafe::CannotFollow).
    pub refused_leg: Option<Failure>,
    /// Which parts of its autopilot fail.
    pub failures: Failures,
}

/// Why a vehicle does something else than it was asked to do.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Failsafe {
    /// A part of its autopilot has failed for too long. It switches its actuators off.
    PartFails(Failure),
    /// Its navigation is too uncertain. It comes down level until that is over. The [`Armed::doubts`] say what it is.
    NavigationLost,
    /// It can't follow its path. It comes down level.
    CannotFollow(Failure),
    /// It is far below its leg and doesn't come closer. It comes down level.
    LosesHeight,
    /// It is on the wrong side of a fence. It returns.
    OutsideFence {
        /// The number of the fence. The first one is number 1.
        fence: u8,
    },
    /// It isn't below its ceiling. It returns.
    AboveCeiling,
    /// It isn't above its floor. It returns.
    BelowFloor,
}

/// How far a flight is. The mission says where that is, so the places aren't sent.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct Stage {
    /// What the vehicle is doing.
    pub mode: Mode,
    /// The number of the mission's item that it flies, or was flying when it was told to do something else. On the way
    /// back, this is the waypoint that it comes from, so it counts down.
    pub item: u8,
    /// How it does that.
    pub manoeuvre: Manoeuvre,
}

/// What an armed vehicle is doing.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Mode {
    /// It takes off, or waits on the ground until it can.
    TakeOff,
    /// It flies to a waypoint of its mission, or loiters there.
    Mission,
    /// It stays where it is until it is told to go on.
    Hold,
    /// It flies back to the start.
    Return,
    /// It lands.
    Land,
    /// It comes down level, without knowing where it is.
    Descend,
}

/// The part of a flight that a vehicle is at.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Manoeuvre {
    /// It stands on the ground until its navigation can be trusted. **Don't launch an aircraft now.**
    Wait,
    /// It leaves the ground, or is ready for its launch.
    TakeOff,
    /// It flies along a line.
    Line,
    /// It hovers or circles.
    Loiter,
    /// It climbs at the place where it is.
    Climb,
    /// It lands.
    Land,
    /// It comes down level.
    Descend,
}

/// All that keeps a vehicle from being armed. There is at least one reason, and the last places can be empty.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct NotReady(pub [Option<Obstacle>; MOST_OBSTACLES]);

/// How many reasons a [`NotReady`] has room for: four of the alignment, and one of the mission.
pub const MOST_OBSTACLES: usize = 5;

/// One thing that keeps a vehicle from being armed.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum Obstacle {
    /// It doesn't know yet where it is and how it stands.
    Alignment(Missing),
    /// It has no mission.
    NoMission,
    /// It can't fly a part of its mission, or of the way back from there. This is the first such part.
    CannotFly {
        /// The part.
        stage: Stage,
        /// What the vehicle says about it.
        fault: Fault,
    },
    /// A fence forbids a part of its mission. This is the first such part.
    CrossesFence {
        /// The number of the item that leads across the fence.
        item: u8,
        /// The number of the fence.
        fence: u8,
    },
    /// Its fences are in another navigation frame than the vehicle: one is on the Earth, and the other is local.
    FencesInOtherFrame,
    /// Its start is no place in its navigation frame.
    StartInOtherFrame,
    /// Nobody knows where it is since its last flight.
    StartUnknown,
    /// Its mission leads to a height that isn't above its floor.
    BelowFloor {
        /// The number of the item that does.
        item: u8,
    },
    /// Its mission leads to a height that isn't below its ceiling.
    AboveCeiling {
        /// The number of the item that does.
        item: u8,
    },
    /// It would return at a height that isn't below its ceiling.
    ReturnsAboveCeiling,
    /// The way back from an item leads across a fence.
    ReturnsAcrossFence {
        /// The number of the item.
        item: u8,
        /// The number of the fence.
        fence: u8,
    },
    /// Its heading at the start is too uncertain.
    HeadingTooUncertain {
        /// Its standard deviation.
        sigma_deg: f32,
        /// The largest that is allowed.
        limit_deg: f32,
    },
}

/// One thing that the alignment of a vehicle lacks. `strapdown::Missing` explains each of them.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum Missing {
    /// There haven't been 2 s of IMU data yet.
    ImuData,
    /// The IMU shows that the vehicle moves.
    Moving {
        /// How much the specific force changes.
        accel_spread_m_s2: f32,
        /// How far the specific force is off gravity.
        accel_offset_m_s2: f32,
        /// How much the rate of turn changes.
        gyro_spread_deg_s: f32,
        /// The mean rate of turn.
        gyro_mean_deg_s: f32,
    },
    /// No IMU data come.
    ImuSilent {
        /// Since when.
        since_us: u64,
    },
    /// The IMU shows no movement, but something else does.
    HiddenMovement(HiddenMovement),
    /// The vehicle stands, but not for long enough.
    Time {
        /// For how long.
        stood_us: u64,
        /// Why it had to start over, if it did because of this.
        after: Option<HiddenMovement>,
    },
    /// There are no fixes of GNSS that a start could rest on.
    Fixes(SensorProblem),
    /// The same for the positions of a source from outside, if the vehicle is to start from those.
    Positions {
        /// The number of the source.
        source: u8,
        /// What is wrong with its positions.
        problem: SensorProblem,
    },
    /// There are no samples of the barometer that a start could rest on.
    BaroSamples(SensorProblem),
    /// There are no headings that a start could rest on, if they are to come from another source than the magnetometer.
    Headings {
        /// The number of the source.
        source: u8,
        /// What is wrong with its headings.
        problem: SensorProblem,
    },
    /// That source says that its headings are too uncertain.
    HeadingTooUncertain {
        /// The number of the source.
        source: u8,
        /// The standard deviation that it states.
        sigma_deg: f32,
    },
    /// The Earth's magnetic field here isn't known.
    MagneticModel,
    /// There are no samples of the magnetometer that a heading could rest on.
    MagSamples(SensorProblem),
    /// The Earth's magnetic field is too weak along the ground.
    FieldTooWeak {
        /// The standard deviation that the heading would have.
        sigma_deg: f32,
    },
    /// The magnetometer is said to have too large a bias.
    MagBiasTooLarge {
        /// The standard deviation that the heading would have.
        sigma_deg: f32,
    },
    /// The magnetic field isn't as strong as that of the Earth.
    Disturbed {
        /// How much stronger it is along the ground.
        horizontal_ut: f32,
        /// How much stronger it is along down.
        vertical_ut: f32,
    },
    /// One of several IMUs contradicts the others.
    Imu {
        /// Its number. The first one is 0.
        imu: u8,
        /// Whether it sends nothing usable. Otherwise, it says something else than the others.
        is_silent: bool,
    },
    /// The IMU is noisier than allowed.
    TooNoisy {
        /// How many times the stated noise its accelerometer has.
        accel: f32,
        /// The same for its gyroscope.
        gyro: f32,
    },
    /// The flight before ended without a usable uncertainty of the position or the heading that somebody had stated. They have to
    /// state it again.
    RestartUncertainty,
    /// There are fixes, but none has a velocity. A vehicle that aligns on its way needs one.
    Velocities,
    /// There are no solutions of the carrier that a start could rest on.
    Carrier(SensorProblem),
    /// The gyroscope is too coarse to show north by the rotation of the Earth.
    GyroTooCoarse {
        /// The standard deviation that the heading would have.
        sigma_deg: f32,
    },
    /// The rate of turn isn't that of the Earth, so the vehicle turns slowly, or the gyroscope has a larger bias than stated.
    NotTheEarthRate {
        /// How much faster it is along the ground.
        horizontal_deg_h: f32,
        /// How much faster it is about down.
        vertical_deg_h: f32,
    },
    /// The vehicle hasn't sped up, braked or turned enough yet to show its heading.
    HeadingHidden {
        /// The standard deviation that the heading would have.
        sigma_deg: f32,
    },
    /// Something for which this version of the protocol has no word. `strapdown` can add reasons.
    Other,
}

/// A movement that the IMU doesn't show.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum HiddenMovement {
    /// GNSS says that the vehicle has this speed.
    Speed {
        /// The speed.
        speed_m_s: f32,
    },
    /// The vehicle has tilted slowly.
    Tilt {
        /// By how much.
        tilt_deg: f32,
    },
    /// The fixes say that the vehicle has drifted.
    Distance {
        /// How far.
        distance_m: f32,
    },
    /// The magnetic field has changed.
    FieldChange {
        /// By how much.
        change_ut: f32,
    },
    /// The source of the heading says that the vehicle has turned.
    Turn {
        /// By how much.
        turn_deg: f32,
    },
}

/// Why what a sensor measured isn't enough for a start.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum SensorProblem {
    /// Nothing comes from it.
    Silent,
    /// It hasn't been heard for long enough.
    HeardFor {
        /// For how long it has.
        heard_us: u64,
    },
    /// Some of what it measured is far off the rest.
    Disagrees {
        /// How far.
        distance_m: f32,
    },
    /// The same for headings.
    DisagreesOnHeading {
        /// How far.
        angle_deg: f32,
    },
    /// The same for the velocities while the vehicle moves.
    DisagreesOnVelocity {
        /// How far.
        speed_m_s: f32,
    },
}

/// What can't be trusted of the navigation. `None` is trusted.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Doubts {
    /// The position along the ground.
    pub position: Option<Doubted>,
    /// The height.
    pub height: Option<Doubted>,
    /// The velocity.
    pub velocity: Option<Doubted>,
    /// Roll and pitch.
    pub tilt: Option<Doubted>,
    /// The heading.
    pub heading: Option<Doubted>,
}

/// Why something can't be trusted, and since when.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct Doubted {
    /// Since when it has been doubted without a break, for whatever reason.
    pub since_us: u64,
    /// Why, at the moment.
    pub doubt: Doubt,
}

/// Why something can't be trusted.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Doubt {
    /// The estimator has stopped.
    Stopped {
        /// The time of its last solution.
        since_us: u64,
    },
    /// Too many of the last measurements looked wrong.
    Rejected,
    /// Nothing that shows it was used for too long.
    NotMeasured {
        /// When the last such measurement was made.
        since_us: u64,
    },
    /// The estimator itself says that it isn't sure enough.
    TooUncertain,
}

/// The parts of the autopilot, and why each of them fails. `None` works, or wasn't needed yet.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Failures {
    /// A sensor event was refused.
    pub event: Option<Failure>,
    /// It isn't known where the vehicle is now.
    pub state: Option<Failure>,
    /// The path can't be followed.
    pub path: Option<Failure>,
    /// No attitude and thrust could be worked out.
    pub command: Option<Failure>,
    /// The attitude controller failed.
    pub attitude: Option<Failure>,
    /// No actuator settings could be worked out.
    pub allocation: Option<Failure>,
    /// The vehicle has to do without its airspeed.
    pub airspeed: Option<Failure>,
}

/// Why something fails, and since when.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct Failure {
    /// The time of the first failure after it worked last.
    pub since_us: u64,
    /// Why it failed last.
    pub fault: Fault,
}

/// What kind of fault it is. The vehicle knows more about it, mostly as a text, and no text is sent.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Fault {
    /// A controller or the allocation failed.
    Control,
    /// A guidance law failed.
    Guidance,
    /// The navigation solution can't be used, or a sensor event was refused.
    Navigation,
    /// There is no leg to follow, or it is one that the vehicle can't fly.
    Path,
    /// A setting can't work.
    Setting,
    /// The vehicle needs its airspeed, and there is no reading.
    AirspeedMissing,
    /// The vehicle needs its airspeed, and doesn't believe the reading.
    AirspeedNotBelieved,
}

// ---- Solution ----

/// Where the vehicle is and how it moves.
///
/// The `sigma`s are standard deviations: how uncertain the vehicle is of each number.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Solution {
    /// The time for which this holds.
    pub time_us: u64,
    /// Where it is.
    pub place: Place,
    /// The velocity to the north, to the east and down.
    pub velocity_ned_m_s: [f32; 3],
    /// The roll angle.
    pub roll_deg: f32,
    /// The pitch angle.
    pub pitch_deg: f32,
    /// The heading, from north towards east.
    pub heading_deg: f32,
    /// How uncertain the position is to the north, to the east and down.
    pub position_sigma_ned_m: [f32; 3],
    /// How uncertain the velocity is to the north, to the east and down.
    pub velocity_sigma_ned_m_s: [f32; 3],
    /// How uncertain the attitude is about north, east and down. The third is that of the heading.
    pub attitude_sigma_ned_deg: [f32; 3],
}

/// Where a vehicle is, in the frame that it navigates in.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum Place {
    /// On the Earth.
    Geodetic {
        /// The latitude (WGS 84).
        latitude_deg: f64,
        /// The longitude.
        longitude_deg: f64,
        /// The height above the ellipsoid.
        height_m: f32,
    },
    /// In a frame that is nowhere on the Earth, such as that of a room.
    Local {
        /// How far it is north, east and down of the origin of that frame.
        position_ned_m: [f32; 3],
    },
}

// ---- By hand ----

/// How a person wants the vehicle to move, seen from the vehicle: along its nose, to its right and up, whatever its bank.
///
/// Each vehicle does what it can of it, and moves no faster than on its missions. `brant_flight::stick` has the rest.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Stick {
    /// How fast to go where the nose points, negative backwards. For a fixed-wing, this is the airspeed, and zero is that of its
    /// missions.
    pub ahead_m_s: f32,
    /// How fast to go to the right, negative to the left.
    pub right_m_s: f32,
    /// How fast to climb, negative to sink.
    pub up_m_s: f32,
    /// How fast to turn to the right, negative to the left.
    pub turn_rate_rad_s: f32,
}

// ---- From outside ----

/// A position, a velocity or a heading from a source outside of the autopilot. `brant_flight::outside` says what the vehicle does
/// with it.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct OutsideFix {
    /// The number of the source. Each is judged by itself, so two that can fail by themselves need two numbers.
    pub source: u8,
    /// When it was measured, **on the vehicle's clock**. Not when it was sent.
    pub measured_at_us: u64,
    /// How far the sensor is from the vehicle's reference point: forward, to the right and down. Zero if the source has
    /// allowed for that already.
    pub lever_arm_frd_m: [f32; 3],
    /// What was measured.
    pub measured: OutsideMeasurement,
}

/// What a source outside of the autopilot has measured.
///
/// The `sigma`s are standard deviations. They must have all errors in them, also those that stay the same from one
/// message to the next.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum OutsideMeasurement {
    /// Where the sensor is on the Earth. A vehicle that navigates in a local frame can't use it.
    Position {
        /// The latitude (WGS 84).
        latitude_deg: f64,
        /// The longitude.
        longitude_deg: f64,
        /// The height above the ellipsoid.
        height_m: f32,
        /// How uncertain that is to the north, to the east and down. For a source that knows no height, let the third be
        /// large, such as 1000 m.
        sigma_ned_m: [f32; 3],
    },
    /// How fast the sensor moves over the ground.
    Velocity {
        /// The velocity to the north, to the east and down.
        velocity_ned_m_s: [f32; 3],
        /// How uncertain that is.
        sigma_ned_m_s: [f32; 3],
    },
    /// Where the nose of the vehicle points. A vehicle whose alignment [asks this source](strapdown::HeadingOrigin::Other)
    /// starts from it. It doesn't use it in flight yet.
    Heading {
        /// From north towards east.
        heading_deg: f32,
        /// How uncertain that is.
        sigma_deg: f32,
    },
    /// Where the sensor is in the local frame of the vehicle, such as that of a room. A vehicle that navigates on the Earth can't use
    /// it.
    LocalPosition {
        /// How far it is north, east and down of the origin of that frame.
        position_ned_m: [f32; 3],
        /// How uncertain that is. For a source that knows no height, such as a lidar that scans level, let the third be infinite. The
        /// third number of the position then means nothing, but has to be a number. From 100 m on, a deviation counts as infinite.
        sigma_ned_m: [f32; 3],
    },
}

/// Where the vehicle has its position from, and how all sources outside of the autopilot are getting on that it has heard
/// since it was armed.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct OutsideStatus {
    /// The time for which this holds.
    pub time_us: u64,
    /// The source whose positions lead. `None` if none gives good ones.
    pub position_source: Option<PositionSource>,
    /// What became of the last fix of GNSS. `None` if none has come.
    pub gnss: Option<GnssUse>,
    /// Each kind of message of each source. The last places can be empty.
    pub aids: [Option<OutsideAid>; MOST_AIDS],
    /// Since when each GNSS receiver of the vehicle has been left out, because it contradicts the others or because its filter failed. `None` for
    /// one that hasn't been, or that the vehicle doesn't have. Only a navigator with a filter for each receiver leaves one out.
    #[serde(default)]
    pub receivers_left_out_us: [Option<u64>; MOST_RECEIVERS],
}

/// Where a position comes from.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum PositionSource {
    /// The vehicle's GNSS receiver.
    Gnss,
    /// The source with this number.
    Outside(u8),
}

/// What became of a fix of GNSS.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum GnssUse {
    /// It was used.
    InUse,
    /// It fits, but a better source leads.
    InReserve,
    /// It contradicts a better source, or did and hasn't fitted since.
    Doubted,
    /// The vehicle's ranking leaves GNSS out.
    LeftOut,
}

/// How many GNSS receivers an [`OutsideStatus`] has room for.
pub const MOST_RECEIVERS: usize = 3;

/// How many entries an [`OutsideStatus`] has room for.
pub const MOST_AIDS: usize = 6;

/// How one kind of message from one source is getting on.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct OutsideAid {
    /// The number of the source.
    pub source: u8,
    /// What it measures.
    pub aid: Aid,
    /// Whether the last message was only compared with what the vehicle knows, because a better source leads or this one is
    /// doubted.
    pub is_in_reserve: bool,
    /// When the vehicle has used a message of it last. `None` if it never has.
    pub used_at_us: Option<u64>,
    /// Why the source isn't of use at the moment. `None` if it is.
    pub trouble: Option<OutsideTrouble>,
    /// Since when it has been of use without a break, or of none.
    pub since_us: u64,
}

/// What a source measures.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Aid {
    /// Where the vehicle is.
    Position,
    /// How fast it moves.
    Velocity,
}

/// Why a source isn't of use at the moment.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum OutsideTrouble {
    /// Nothing comes any more.
    Silent,
    /// The last message was measured in the future. The clocks don't fit.
    FromTheFuture,
    /// The last message came too late.
    TooOld,
    /// The last message was no newer than the one before.
    OutOfOrder,
    /// The last message can't be true.
    Refused,
    /// The last message didn't fit what the vehicle knows.
    Rejected,
    /// The estimator hasn't used the last message, for another reason.
    Unused,
    /// The vehicle's ranking leaves this source out.
    LeftOut,
    /// The source moves in another way than the vehicle's IMU has measured.
    ContradictsImu,
}
