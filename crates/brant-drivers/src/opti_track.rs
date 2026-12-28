//! Motion capture of OptiTrack: where a vehicle is in a hall, from the cameras on its walls.
//!
//! OptiTrack's program Motive sends what the cameras see over the network, in the protocol NatNet. The crate
//! [`natnet`](https://docs.rs/natnet) reads the bytes. This driver turns the pose of one rigid body into a [`PositionFix`] and a
//! [`HeadingFix`], as an estimator takes them, with the time when the cameras saw it.
//!
//! # The axes
//!
//! Motive doesn't know where north is, nor which way your vehicle points. Two things are up to you:
//!
//! 1. **The hall.** [`Hall`] says where the origin of Motive's axes is on the Earth, if [anywhere](Hall::local), where its x-axis
//!    points, and which axis is up.
//! 2. **The vehicle.** When you make the rigid body in Motive, let the vehicle stand level and point along Motive's x-axis. Motive
//!    takes the pose of that moment for "not turned".
//!
//! A mistake in either makes a vehicle fly away. So check them before the first flight: carry the vehicle through the hall and
//! watch [`Pose::place`] and [`Pose::attitude`].
//!
//! # The time
//!
//! Each frame has the time when the cameras were exposed and the time when it was sent, by the clock of Motive's computer. Between
//! those are some milliseconds, and the driver allows for them. What the network adds shows only as far as it changes: the
//! smallest delay of the last seconds is taken for none. In a wired network, that is well below a millisecond.
//!
//! Cameras that aren't connected by Ethernet don't say when they were exposed. Then the time is that when Motive got their data.

mod connection;
mod hall;

use std::vec::Vec;

use natnet::command::{ConnectOptions, connect_request, connect_request_with, keepalive_datagram};
use natnet::{Decoder, FrameTiming, Message, ServerInfo, Version};
use num_traits::ToPrimitive;
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length::meter;
use strapdown::{
    Body, Covariance, HeadingFix, Ltp, Micros, Position, PositionFix, Rot, SensorEvent, SensorSample, SourceId, Vec3,
};

pub use connection::Connection;
pub use hall::{Hall, Up};

use crate::{DeviceClock, Link, LinkState};

/// How long Motive may be silent before it is asked again. It sends at least 20 frames a second.
const PATIENCE: Micros = Micros(500_000);

/// How long to wait for an answer before the next request.
const ANSWER_WITHIN: Micros = Micros(1_000_000);

/// A frame whose number is lower than that of the last one by less than this was overtaken on the way. By more, Motive counts anew.
const MOST_OVERTAKEN: i32 = 100;

/// How often Motive has to hear that somebody still listens, if it sends to one computer only.
const KEEP_ALIVE: Micros = Micros(250_000);

/// The newest form of the messages that can be read.
const NEWEST: Version = Version::V4_1;

/// What a driver has to know about the vehicle and the hall.
#[derive(Clone, Copy, Debug)]
pub struct Config {
    /// The number of the rigid body: its *Streaming ID* in Motive.
    pub rigid_body: i32,
    /// The name of this source for the estimator.
    pub source: SourceId,
    /// How Motive's axes lie in the hall.
    pub hall: Hall,
    /// From the point that the estimator describes, usually the IMU, to the pivot point of the rigid body.
    pub lever_arm: Vec3<Body, Position>,
    /// The standard deviation of a position along each axis. Put in what stays wrong all the time, such as a pivot point that
    /// isn't quite where you say. If Motive itself says that the markers fit worse than this, that counts instead.
    pub position_sigma: Length,
    /// The standard deviation of a heading. The error of a vehicle that wasn't put quite straight belongs in here.
    pub heading_sigma: Angle,
}

/// Where the vehicle is and how it is turned.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose {
    /// From the origin of the hall to the pivot point: north, east and down.
    pub place: Vec3<Ltp, Position>,
    /// How the vehicle is turned: from its own axes to north, east and down.
    pub attitude: Rot<Body, Ltp>,
    /// How far the markers are from where they should be, on average, as Motive says it.
    pub marker_error: Length,
    /// The place as an estimator takes it: on the Earth, or in a [local frame](Hall::local).
    pub position: PositionFix,
    /// Where the vehicle points, as an estimator takes it. `None` while it points nearly straight up or down.
    pub heading: Option<HeadingFix>,
}

/// Why a frame has no pose of the vehicle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NoPose {
    /// The cameras don't see enough of its markers.
    NotSeen,
    /// Motive sends no rigid body with this number.
    NotSent,
    /// It isn't a pose: a number is missing.
    Broken,
}

/// One frame of the cameras.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Report {
    /// When the cameras were exposed.
    pub measured_at: Micros,
    /// When the frame came.
    pub arrived_at: Micros,
    /// The pose of the vehicle, or why there is none.
    pub pose: Result<Pose, NoPose>,
}

impl Report {
    /// The position and the heading as an estimator takes them.
    pub fn events(&self) -> impl Iterator<Item = SensorEvent> + use<> {
        let pose = self.pose.ok();
        let position = pose.map(|pose| SensorSample::Position(pose.position));
        let heading = pose.and_then(|pose| pose.heading).map(SensorSample::Heading);
        let (measured_at, available_at) = (self.measured_at, self.arrived_at);
        [position, heading]
            .into_iter()
            .flatten()
            .map(move |sample| SensorEvent {
                measured_at,
                available_at,
                sample,
            })
    }
}

/// What Motive has said of itself.
#[derive(Clone, Copy, Debug)]
struct Server {
    decoder: Decoder,
    ticks_per_second: u64,
    /// Where it sends the frames: to everyone in this group, or only to whoever asked.
    group: Option<Group>,
}

/// Where Motive sends its frames if it sends them to everyone.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Group {
    /// The address of the group.
    pub address: [u8; 4],
    /// The port.
    pub port: u16,
}

/// Reads what Motive sends, and asks it to send.
///
/// It opens no socket. [`Connection`] does, and is what most programs need. This takes the datagrams from wherever they come,
/// such as a recording.
#[derive(Clone, Debug)]
pub struct OptiTrack {
    config: Config,
    clock: DeviceClock,
    link: Link,
    /// The number of the last frame, and when it came.
    last_frame: Option<(i32, Micros)>,
    server: Option<Server>,
    asked_at: Option<Micros>,
    /// When Motive heard last that somebody still listens.
    shown_at: Option<Micros>,
    /// The version that it sends by itself, if that can't be read.
    too_new: Option<Version>,
    broken_datagrams: u32,
}

impl OptiTrack {
    /// Nothing has come so far.
    pub fn new(config: Config) -> Self {
        Self {
            config,
            clock: DeviceClock::new(Micros(1), u32::MAX),
            link: Link::new(PATIENCE),
            last_frame: None,
            server: None,
            asked_at: None,
            shown_at: None,
            too_new: None,
            broken_datagrams: 0,
        }
    }

    /// What to send to Motive's command port now, if anything. Ask often: it says so only when it is time.
    ///
    /// Until Motive answers and when it falls silent, that is a request once a second. Later it only shows that somebody still
    /// listens.
    pub fn to_send(&mut self, now: Micros) -> Option<Vec<u8>> {
        let is_early = |last: Option<Micros>, pause: Micros| {
            last.is_some_and(|last| now.since(last).is_none_or(|passed| passed < pause))
        };
        if self.server.is_some() && self.link.state(now) == LinkState::Working {
            if self.group().is_some() || is_early(self.shown_at, KEEP_ALIVE) {
                return None;
            }
            self.shown_at = Some(now);
            return Some(keepalive_datagram().to_vec());
        }
        if is_early(self.asked_at, ANSWER_WITHIN) {
            return None;
        }
        self.asked_at = Some(now);
        let request = match self.too_new {
            Some(_) => connect_request_with(ConnectOptions::requesting(NEWEST)),
            None => connect_request(),
        };
        Some(request.ok()?.as_bytes().to_vec())
    }

    /// Takes a datagram from either port, and gives the report if it is a frame. One that comes twice, or after a newer one, gives
    /// none.
    pub fn receive(&mut self, datagram: &[u8], arrived_at: Micros) -> Option<Report> {
        self.link.byte(arrived_at);
        // Motive's answer to a request reads the same in each version.
        let decoder = self.server.map(|server| server.decoder);
        let decoder = decoder.or_else(|| Decoder::new(NEWEST).ok())?;
        let Ok(message) = decoder.parse(datagram) else {
            // Frames before the answer may be of another version.
            if self.server.is_some() {
                self.broken_datagrams = self.broken_datagrams.saturating_add(1);
            }
            return None;
        };
        match message.into_message() {
            Message::ServerInfo(info) => {
                self.meet(&info);
                None
            }
            Message::FrameOfData(frame) => {
                if self.is_overtaken(frame.frame_number, arrived_at) {
                    return None;
                }
                self.last_frame = Some((frame.frame_number, arrived_at));
                let measured_at = self.exposed_at(&frame.timing, arrived_at)?;
                self.link.message(arrived_at);
                let mut bodies = frame.rigid_bodies.iter();
                let body = bodies.find(|body| body.id == self.config.rigid_body);
                let pose = body.map_or(Err(NoPose::NotSent), |body| self.config.pose(body));
                Some(Report {
                    measured_at,
                    arrived_at,
                    pose,
                })
            }
            _ => None,
        }
    }

    /// The group in which Motive sends its frames, once it has said so. `None` if it sends them to whoever asked, back to the
    /// socket that the request came from.
    pub fn group(&self) -> Option<Group> {
        self.server?.group
    }

    /// Whether Motive is sending frames. After it started anew, this is working again within about a second.
    pub fn state(&self, now: Micros) -> LinkState {
        self.link.state(now)
    }

    /// Motive's version of the protocol, major and minor, if this driver can't read it.
    ///
    /// Motive is then asked for an older one, and gives that only if it sends to one computer. So choose *Unicast* in its
    /// settings.
    pub fn too_new(&self) -> Option<(u8, u8)> {
        let version = self.too_new.filter(|_| self.server.is_none())?;
        Some((version.major, version.minor))
    }

    /// How many datagrams made no sense.
    pub const fn broken_datagrams(&self) -> u32 {
        self.broken_datagrams
    }

    /// Whether a newer frame than this one has come already, or the same.
    fn is_overtaken(&self, number: i32, arrived_at: Micros) -> bool {
        self.last_frame.is_some_and(|(last, came_at)| {
            let is_recent = arrived_at.since(came_at).is_none_or(|passed| passed < PATIENCE);
            is_recent && (0..MOST_OVERTAKEN).contains(&last.saturating_sub(number))
        })
    }

    /// Notes what Motive says of itself.
    fn meet(&mut self, info: &ServerInfo) {
        let network = info.connection;
        let group = network.multicast.then_some(Group {
            address: network.multicast_group,
            port: network.data_port,
        });
        // It was asked for the older version, and those who send to everyone don't change theirs.
        let is_changed = self.too_new.is_some() && group.is_none();
        let version = if is_changed { NEWEST } else { info.protocol_version };
        self.server = Decoder::new(version).ok().map(|decoder| Server {
            decoder,
            ticks_per_second: info.high_res_clock_frequency,
            group,
        });
        if self.server.is_none() {
            self.too_new = Some(version);
        }
    }

    /// When the cameras were exposed, on the clock of this computer.
    fn exposed_at(&mut self, timing: &FrameTiming, arrived_at: Micros) -> Option<Micros> {
        let ticks_per_second = u128::from(self.server?.ticks_per_second);
        let micros = |ticks: u64| {
            let micros = u128::from(ticks).saturating_mul(1_000_000);
            micros.checked_div(ticks_per_second)?.to_u64()
        };
        let exposed = match timing.camera_mid_exposure {
            0 => timing.camera_data_received,
            exposed => exposed,
        };
        let (exposed, sent) = (micros(exposed)?, micros(timing.transmit)?);
        let left_at = Micros(arrived_at.0.checked_sub(sent.checked_sub(exposed)?)?);
        // The clock takes no larger numbers. It begins anew after more than an hour.
        let count = exposed.checked_rem(u64::from(u32::MAX))?.to_u32()?;
        Some(self.clock.measured_at(count, left_at))
    }
}

impl Config {
    /// The pose of the vehicle, from that of the rigid body along Motive's axes.
    fn pose(&self, body: &natnet::RigidBody) -> Result<Pose, NoPose> {
        if !body.tracking_valid() {
            return Err(NoPose::NotSeen);
        }
        let marker_error = f64::from(body.mean_marker_error);
        if !marker_error.is_finite() {
            return Err(NoPose::Broken);
        }
        let place = self.hall.place(body.position).ok_or(NoPose::Broken)?;
        let attitude = self.hall.attitude(body.orientation).ok_or(NoPose::Broken)?;
        let deviation = self.position_sigma.get::<meter>().max(marker_error);
        let heading = hall::heading(attitude).map(|heading| HeadingFix {
            source: self.source,
            heading,
            sigma: self.heading_sigma,
        });
        Ok(Pose {
            place,
            attitude,
            marker_error: Length::new::<meter>(marker_error),
            position: PositionFix {
                source: self.source,
                position: self.hall.for_estimator(&place),
                covariance: Covariance::from_standard_deviations::<meter>([deviation; 3]),
                lever_arm: self.lever_arm,
                is_reference: false,
            },
            heading,
        })
    }
}
