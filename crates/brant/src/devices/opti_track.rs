//! Motion capture of OptiTrack.

use num_traits::ToPrimitive;
use rand_chacha::ChaCha12Rng;
use rand_core::SeedableRng;
use rand_distr::{Distribution, StandardNormal};
use strapdown::nalgebra::{Matrix3, Rotation3, UnitQuaternion, Vector3};
use strapdown::uom::si::angle::radian;
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length::meter;
use strapdown::{Body, Ltp, Micros, Position, Rot, Vec3};
use strapdown_physics::Seed;

use crate::devices::Sent;

/// The numbers of the messages.
const CONNECT: u16 = 0;
const SERVER_INFO: u16 = 1;
const FRAME: u16 = 7;
const KEEP_ALIVE: u16 = 10;

/// How many times a second Motive's clock ticks, as on most computers with Windows.
const TICKS_PER_SECOND: u64 = 10_000_000;
/// The computer has been on for this long when the simulation begins, in ticks.
const BEFORE: u64 = 3_456_789_012_345;
/// It sends to a computer that has shown itself in this time.
const LISTENS_FOR: u64 = 1_000_000;
/// Where the version that somebody asks for is in a request.
const VERSION_ASKED_FOR: usize = 4 + 265;

/// A thing that is always in the hall, so that the driver has to find the right one.
const OTHER_BODY: i32 = 99;

/// Its number among the streams of random numbers of one seed.
const CAMERA_STREAM: u64 = 300;

/// Which axis Motive lets point up. Its axes are right-handed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum UpAxis {
    /// The y-axis.
    Y,
    /// The z-axis.
    Z,
}

/// How a simulated Motive is set.
#[derive(Clone, Copy, Debug)]
pub struct OptiTrackConfig {
    /// The number of the rigid body.
    pub rigid_body: i32,
    /// Which axis points up.
    pub up: UpAxis,
    /// Where the x-axis points, from north towards east.
    pub x_axis: Angle,
    /// The version of the protocol, major and minor. It writes 3.0 to 4.1, and later ones as if they were 4.1 with something new.
    pub version: (u8, u8),
    /// The group to which it sends, or `None` if it sends only to whoever asks.
    pub group: Option<[u8; 4]>,
    /// The time from the exposure of the cameras until the frame is sent.
    pub latency: Micros,
    /// The standard deviation of the noise along each axis.
    pub noise: Length,
    /// The same about each axis.
    pub turn_noise: Angle,
}

/// Where a vehicle is and how it is turned.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Truth {
    /// From the origin of the hall: north, east and down.
    pub place: Vec3<Ltp, Position>,
    /// From the axes of the vehicle to north, east and down.
    pub attitude: Rot<Body, Ltp>,
}

/// OptiTrack's Motive, which sends where a rigid body is.
///
/// The rigid body was made while the vehicle stood level and pointed along the x-axis.
///
/// OptiTrack doesn't publish what the bytes are. This follows the table in the open crate `natnet`, whose author has compared the
/// parts that count here with a real Motive.
#[derive(Clone, Debug)]
pub struct OptiTrack {
    config: OptiTrackConfig,
    frames: i32,
    /// When somebody has shown that they listen, and which version they get.
    listener: Option<(Micros, (u8, u8))>,
    random: ChaCha12Rng,
}

impl OptiTrack {
    /// It has just been started.
    pub fn new(config: OptiTrackConfig, seed: Seed) -> Self {
        let mut random = ChaCha12Rng::seed_from_u64(seed.run);
        random.set_stream(u64::from(seed.vehicle.0) << 32 | CAMERA_STREAM);
        Self {
            config,
            frames: 0,
            listener: None,
            random,
        }
    }

    /// Takes a datagram at its command port, and gives the answer if there is one.
    pub fn receive(&mut self, datagram: &[u8], now: Micros) -> Option<Vec<u8>> {
        let kind = u16::from_le_bytes(datagram.first_chunk().copied()?);
        let listens_already = self.listener.filter(|_| kind == KEEP_ALIVE);
        if let Some((_, version)) = listens_already {
            self.listener = Some((now, version));
        }
        if kind != CONNECT {
            return None;
        }
        // Only a stream for one computer can be changed for it. Zero asks for nothing.
        let asked = datagram.get(VERSION_ASKED_FOR..).and_then(<[u8]>::first_chunk::<4>);
        let version = match asked {
            Some([major, minor, ..]) if *major > 0 && self.config.group.is_none() => (*major, *minor),
            _ => self.config.version,
        };
        self.listener = Some((now, version));
        Some(self.server_info())
    }

    /// Sees the vehicle, or not enough of its markers, and gives the frame that it sends, unless nobody listens.
    ///
    /// `at` in what it gives is when the frame leaves.
    pub fn see(&mut self, now: Micros, truth: Option<&Truth>) -> Option<Sent> {
        self.frames = self.frames.wrapping_add(1);
        let is_heard = |(heard_at, _): &(Micros, _)| now.since(*heard_at).is_some_and(|passed| passed.0 < LISTENS_FOR);
        let version = match self.config.group {
            Some(_) => self.config.version,
            None => self.listener.filter(is_heard)?.1,
        };
        let sent_at = Micros(now.0.checked_add(self.config.latency.0)?);
        let body = self.rigid_body(truth);
        let mut frame = Frame::new(version);
        frame.number(self.frames);
        // The markers of all rigid bodies: a name, how many, and where they are.
        frame.section(&[[b"Robot\0".as_slice(), &1_i32.to_le_bytes(), &[0; 12]].concat()]);
        frame.section(&[vec![0; 12], vec![0; 12]]);
        let other = rigid_body(OTHER_BODY, [9.0; 3], [0.0, 0.0, 0.0, 1.0], true);
        frame.section(&[other, body]);
        // Skeletons and, from 4.1 on, other things.
        frame.section(&[]);
        if frame.has_sizes() {
            frame.section(&[]);
        }
        // A marker with its number, place, size, flags and error.
        frame.section(&[vec![0; 26], vec![0; 26], vec![0; 26]]);
        // Force plates and other devices.
        frame.section(&[]);
        frame.section(&[]);
        frame.end(now, sent_at)?;
        Some(Sent {
            at: sent_at,
            bytes: message(FRAME, &frame.bytes)?,
        })
    }

    /// The columns are Motive's axes, seen along those of something whose first axis is ahead, second to the right and third down,
    /// and that is turned from Motive's x-axis by `ahead`, to the left as seen from above.
    fn axes(&self, ahead: f64) -> Matrix3<f64> {
        let (sin, cos) = ahead.sin_cos();
        let x = Vector3::new(cos, sin, 0.0);
        let up = Vector3::new(0.0, 0.0, -1.0);
        match self.config.up {
            UpAxis::Y => Matrix3::from_columns(&[x, up, x.cross(&up)]),
            UpAxis::Z => Matrix3::from_columns(&[x, up.cross(&x), up]),
        }
    }

    /// The bytes of the vehicle. What isn't seen keeps a place of zero, and a flag says so.
    fn rigid_body(&mut self, truth: Option<&Truth>) -> Vec<u8> {
        let Some(truth) = truth else {
            return rigid_body(self.config.rigid_body, [0.0; 3], [0.0, 0.0, 0.0, 1.0], false);
        };
        let hall = self.axes(self.config.x_axis.get::<radian>());
        let vehicle = self.axes(0.0);
        let turned = hall.transpose() * truth.attitude.raw().to_rotation_matrix().into_inner() * vehicle;
        let turned = UnitQuaternion::from_rotation_matrix(&Rotation3::from_matrix_unchecked(turned));
        let place = hall.transpose() * truth.place.get::<meter>() + self.noise(self.config.noise.get::<meter>());
        let noise = self.noise(self.config.turn_noise.get::<radian>());
        let turned = turned * UnitQuaternion::from_scaled_axis(noise);
        let turned = [turned.i, turned.j, turned.k, turned.w];
        rigid_body(self.config.rigid_body, place.into(), turned, true)
    }

    fn noise(&mut self, deviation: f64) -> Vector3<f64> {
        Vector3::from_fn(|_, _| {
            let normal: f64 = StandardNormal.sample(&mut self.random);
            normal * deviation
        })
    }

    /// Its name in 256 bytes, its version, that of the protocol, its clock, and where it sends the frames.
    fn server_info(&self) -> Vec<u8> {
        let mut name = b"Motive".to_vec();
        name.resize(256, 0);
        let (major, minor) = self.config.version;
        let body = [
            name.as_slice(),
            &[3, 1, 2, 1],
            &[major, minor, 0, 0],
            &TICKS_PER_SECOND.to_le_bytes(),
            &1511_u16.to_le_bytes(),
            &[u8::from(self.config.group.is_some())],
            &self.config.group.unwrap_or([239, 255, 42, 99]),
        ];
        // It has 279 bytes, so its length always fits.
        message(SERVER_INFO, &body.concat()).unwrap_or_default()
    }
}

/// The number of a rigid body, its place, how it is turned with the real part last, the error of its markers, and whether it is seen.
fn rigid_body(number: i32, place: [f64; 3], turned: [f64; 4], is_seen: bool) -> Vec<u8> {
    let marker_error = 2e-4;
    let numbers = place.into_iter().chain(turned).chain([marker_error]);
    let numbers = numbers.flat_map(|number| number.to_f32().unwrap_or(f32::NAN).to_le_bytes());
    let bytes = number.to_le_bytes().into_iter().chain(numbers);
    bytes.chain(u16::from(is_seen).to_le_bytes()).collect()
}

/// A message with its number and its length in front.
fn message(kind: u16, body: &[u8]) -> Option<Vec<u8>> {
    let length = u16::try_from(body.len()).ok()?;
    Some([&kind.to_le_bytes(), &length.to_le_bytes(), body].concat())
}

/// The ticks of Motive's clock at a time of the simulation.
fn ticks(time: Micros) -> Option<u64> {
    let ticks_per_micro = TICKS_PER_SECOND.checked_div(1_000_000)?;
    time.0.checked_mul(ticks_per_micro)?.checked_add(BEFORE)
}

/// The body of a frame that is being written.
struct Frame {
    version: (u8, u8),
    bytes: Vec<u8>,
}

impl Frame {
    const fn new(version: (u8, u8)) -> Self {
        Self {
            version,
            bytes: Vec::new(),
        }
    }

    /// From 4.1 on, each part says how long it is.
    fn has_sizes(&self) -> bool {
        self.version >= (4, 1)
    }

    fn number(&mut self, number: i32) {
        self.bytes.extend(number.to_le_bytes());
    }

    /// How many there are, how long they are together, and then all of them.
    fn section(&mut self, entries: &[Vec<u8>]) {
        // There are only a few of them.
        self.number(entries.len().to_i32().unwrap_or(i32::MAX));
        let entries = entries.concat();
        if self.has_sizes() {
            self.number(entries.len().to_i32().unwrap_or(i32::MAX));
        }
        self.bytes.extend(entries);
    }

    /// The times, and what else comes last.
    fn end(&mut self, exposed_at: Micros, sent_at: Micros) -> Option<()> {
        let (exposed, sent) = (ticks(exposed_at)?, ticks(sent_at)?);
        // The film's time code, which is off.
        self.bytes.extend([0; 8]);
        self.bytes.extend(exposed_at.as_seconds().to_le_bytes());
        // The cameras' data come halfway in between.
        let received = exposed.midpoint(sent);
        self.bytes
            .extend([exposed, received, sent].into_iter().flat_map(u64::to_le_bytes));
        if self.has_sizes() {
            // The time of a clock that all devices share, which is off.
            self.bytes.extend([0; 8]);
        }
        // Flags, and the end.
        self.bytes.extend([0; 2 + 4]);
        if self.version > (4, 1) {
            // Whatever a later version may bring.
            self.bytes.extend([0xAA; 12]);
        }
        Some(())
    }
}
