//! GNSS receivers of u-blox, from the ninth generation on, such as the M9, the M10 and the ZED-F9P.
//!
//! The [`ublox`](https://docs.rs/ublox) crate reads and writes the bytes. This driver asks the receiver for the one message
//! that has all of a fix, `UBX-NAV-PVT`, and turns it into a [`GnssFix`] with its uncertainty and the time when it was measured.
//!
//! A receiver keeps the settings only until it loses its power. So ask [`UBlox::needs_set_up`] now and then, also after the
//! first time.

use core::fmt;
use core::ops::DerefMut;

use num_traits::ToPrimitive;
use strapdown::uom::si::angle::degree;
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length::meter;
use strapdown::uom::si::velocity::meter_per_second;
use strapdown::{
    Covariance, FixVelocity, Geodetic, GnssFix, LatitudeLongitude, Micros, SensorEvent, SensorSample, Vec3,
};
use ublox::cfg_val::CfgVal;
use ublox::nav_pvt::common::NavPvtFlags;
use ublox::nav_pvt::proto27::NavPvtRef;
use ublox::packets::cfg_val::{CfgLayerSet, CfgValSet, CfgValSetBuilder};
use ublox::proto27::{PacketRef, Proto27};
use ublox::{FixedBuffer, GnssFixType, Parser, ParserBuilder, UbxPacket};

use crate::{DeviceClock, Link, LinkState};

/// Bytes of the message with a fix: 92, and 8 around them.
const LENGTH: u64 = 100;

/// The longest message that can be read. It is a little longer than a fix, so that a broken length doesn't cost many.
const BUFFER: usize = 128;

/// Milliseconds in a week, after which the count of the receiver begins anew.
const WEEK: u32 = 604_800_000;

/// How long to wait for an answer before the receiver is asked again.
const ANSWER_WITHIN: Micros = Micros(1_000_000);

/// No receiver knows its place better than this. It keeps a deviation of zero out of the navigation.
const SMALLEST_DEVIATION: f64 = 1e-3;

/// Through which of its ports a receiver is connected.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Port {
    /// Its first serial port, with this many bits per second. The driver doesn't change that number.
    Serial {
        /// What the receiver is set to: 38400 for a new ZED-F9P or M9.
        baud_rate: u32,
    },
    /// Its own USB port.
    Usb,
}

/// What a driver has to know about a receiver.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// How it is connected.
    pub port: Port,
    /// The time from one fix to the next, in whole milliseconds.
    pub interval: Micros,
    /// How long the receiver calculates: the time from the moment of a fix to the first byte of its message, when it is fastest.
    ///
    /// The bytes don't show it, and u-blox gives no number that holds for all settings. An error in it puts the vehicle a little
    /// ahead or behind: 50 ms are 0.5 m at 10 m/s.
    pub latency: Micros,
}

/// How good the receiver says that a fix is.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum FixQuality {
    /// It doesn't know its place.
    None,
    /// An ordinary fix.
    Standard,
    /// With the phase of the carrier, whose whole waves aren't settled: a few decimetres.
    Float,
    /// With the phase of the carrier: a few centimetres.
    Fixed,
}

/// One message of the receiver.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Report {
    /// The moment that the fix is of.
    pub measured_at: Micros,
    /// When the message came.
    pub arrived_at: Micros,
    /// How good the fix is.
    pub quality: FixQuality,
    /// How many satellites it is from.
    pub satellites: u8,
    /// The fix, unless its quality is `None`.
    ///
    /// The receiver gives one deviation for the horizontal position, one for the height and one for the speed. The first is taken
    /// to be of the distance, so along north and along east it is smaller by the square root of two. That of the speed is taken
    /// for each axis.
    ///
    /// A receiver that sees too few satellites only knows where it is on the ground. The fix then says that it
    /// [has no height](GnssFix::has_height).
    pub fix: Option<GnssFix>,
}

impl Report {
    /// The fix as an estimator takes it.
    pub fn event(&self) -> Option<SensorEvent> {
        Some(SensorEvent {
            measured_at: self.measured_at,
            available_at: self.arrived_at,
            sample: SensorSample::Gnss(self.fix?),
        })
    }
}

/// What the receiver said to its settings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SetUp {
    /// It hasn't been asked, or hasn't answered.
    Open,
    /// It took them.
    Accepted,
    /// It didn't. It may be too old: they are for the ninth generation and later.
    Refused,
}

/// Reads what a receiver of u-blox sends, and writes its settings.
///
/// # Examples
///
/// ```
/// use brant_drivers::u_blox::{Config, Port, SetUp, UBlox};
/// use strapdown::Micros;
///
/// let mut receiver = UBlox::new(Config {
///     port: Port::Usb,
///     interval: Micros(200_000),
///     latency: Micros(50_000),
/// });
/// let mut to_send = Vec::new();
/// assert!(receiver.needs_set_up(Micros(0)));
/// receiver.set_up(Micros(0), &mut to_send);
/// // Send these bytes to it. It answers:
/// for byte in [0xB5, 0x62, 0x05, 0x01, 0x02, 0x00, 0x06, 0x8A, 0x98, 0xC1] {
///     receiver.receive(byte, Micros(30_000));
/// }
/// assert_eq!(receiver.set_up_state(), SetUp::Accepted);
/// ```
pub struct UBlox {
    config: Config,
    parser: Parser<FixedBuffer<BUFFER>, Proto27>,
    clock: DeviceClock,
    link: Link,
    asked_at: Option<Micros>,
    set_up: SetUp,
    broken_messages: u32,
}

impl fmt::Debug for UBlox {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter
            .debug_struct("UBlox")
            .field("config", &self.config)
            .field("link", &self.link)
            .field("set_up", &self.set_up)
            .field("broken_messages", &self.broken_messages)
            .finish_non_exhaustive()
    }
}

impl UBlox {
    /// Nothing has come so far.
    pub fn new(config: Config) -> Self {
        // Three fixes may be missing, and at least as long as the receiver may take to answer.
        let patience = config.interval.0.saturating_mul(3).max(ANSWER_WITHIN.0);
        Self {
            config,
            parser: ParserBuilder::new().with_protocol::<Proto27>().with_fixed_buffer(),
            clock: DeviceClock::new(Micros(1_000), WEEK),
            link: Link::new(Micros(patience)),
            asked_at: None,
            set_up: SetUp::Open,
            broken_messages: 0,
        }
    }

    /// Whether to send the settings now: before the first fix, and when the receiver has forgotten them. It is asked once a
    /// second at most.
    pub fn needs_set_up(&self, now: Micros) -> bool {
        let is_waiting = self
            .asked_at
            .is_some_and(|asked_at| now.since(asked_at).is_none_or(|passed| passed < ANSWER_WITHIN));
        let is_fine = self.set_up == SetUp::Accepted && self.link.state(now) == LinkState::Working;
        !is_waiting && !is_fine
    }

    /// Adds the bytes to `to_send` that tell the receiver what to send and how often. They have at most 64 bytes, and
    /// `to_send` can be a `Vec`.
    pub fn set_up(&mut self, now: Micros, to_send: &mut (impl Extend<u8> + DerefMut<Target = [u8]>)) {
        self.asked_at = Some(now);
        self.set_up = SetUp::Open;
        let milliseconds = self.config.interval.0.checked_div(1_000).unwrap_or(0);
        let milliseconds = milliseconds.to_u16().unwrap_or(u16::MAX);
        let (interval, each) = (CfgVal::RateMeas(milliseconds), CfgVal::RateNav(1));
        let settings = match self.config.port {
            Port::Serial { .. } => [
                interval,
                each,
                CfgVal::Uart1OutProtUbx(true),
                CfgVal::Uart1OutProtNmea(false),
                CfgVal::MsgOutUbxNavPvtUart1(1),
            ],
            Port::Usb => [
                interval,
                each,
                CfgVal::UsbOutProtUbx(true),
                CfgVal::UsbOutProtNmea(false),
                CfgVal::MsgOutUbxNavPvtUsb(1),
            ],
        };
        let message = CfgValSetBuilder {
            version: 0,
            // Only until it loses its power: a driver shouldn't wear out its memory, nor leave a changed receiver behind.
            layers: CfgLayerSet::RAM,
            reserved1: 0,
            cfg_data: &settings,
        };
        message.extend_to(to_send);
    }

    /// What the receiver said to its settings.
    pub const fn set_up_state(&self) -> SetUp {
        self.set_up
    }

    /// Takes the next byte, and gives the report that it completes.
    pub fn receive(&mut self, byte: u8, arrived_at: Micros) -> Option<Report> {
        self.link.byte(arrived_at);
        let mut report = None;
        let bytes = [byte];
        let mut packets = self.parser.consume_ubx(&bytes);
        while let Some(packet) = packets.next() {
            let Ok(UbxPacket::Proto27(packet)) = packet else {
                self.broken_messages = self.broken_messages.saturating_add(1);
                continue;
            };
            // Only what was asked for is a good message: a receiver that forgot its settings may still send others.
            match packet {
                PacketRef::NavPvt(message) => {
                    self.link.message(arrived_at);
                    let left_at = Micros(arrived_at.0.saturating_sub(self.config.delay().0));
                    let measured_at = self.clock.measured_at(message.itow(), left_at);
                    report = Some(read(&message, measured_at, arrived_at));
                }
                PacketRef::AckAck(answer) if answer.is_ack_for::<CfgValSet>() => {
                    self.link.message(arrived_at);
                    self.set_up = SetUp::Accepted;
                }
                PacketRef::AckNak(answer) if answer.is_nak_for::<CfgValSet>() => self.set_up = SetUp::Refused,
                _ => {}
            }
        }
        report
    }

    /// Whether the receiver works. One that sends other messages than asked for is garbled to this driver.
    pub fn state(&self, now: Micros) -> LinkState {
        self.link.state(now)
    }

    /// How many messages were broken or too long.
    pub const fn broken_messages(&self) -> u32 {
        self.broken_messages
    }
}

impl Config {
    /// The shortest time from the moment of a fix to the last byte of its message.
    fn delay(&self) -> Micros {
        let on_the_line = match self.port {
            // Ten bits for each byte.
            Port::Serial { baud_rate } => LENGTH.saturating_mul(10_000_000).checked_div(u64::from(baud_rate)),
            Port::Usb => None,
        };
        Micros(self.latency.0.saturating_add(on_the_line.unwrap_or(0)))
    }
}

fn read(message: &NavPvtRef<'_>, measured_at: Micros, arrived_at: Micros) -> Report {
    let quality = quality(message);
    let fix = (quality > FixQuality::None).then(|| fix(message)).flatten();
    Report {
        measured_at,
        arrived_at,
        quality: if fix.is_some() { quality } else { FixQuality::None },
        satellites: message.num_satellites(),
        fix,
    }
}

fn quality(message: &NavPvtRef<'_>) -> FixQuality {
    let flags = message.flags();
    let has_place = matches!(
        message.fix_type(),
        GnssFixType::Fix2D | GnssFixType::Fix3D | GnssFixType::GPSPlusDeadReckoning
    );
    if !has_place || !flags.contains(NavPvtFlags::GPS_FIX_OK) || message.flags3().invalid_llh() {
        FixQuality::None
    } else if flags.contains(NavPvtFlags::CARR_SOLN_FIXED) {
        FixQuality::Fixed
    } else if flags.contains(NavPvtFlags::CARR_SOLN_FLOAT) {
        FixQuality::Float
    } else {
        FixQuality::Standard
    }
}

/// The fix, or `None` if there is no such place.
fn fix(message: &NavPvtRef<'_>) -> Option<GnssFix> {
    let place = LatitudeLongitude {
        latitude: Angle::new::<degree>(message.latitude()),
        longitude: Angle::new::<degree>(message.longitude()),
    };
    let place = Geodetic::new(place, Length::new::<meter>(message.height_above_ellipsoid())).ok()?;
    let horizontal = (message.horizontal_accuracy() * core::f64::consts::FRAC_1_SQRT_2).max(SMALLEST_DEVIATION);
    let vertical = message.vertical_accuracy().max(SMALLEST_DEVIATION);
    let speed = message.speed_accuracy().max(SMALLEST_DEVIATION);
    let velocity =
        Vec3::north_east_down::<meter_per_second>(message.vel_north(), message.vel_east(), message.vel_down());
    Some(GnssFix {
        position: place.to_ecef(),
        position_covariance: Covariance::from_standard_deviations::<meter>([horizontal, horizontal, vertical]),
        has_height: message.fix_type() != GnssFixType::Fix2D,
        velocity: FixVelocity::Full {
            velocity: place.ned_to_ecef() * velocity,
            covariance: Covariance::from_standard_deviations::<meter_per_second>([speed; 3]),
        },
    })
}
