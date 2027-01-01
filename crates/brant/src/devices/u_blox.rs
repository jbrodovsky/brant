//! A GNSS receiver of u-blox.

use num_traits::ToPrimitive;
use strapdown::uom::si::angle::degree;
use strapdown::uom::si::length::meter;
use strapdown::{FixVelocity, Geodetic, GnssFix, Micros};

use crate::devices::Sent;

const SYNC: [u8; 2] = [0xB5, 0x62];
/// The class and the number of the message with settings.
const SET_VALUES: [u8; 2] = [0x06, 0x8A];

const INTERVAL_KEY: u32 = 0x3021_0001;
const EACH_KEY: u32 = 0x3021_0002;
const UBX_OUT_KEY: u32 = 0x1074_0001;
const NMEA_OUT_KEY: u32 = 0x1074_0002;
const FIX_OUT_KEY: u32 = 0x2091_0007;

/// The week began this long before the simulation, in milliseconds.
const WEEK_BEGAN: u64 = 100_000_000;
const WEEK: u64 = 604_800_000;

/// What a receiver can be told. These are the settings of a new one.
#[derive(Clone, Copy, Debug)]
struct Settings {
    interval: Micros,
    ubx: bool,
    nmea: bool,
    fixes: bool,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            interval: Micros(1_000_000),
            ubx: true,
            nmea: true,
            fixes: false,
        }
    }
}

/// A GNSS receiver of u-blox on its first serial port, such as a ZED-F9P.
///
/// A new one sends one NMEA sentence a second, which has no velocity and no uncertainty. After it was told to, it sends
/// `UBX-NAV-PVT`. It knows only the settings that this takes, and refuses all others.
#[derive(Clone, Debug)]
pub struct UBlox {
    baud_rate: u32,
    latency: Micros,
    settings: Settings,
    /// Commands that aren't complete.
    received: Vec<u8>,
    next_at: Micros,
}

impl UBlox {
    /// A new receiver that calculates for `latency` after each measurement.
    pub fn new(baud_rate: u32, latency: Micros) -> Self {
        Self {
            baud_rate,
            latency,
            settings: Settings::default(),
            received: Vec::new(),
            next_at: Micros(0),
        }
    }

    /// Takes its power away and gives it back: it forgets its settings.
    pub fn restart(&mut self) {
        self.settings = Settings::default();
        self.received.clear();
        self.next_at = Micros(0);
    }

    /// Takes commands, and gives the bytes with which it answers.
    pub fn receive(&mut self, bytes: &[u8]) -> Vec<u8> {
        self.received.extend(bytes);
        let mut answers = Vec::new();
        while let Some(command) = self.next_command() {
            // It has the same class for all answers. 1 is yes, and 0 is no.
            let is_good = command.starts_with(&SET_VALUES) && self.set(command.get(4..).unwrap_or_default());
            let about = command.get(..2).unwrap_or_default();
            answers.extend(message([0x05, u8::from(is_good)], about));
        }
        answers
    }

    /// Measures `fix`, or that there is none, and gives what it sends of it. That is nothing if the next one isn't due yet.
    pub fn measure(&mut self, now: Micros, fix: Option<&GnssFix>) -> Option<Sent> {
        if now < self.next_at {
            return None;
        }
        self.next_at = Micros(now.0.checked_add(self.settings.interval.0)?);
        let mut bytes = Vec::new();
        if self.settings.nmea {
            bytes.extend(sentence(fix));
        }
        if self.settings.ubx && self.settings.fixes {
            bytes.extend(message([0x01, 0x07], &position_velocity_time(now, fix)?));
        }
        let bits = u64::try_from(bytes.len()).ok()?.checked_mul(10)?;
        let on_the_line = bits.checked_mul(1_000_000)?.checked_div(u64::from(self.baud_rate))?;
        let at = now.0.checked_add(self.latency.0)?.checked_add(on_the_line)?;
        Some(Sent { at: Micros(at), bytes })
    }

    /// The class, the number, the length and the body of the next command whose checksum is right.
    fn next_command(&mut self) -> Option<Vec<u8>> {
        loop {
            let start = self.received.windows(2).position(|bytes| bytes == SYNC)?;
            self.received.drain(..start);
            let length = u16::from_le_bytes([*self.received.get(4)?, *self.received.get(5)?]);
            let end = usize::from(length).checked_add(6)?;
            let checksum_end = end.checked_add(2)?;
            let sent_checksum = self.received.get(end..checksum_end)?.to_vec();
            let command = self.received.get(2..end)?.to_vec();
            if sent_checksum == checksum(&command) {
                self.received.drain(..checksum_end);
                return Some(command);
            }
            self.received.drain(..2);
        }
    }

    /// Sets all values of a command, or none if it doesn't know one of them.
    fn set(&mut self, body: &[u8]) -> bool {
        let mut settings = self.settings;
        let mut rest = body.get(4..).unwrap_or_default();
        while let Some((key, after)) = rest.split_first_chunk::<4>() {
            let key = u32::from_le_bytes(*key);
            // The key says how long the value is.
            let length = if key == INTERVAL_KEY || key == EACH_KEY { 2 } else { 1 };
            let Some((value, after)) = after.split_at_checked(length) else {
                return false;
            };
            let number = value
                .iter()
                .rev()
                .fold(0_u64, |number, byte| number << 8 | u64::from(*byte));
            match key {
                INTERVAL_KEY if number >= 25 => settings.interval = Micros(number.saturating_mul(1_000)),
                EACH_KEY if number == 1 => {}
                UBX_OUT_KEY => settings.ubx = number == 1,
                NMEA_OUT_KEY => settings.nmea = number == 1,
                FIX_OUT_KEY => settings.fixes = number == 1,
                _ => return false,
            }
            rest = after;
        }
        self.settings = settings;
        rest.is_empty()
    }
}

/// The checksum of u-blox: the sum of the bytes, and the sum of these sums.
fn checksum(bytes: &[u8]) -> [u8; 2] {
    bytes.iter().fold([0, 0], |[sum, sum_of_sums], byte| {
        let sum: u8 = sum.wrapping_add(*byte);
        [sum, sum_of_sums.wrapping_add(sum)]
    })
}

fn message(kind: [u8; 2], body: &[u8]) -> Vec<u8> {
    let length = u16::try_from(body.len()).unwrap_or(u16::MAX);
    let mut inner = kind.to_vec();
    inner.extend(length.to_le_bytes());
    inner.extend(body);
    let checksum = checksum(&inner);
    [&SYNC[..], &inner, &checksum].concat()
}

/// A number in units of `unit`, as four bytes.
fn four_bytes(number: f64, unit: f64) -> [u8; 4] {
    (number / unit).round().to_i32().unwrap_or(i32::MAX).to_le_bytes()
}

/// The body of a `UBX-NAV-PVT`.
fn position_velocity_time(now: Micros, fix: Option<&GnssFix>) -> Option<Vec<u8>> {
    let milliseconds = now.0.checked_div(1_000)?.checked_add(WEEK_BEGAN)?.checked_rem(WEEK)?;
    let mut body = u32::try_from(milliseconds).ok()?.to_le_bytes().to_vec();
    // The date and the time of day, which no driver here reads: 2026-12-25, valid.
    body.extend(2026_u16.to_le_bytes());
    body.extend([12, 25, 0, 0, 0, 0x07]);
    body.extend([0; 8]);
    let Some(fix) = fix else {
        // No fix, no flags and no satellites. The numbers for the uncertainty are huge then.
        body.extend([0; 20]);
        body.extend([0xFF; 8]);
        body.resize(92, 0);
        return Some(body);
    };
    let place = Geodetic::from_ecef(&fix.position).ok()?;
    let [north, east, down] = fix.position_covariance.standard_deviations::<meter>();
    // A good fix, in three dimensions from 14 satellites, or in two from 3.
    body.extend(if fix.has_height { [3, 1, 0, 14] } else { [2, 1, 0, 3] });
    body.extend(four_bytes(place.longitude().get::<degree>(), 1e-7));
    body.extend(four_bytes(place.latitude().get::<degree>(), 1e-7));
    body.extend(four_bytes(place.height().get::<meter>(), 1e-3));
    // The height above the sea, as if the ellipsoid was the sea.
    body.extend(four_bytes(place.height().get::<meter>(), 1e-3));
    body.extend(four_bytes(north.hypot(east), 1e-3));
    body.extend(four_bytes(down, 1e-3));
    let (velocity, deviation) = velocity(fix, &place);
    for along_axis in velocity {
        body.extend(four_bytes(along_axis, 1e-3));
    }
    let [north, east, _] = velocity;
    body.extend(four_bytes(north.hypot(east), 1e-3));
    body.extend(four_bytes(east.atan2(north).to_degrees().rem_euclid(360.0), 1e-5));
    body.extend(four_bytes(deviation, 1e-3));
    body.resize(92, 0);
    Some(body)
}

/// The velocity to the north, to the east and down in m/s, and its deviation along one axis.
fn velocity(fix: &GnssFix, place: &Geodetic) -> ([f64; 3], f64) {
    let FixVelocity::Full { velocity, covariance } = &fix.velocity else {
        // Not known, which u-blox says with a large deviation.
        return ([0.0; 3], 1_000.0);
    };
    let along_axes = place.ned_to_ecef().inverse() * *velocity;
    ((*along_axes.si()).into(), (covariance.si().trace() / 3.0).sqrt())
}

/// A sentence as a new receiver sends it. It says only whether there is a fix.
fn sentence(fix: Option<&GnssFix>) -> Vec<u8> {
    let quality = u8::from(fix.is_some());
    let text = format!("GNGGA,000000.00,,,,,{quality},14,0.7,,M,,M,,");
    let checksum = text.bytes().fold(0, |checksum, byte| checksum ^ byte);
    format!("${text}*{checksum:02X}\r\n").into_bytes()
}
