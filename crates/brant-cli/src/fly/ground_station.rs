//! The program on the Linux computer, if a ground station commands the vehicle: MAVLink over UDP.

use std::fmt::Display;
use std::net::{SocketAddr, ToSocketAddrs, UdpSocket};
use std::thread;
use std::time::{Duration, Instant};

use brant_mavlink::{Adapter, OdometryOrigin, Origin, Output, Reader, Settings, VehicleKind};
use brant_msgs::{FromVehicle, ToVehicle};
use strapdown::Micros;

use super::FlightError;
use super::error::Section;
use crate::config::{MavlinkConfig, PaceControl};

/// How many others can listen, besides the one whose address is in the config.
const MOST_LISTENERS: usize = 8;
/// Who has said nothing for this long doesn't listen any more.
const LONGEST_SILENCE: Duration = Duration::from_secs(10);
/// More than the longest UDP packet.
const PACKET: usize = 1 << 16;

/// Somebody who has sent something.
#[derive(Debug)]
struct Listener {
    address: SocketAddr,
    heard: Instant,
}

/// Brings the messages of the vehicle to everybody who listens, and theirs to it.
#[derive(Debug)]
pub(crate) struct GroundStation {
    adapter: Adapter,
    reader: Reader,
    socket: UdpSocket,
    /// The address in the config.
    address: SocketAddr,
    listeners: Vec<Listener>,
    packet: Vec<u8>,
}

impl GroundStation {
    /// Opens the socket. The vehicle is of this `kind`.
    pub(crate) fn open(config: &MavlinkConfig, kind: VehicleKind) -> Result<Self, FlightError> {
        let section = Section::new("[mavlink]");
        let refuse = |key: &str, cause: &dyn Display| section.refuse(format!("{key}: {cause}"));
        let settings = Settings {
            system_id: config.system_id,
            geoid_height_m: config.geoid_height_m,
            loiter_radius_m: config.loiter_radius_m,
            odometry_origin: config.odometry.map(|origin| {
                OdometryOrigin::Geodetic(Origin {
                    latitude_deg: origin.latitude_deg,
                    longitude_deg: origin.longitude_deg,
                    height_m: origin.height_m,
                })
            }),
            ..Settings::new(kind)
        };
        let adapter = Adapter::new(settings).map_err(|error| section.refuse(error))?;
        let socket = UdpSocket::bind(&config.listen).map_err(|cause| refuse("listen", &cause))?;
        socket.set_nonblocking(true).map_err(|cause| refuse("listen", &cause))?;
        let mut addresses = config
            .address
            .to_socket_addrs()
            .map_err(|cause| refuse("address", &cause))?;
        let address = addresses
            .find(|address| {
                let own = socket.local_addr();
                own.is_ok_and(|own| own.is_ipv4() == address.is_ipv4())
            })
            .ok_or_else(|| refuse("address", &"it has another version of IP than `listen`"))?;
        Ok(Self {
            adapter,
            reader: Reader::new(),
            socket,
            address,
            listeners: Vec::new(),
            packet: vec![0; PACKET],
        })
    }

    /// Takes in what the vehicle and everybody else has said, and returns what the vehicle is to hear.
    pub(crate) fn exchange(&mut self, now: Micros, messages: &[FromVehicle]) -> Vec<ToVehicle> {
        let (mut to_vehicle, mut to_ground) = (Vec::new(), Vec::new());
        let mut out = |output| match output {
            Output::Vehicle(message) => to_vehicle.push(message),
            Output::Ground(frame) => to_ground.push(frame),
        };
        for message in messages {
            self.adapter.hear_vehicle(now, message, &mut out);
        }
        // An error is no more than a lost packet here, which MAVLink is made for. Windows has one for each packet that
        // nobody took.
        while let Ok((length, from)) = self.socket.recv_from(&mut self.packet) {
            listen_to(&mut self.listeners, from, self.address);
            self.reader.restart();
            for byte in self.packet.get(..length).unwrap_or_default() {
                if let Some(heard) = self.reader.push(*byte) {
                    self.adapter.hear_ground(now, &heard, &mut out);
                }
            }
        }
        self.adapter.step(now, &mut out);
        self.listeners
            .retain(|listener| listener.heard.elapsed() < LONGEST_SILENCE);
        for frame in to_ground {
            let listeners = self.listeners.iter().map(|listener| listener.address);
            for address in listeners.chain([self.address]) {
                // Nobody may be there yet.
                self.socket.send_to(frame.as_bytes(), address).ok();
            }
        }
        to_vehicle
    }
}

/// Remembers who has sent something, if there is room.
fn listen_to(listeners: &mut Vec<Listener>, from: SocketAddr, known: SocketAddr) {
    let heard = Instant::now();
    if let Some(listener) = listeners.iter_mut().find(|listener| listener.address == from) {
        listener.heard = heard;
    } else if from != known && listeners.len() < MOST_LISTENERS {
        listeners.push(Listener { address: from, heard });
    }
}

/// Lets the simulated time pass as fast as the real one, or by a factor faster.
#[derive(Clone, Debug)]
pub(crate) struct Pace {
    speed: f64,
    control: PaceControl,
    /// A moment in both times.
    anchor: Option<(Instant, Micros)>,
}

impl Pace {
    pub(crate) fn new(config: &MavlinkConfig) -> Result<Self, FlightError> {
        Ok(Self {
            speed: Section::new("[mavlink]").more_than_zero("speed", config.speed)?,
            control: config.pace.clone(),
            anchor: None,
        })
    }

    /// Waits until it is `now` in the simulated time.
    pub(crate) fn wait_until(&mut self, now: Micros) {
        /// If the computer is slower than this, the lost time isn't caught up.
        const LONGEST_DELAY: Duration = Duration::from_millis(100);
        self.obey();
        let (instant, time) = *self.anchor.get_or_insert_with(|| (Instant::now(), now));
        let seconds = now.since(time).unwrap_or(Micros(0)).as_seconds() / self.speed;
        let due = Duration::try_from_secs_f64(seconds).unwrap_or(Duration::MAX);
        let passed = instant.elapsed();
        if let Some(early) = due.checked_sub(passed) {
            thread::sleep(early);
        } else if passed.saturating_sub(due) > LONGEST_DELAY {
            self.anchor = None;
        }
    }

    /// Waits while the time is held, and takes a new speed.
    fn obey(&mut self) {
        /// How often to look whether it goes on.
        const LOOK_AGAIN: Duration = Duration::from_millis(10);
        while self.control.is_paused() {
            self.anchor = None;
            thread::sleep(LOOK_AGAIN);
        }
        if let Some(speed) = self
            .control
            .speed()
            .filter(|speed| speed.total_cmp(&self.speed).is_ne())
        {
            self.speed = speed;
            self.anchor = None;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The real time until a vehicle has passed one second of its own, from its first moment.
    fn time_for_a_second(pace: &mut Pace) -> Duration {
        let begun = Instant::now();
        pace.wait_until(Micros(0));
        pace.wait_until(Micros(1_000_000));
        begun.elapsed()
    }

    #[test]
    fn the_time_can_be_held_and_can_pass_faster() {
        let config = MavlinkConfig {
            speed: 20.0,
            ..MavlinkConfig::default()
        };
        let mut pace = Pace::new(&config).unwrap();
        assert!(time_for_a_second(&mut pace) >= Duration::from_millis(50));

        config.pace.obey("pause").unwrap();
        config.pace.obey("speed 1000").unwrap();
        let waits = thread::spawn(move || time_for_a_second(&mut pace));
        thread::sleep(Duration::from_millis(200));
        assert!(!waits.is_finished());
        config.pace.obey("go on").unwrap();
        assert!(waits.join().unwrap() >= Duration::from_millis(200));
    }
}
