//! The program on the Linux computer, if a ground station commands the vehicle: MAVLink over UDP.

use std::fmt::Display;
use std::net::{SocketAddr, ToSocketAddrs, UdpSocket};
use std::thread;
use std::time::{Duration, Instant};

use brant_mavlink::{
    Adapter, Frame, OdometryOrigin, OdometrySettings, Origin, Output, Parameter, ParameterRefusal, ParameterWish,
    ParametersError, Reader, Settings, VehicleKind,
};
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
    /// The parameters that somebody wants to set, and that the vehicle hasn't answered yet.
    wishes: Vec<ParameterWish>,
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
            odometry: config.odometry.map(|origin| {
                OdometrySettings::new(OdometryOrigin::Geodetic(Origin {
                    latitude_deg: origin.latitude_deg,
                    longitude_deg: origin.longitude_deg,
                    height_m: origin.height_m,
                }))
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
            wishes: Vec::new(),
        })
    }

    /// Drops what was sent while the time was held. The vehicle would do all of it at one moment when the time goes on: an order that
    /// somebody has given up on, and sticks that were let go long ago.
    pub(crate) fn drop_what_waits(&mut self) {
        while self.socket.recv_from(&mut self.packet).is_ok() {}
    }

    /// Takes in what the vehicle and everybody else has said, and returns what the vehicle is to hear.
    pub(crate) fn exchange(&mut self, now: Micros, messages: &[FromVehicle]) -> Vec<ToVehicle> {
        let (mut to_vehicle, mut to_ground) = (Vec::new(), Vec::new());
        let wishes = &mut self.wishes;
        let mut out = |output| match output {
            Output::Vehicle(message) => to_vehicle.push(message),
            Output::Ground(frame) => to_ground.push(frame),
            Output::Parameter(wish) => wishes.push(wish),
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
        self.send(&to_ground);
        to_vehicle
    }

    /// Sends these to everybody who listens.
    fn send(&self, frames: &[Frame]) {
        for frame in frames {
            let listeners = self.listeners.iter().map(|listener| listener.address);
            for address in listeners.chain([self.address]) {
                // Nobody may be there yet.
                self.socket.send_to(frame.as_bytes(), address).ok();
            }
        }
    }

    /// Lets everybody read these settings of the vehicle, and ask for another value while it is disarmed.
    pub(crate) fn set_parameters(&mut self, parameters: &[Parameter]) -> Result<(), ParametersError> {
        self.adapter.set_parameters(parameters)
    }

    /// The parameters that somebody has asked to set since the last call. Each needs an
    /// [answer](Self::answer_parameter).
    pub(crate) fn parameter_wishes(&mut self) -> Vec<ParameterWish> {
        std::mem::take(&mut self.wishes)
    }

    /// Says that the vehicle has taken the value that `wish` asked for, or why not.
    pub(crate) fn answer_parameter(&mut self, wish: &ParameterWish, answer: Result<(), ParameterRefusal>) {
        let mut to_ground = Vec::new();
        let mut out = |output| {
            if let Output::Ground(frame) = output {
                to_ground.push(frame);
            }
        };
        match answer {
            Ok(()) => self.adapter.accept_parameter(wish, wish.value, &mut out),
            Err(why) => self.adapter.refuse_parameter(wish, why, &mut out),
        }
        self.send(&to_ground);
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

/// How often to look whether the time is held or goes on.
const LOOK_AGAIN: Duration = Duration::from_millis(10);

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

    /// Whether the run has to end.
    pub(crate) fn is_stopped(&self) -> bool {
        self.control.is_stopped()
    }

    /// Waits until it is `now` in the simulated time, unless the run has to end. Returns whether the time was held on the way.
    pub(crate) fn wait_until(&mut self, now: Micros) -> bool {
        /// If the computer is slower than this, the lost time isn't caught up.
        const LONGEST_DELAY: Duration = Duration::from_millis(100);
        let mut was_held = false;
        loop {
            was_held |= self.obey();
            if self.is_stopped() {
                return was_held;
            }
            let (instant, time) = *self.anchor.get_or_insert_with(|| (Instant::now(), now));
            let seconds = now.since(time).unwrap_or(Micros(0)).as_seconds() / self.speed;
            let due = Duration::try_from_secs_f64(seconds).unwrap_or(Duration::MAX);
            let passed = instant.elapsed();
            if let Some(early) = due.checked_sub(passed).filter(|early| !early.is_zero()) {
                // In short steps: what was asked for in the meantime can't wait until a slow vehicle has moved on.
                thread::sleep(early.min(LOOK_AGAIN));
                continue;
            }
            if passed.saturating_sub(due) > LONGEST_DELAY {
                self.anchor = None;
            }
            return was_held;
        }
    }

    /// Waits while the time is held, and takes a new speed. Returns whether it was held.
    fn obey(&mut self) -> bool {
        let mut was_held = false;
        while self.control.is_paused() {
            was_held = true;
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
        was_held
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn what_was_sent_while_the_time_was_held_is_dropped() {
        let config = MavlinkConfig {
            listen: "127.0.0.1:0".to_owned(),
            ..MavlinkConfig::default()
        };
        let mut station = GroundStation::open(&config, VehicleKind::Rover).unwrap();
        let sender = UdpSocket::bind("127.0.0.1:0").unwrap();
        let address = station.socket.local_addr().unwrap();
        for _ in 0..3 {
            sender.send_to(b"anything", address).unwrap();
        }
        station.drop_what_waits();
        station.exchange(Micros(0), &[]);
        assert!(station.listeners.is_empty());
        sender.send_to(b"anything", address).unwrap();
        station.exchange(Micros(0), &[]);
        assert_eq!(station.listeners.len(), 1);
    }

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
        let waits = thread::spawn(move || {
            assert!(pace.wait_until(Micros(0)));
            Instant::now()
        });
        thread::sleep(Duration::from_millis(100));
        assert!(!waits.is_finished());
        let let_go = Instant::now();
        config.pace.obey("go on").unwrap();
        assert!(waits.join().unwrap() >= let_go);
    }

    #[test]
    fn a_very_small_speed_can_be_taken_back() {
        let config = MavlinkConfig::default();
        let mut pace = Pace::new(&config).unwrap();
        config.pace.obey("speed 1e-320").unwrap();
        let waits = thread::spawn(move || time_for_a_second(&mut pace));
        thread::sleep(Duration::from_millis(50));
        assert!(!waits.is_finished());
        config.pace.obey("speed 1000").unwrap();
        // Without a look at the speed, this would never end.
        let begun = Instant::now();
        while !waits.is_finished() && begun.elapsed() < Duration::from_secs(20) {
            thread::sleep(Duration::from_millis(5));
        }
        assert!(waits.is_finished());
    }
}
