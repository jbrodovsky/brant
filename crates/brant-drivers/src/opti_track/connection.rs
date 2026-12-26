//! The sockets between this computer and Motive's.

use std::io;
use std::net::{IpAddr, Ipv4Addr, SocketAddr, SocketAddrV4, UdpSocket};
use std::string::{String, ToString};
use std::vec::Vec;

use strapdown::Micros;

use super::{Config, Group, OptiTrack, Report};
use crate::LinkState;

/// The port on which Motive takes requests, unless it is changed there.
const COMMAND_PORT: u16 = 1510;

/// No datagram is longer.
const LONGEST: usize = 65_535;

/// So many datagrams are read before the caller gets a turn. It keeps a flood of others' from holding the program up.
const MOST_AT_ONCE: u32 = 64;

/// A connection to Motive that never waits, and that comes back by itself after Motive was started anew.
///
/// Call [`receive`](Self::receive) until it gives nothing, at least a few times a second.
///
/// The README of this crate has a program that uses it.
#[derive(Debug)]
pub struct Connection {
    driver: OptiTrack,
    interface: Ipv4Addr,
    motive: SocketAddrV4,
    command: UdpSocket,
    /// The socket for frames to everyone, and their group.
    data: Option<(UdpSocket, Group)>,
    buffer: Vec<u8>,
    problem: Option<String>,
}

impl Connection {
    /// Opens a socket on the network of this computer that has the address `interface`, for the Motive at the address `motive`.
    ///
    /// Motive needn't be there yet.
    ///
    /// # Errors
    ///
    /// Returns the error of the operating system if this computer has no such address.
    pub fn open(interface: Ipv4Addr, motive: Ipv4Addr, config: Config) -> io::Result<Self> {
        Self::open_at(interface, SocketAddrV4::new(motive, COMMAND_PORT), config)
    }

    /// The same for a Motive that takes requests on another port than 1510.
    ///
    /// # Errors
    ///
    /// Returns the error of the operating system if this computer has no such address.
    pub fn open_at(interface: Ipv4Addr, motive: SocketAddrV4, config: Config) -> io::Result<Self> {
        let command = UdpSocket::bind((interface, 0))?;
        command.set_nonblocking(true)?;
        Ok(Self {
            driver: OptiTrack::new(config),
            interface,
            motive,
            command,
            data: None,
            buffer: std::vec![0; LONGEST],
            problem: None,
        })
    }

    /// The next frame, or `None` if there is none yet. It never waits.
    pub fn receive(&mut self, now: Micros) -> Option<Report> {
        if let Some(datagram) = self.driver.to_send(now) {
            let sent = self.command.send_to(&datagram, self.motive);
            self.problem = sent.err().map(|error| error.to_string());
        }
        for _ in 0..MOST_AT_ONCE {
            let length = self.read()?;
            let datagram = self.buffer.get(..length).unwrap_or_default();
            let report = self.driver.receive(datagram, now);
            self.join();
            if report.is_some() {
                return report;
            }
        }
        None
    }

    /// Whether Motive is sending frames.
    pub fn state(&self, now: Micros) -> LinkState {
        self.driver.state(now)
    }

    /// Why nothing can be sent or received at the moment, or `None` if the sockets are fine.
    pub fn problem(&self) -> Option<&str> {
        self.problem.as_deref()
    }

    /// The driver, which knows more about the connection.
    pub const fn driver(&self) -> &OptiTrack {
        &self.driver
    }

    /// Reads the next datagram from Motive into the buffer, and gives its length. Those of others are left out.
    fn read(&mut self) -> Option<usize> {
        let sockets = [Some(&self.command), self.data.as_ref().map(|(socket, _)| socket)];
        for socket in sockets.into_iter().flatten() {
            for _ in 0..MOST_AT_ONCE {
                match socket.recv_from(&mut self.buffer) {
                    Ok((length, SocketAddr::V4(from))) if from.ip() == self.motive.ip() => return Some(length),
                    Ok(_) => {}
                    // Windows reports that nobody has listened to an earlier request like this. Motive may still come.
                    Err(error) if error.kind() == io::ErrorKind::ConnectionReset => {}
                    Err(_) => break,
                }
            }
        }
        None
    }

    /// Listens to the group that Motive sends to, if it isn't done yet.
    fn join(&mut self) {
        let group = self.driver.group();
        if self.data.as_ref().map(|(_, group)| *group) == group {
            return;
        }
        self.data = None;
        let Some(group) = group else { return };
        match listen(self.interface, group) {
            Ok(socket) => self.data = Some((socket, group)),
            Err(error) => self.problem = Some(error.to_string()),
        }
    }
}

/// A socket that gets what is sent to the group.
fn listen(interface: Ipv4Addr, group: Group) -> io::Result<UdpSocket> {
    let socket = UdpSocket::bind((IpAddr::V4(Ipv4Addr::UNSPECIFIED), group.port))?;
    socket.join_multicast_v4(&Ipv4Addr::from(group.address), &interface)?;
    socket.set_nonblocking(true)?;
    Ok(socket)
}
