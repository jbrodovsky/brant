//! A serial port that isn't one.

use std::ffi::OsString;
use std::fs::{self, File};
use std::io::{self, Read, Write};
use std::os::unix::ffi::OsStringExt;
use std::os::unix::fs::symlink;
use std::path::{Path, PathBuf};

use rustix::io::{Errno, ioctl_fionbio};
use rustix::pty::{OpenptFlags, grantpt, openpt, ptsname, unlockpt};
use rustix::termios::{OptionalActions, tcgetattr, tcsetattr};

/// A simulated serial port with a cable that can be pulled.
///
/// It is a pseudo-terminal of Linux, which other programs open and set up like a USB adapter. It has no baud rate: bytes come at
/// once, and a wrong rate isn't noticed.
#[derive(Debug)]
pub struct PseudoTerminal {
    /// A link to the present terminal. Its own name changes when the cable is plugged in again.
    path: PathBuf,
    plugged_in: Option<File>,
}

impl PseudoTerminal {
    /// A port at `path`, plugged in. A link with this name is replaced.
    ///
    /// # Errors
    ///
    /// Returns an error if Linux gives no terminal, or if the link can't be made.
    pub fn new(path: impl Into<PathBuf>) -> io::Result<Self> {
        let mut terminal = Self {
            path: path.into(),
            plugged_in: None,
        };
        terminal.plug_in()?;
        Ok(terminal)
    }

    /// What a program has to open.
    pub fn path(&self) -> &Path {
        &self.path
    }

    /// Pulls the cable. A program that has the port open gets an error, and nobody can open it any more.
    ///
    /// # Errors
    ///
    /// Returns an error if the link can't be removed.
    pub fn unplug(&mut self) -> io::Result<()> {
        self.plugged_in = None;
        match fs::remove_file(&self.path) {
            Err(error) if error.kind() != io::ErrorKind::NotFound => Err(error),
            _ => Ok(()),
        }
    }

    /// Plugs the cable in, after pulling it if necessary.
    ///
    /// # Errors
    ///
    /// Returns an error if Linux gives no terminal, or if the link can't be made.
    pub fn plug_in(&mut self) -> io::Result<()> {
        self.unplug()?;
        let device = openpt(OpenptFlags::RDWR | OpenptFlags::NOCTTY)?;
        // Sending must not wait for a program that doesn't read.
        ioctl_fionbio(&device, true)?;
        grantpt(&device)?;
        unlockpt(&device)?;
        // Otherwise Linux changes some bytes and sends others back, until a program has set the port up.
        let mut settings = tcgetattr(&device)?;
        settings.make_raw();
        tcsetattr(&device, OptionalActions::Now, &settings)?;
        let name = OsString::from_vec(ptsname(&device, Vec::new())?.into_bytes());
        symlink(name, &self.path)?;
        self.plugged_in = Some(File::from(device));
        Ok(())
    }

    /// Sends bytes to the program. They are lost if the cable is pulled, or if nobody reads and the buffer is full.
    ///
    /// # Errors
    ///
    /// Returns an error if Linux can't send them.
    pub fn send(&mut self, bytes: &[u8]) -> io::Result<()> {
        let Some(device) = &mut self.plugged_in else {
            return Ok(());
        };
        match device.write(bytes) {
            Err(error) if error.kind() != io::ErrorKind::WouldBlock => Err(error),
            _ => Ok(()),
        }
    }

    /// The bytes that the program has sent. There are none if the cable is pulled, or if no program has the port open.
    ///
    /// # Errors
    ///
    /// Returns an error if Linux can't read them.
    pub fn receive(&mut self) -> io::Result<Vec<u8>> {
        let mut buffer = [0; 256];
        let Some(device) = &mut self.plugged_in else {
            return Ok(Vec::new());
        };
        match device.read(&mut buffer) {
            Ok(length) => Ok(buffer.get(..length).unwrap_or_default().to_vec()),
            // Linux says that there is an error in the device while nobody has the port open.
            Err(error)
                if error.kind() == io::ErrorKind::WouldBlock
                    || error.raw_os_error() == Some(Errno::IO.raw_os_error()) =>
            {
                Ok(Vec::new())
            }
            Err(error) => Err(error),
        }
    }
}

impl Drop for PseudoTerminal {
    fn drop(&mut self) {
        // A link that is left over does no harm.
        let _ = self.unplug();
    }
}
