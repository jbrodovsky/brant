//! Holds the simulated time, or lets it pass faster, while a vehicle runs.

use std::io::BufRead;
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};

/// How the simulated time of a vehicle passes from now on. All copies of one are the same.
///
/// # Examples
///
/// ```
/// use brant_cli::config::PaceControl;
///
/// let pace = PaceControl::default();
/// pace.obey("pause")?;
/// assert!(pace.is_paused());
/// pace.obey("go on")?;
/// pace.obey("speed 4")?;
/// assert_eq!((pace.is_paused(), pace.speed()), (false, Some(4.0)));
/// assert!(pace.obey("speed -1").is_err());
/// # Ok::<(), brant_cli::config::PaceError>(())
/// ```
#[derive(Clone, Debug, Default)]
pub struct PaceControl(Arc<Mutex<Asked>>);

/// What was asked for.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Asked {
    is_paused: bool,
    /// In place of the one in the config.
    speed: Option<f64>,
}

/// A line that asks for nothing that a [`PaceControl`] can do.
#[derive(Clone, Debug, PartialEq, Eq, thiserror::Error)]
#[error("`{0}` isn't `pause`, `go on` or `speed` with a number above zero")]
pub struct PaceError(String);

impl PaceControl {
    /// Does what a line of text says: `pause`, `go on`, or `speed` and how many seconds of the vehicle pass in one real second.
    ///
    /// # Errors
    ///
    /// Returns a [`PaceError`] if the line says something else. Nothing changes then.
    pub fn obey(&self, line: &str) -> Result<(), PaceError> {
        let refused = || PaceError(line.trim().to_owned());
        let words: Vec<&str> = line.split_whitespace().collect();
        match words.as_slice() {
            ["pause"] => self.asked().is_paused = true,
            ["go", "on"] => self.asked().is_paused = false,
            ["speed", number] => {
                let speed: f64 = number.parse().map_err(|_| refused())?;
                if !(speed.is_finite() && speed > 0.0) {
                    return Err(refused());
                }
                self.asked().speed = Some(speed);
            }
            _ => return Err(refused()),
        }
        Ok(())
    }

    /// Obeys one line after the other until there are no more. Then nobody could let the time go on, so it does by itself. `refuse`
    /// gets what isn't understood.
    pub fn obey_all(&self, mut lines: impl BufRead, mut refuse: impl FnMut(PaceError)) {
        let mut line = Vec::new();
        // Read as bytes, since one line that isn't text is no reason to stop.
        while lines.read_until(b'\n', &mut line).is_ok_and(|length| length > 0) {
            if let Err(error) = self.obey(&String::from_utf8_lossy(&line)) {
                refuse(error);
            }
            line.clear();
        }
        self.asked().is_paused = false;
    }

    /// Whether the time stands still.
    #[must_use]
    pub fn is_paused(&self) -> bool {
        self.asked().is_paused
    }

    /// The speed that was asked for in place of the one in the config.
    #[must_use]
    pub fn speed(&self) -> Option<f64> {
        self.asked().speed
    }

    fn asked(&self) -> MutexGuard<'_, Asked> {
        // Both parts of it can have any value at any time, so a panic elsewhere leaves nothing half done.
        self.0.lock().unwrap_or_else(PoisonError::into_inner)
    }
}

impl PartialEq for PaceControl {
    fn eq(&self, other: &Self) -> bool {
        // One lock at a time: both can be the same.
        let own = *self.asked();
        own == *other.asked()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_line_that_is_no_text_is_refused_and_the_next_is_obeyed() {
        let pace = PaceControl::default();
        let mut refused = Vec::new();
        pace.obey_all(&b"\xff\xfe\nspeed 4\nfaster\n"[..], |error| refused.push(error));
        assert_eq!((pace.speed(), refused.len()), (Some(4.0), 2));
    }

    #[test]
    fn the_time_goes_on_once_nobody_can_say_so() {
        let pace = PaceControl::default();
        pace.obey_all(&b"pause"[..], |error| panic!("{error}"));
        assert!(!pace.is_paused());
    }
}
