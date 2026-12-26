//! The clock of a computer.

use std::time::Instant;

use strapdown::Micros;

/// The clock of the computer, which starts at zero. It never jumps.
///
/// Give the same one to every device of a robot, or their times don't fit together.
#[derive(Clone, Copy, Debug)]
pub struct Clock(Instant);

impl Clock {
    /// A clock that starts now.
    pub fn start() -> Self {
        Self(Instant::now())
    }

    /// The time since the start.
    pub fn now(&self) -> Micros {
        Micros(u64::try_from(self.0.elapsed().as_micros()).unwrap_or(u64::MAX))
    }
}
