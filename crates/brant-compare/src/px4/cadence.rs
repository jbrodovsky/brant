//! When PX4 answers after its first IMU has stopped.
//!
//! It then answers no longer each sample. **How long an answer takes must not decide what the motors do**, or a busy computer
//! would fly another flight with the same seed. So all of this goes by the time of the simulation.

use std::time::Duration;

use strapdown::Micros;

use super::PATIENCE;

/// From one answer to the next, once PX4 goes by another IMU. This was measured with PX4 1.18.0.
const INTERVAL: Micros = Micros(20_000);
/// How long to wait for an answer that may come or not, while PX4 changes to another IMU.
const WHILE_IT_CHANGES: Duration = Duration::from_millis(250);
/// The same once it answers steadily. It is only there for an answer that nobody expects.
const BETWEEN_ANSWERS: Duration = Duration::from_millis(10);

/// How long to wait for an answer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Wait {
    /// It has to come, or something is wrong.
    ForAnswer,
    /// If none comes in this time, there is none.
    AtMost(Duration),
}

impl Wait {
    pub(super) const fn longest(self) -> Duration {
        match self {
            Self::ForAnswer => PATIENCE,
            Self::AtMost(time) => time,
        }
    }
}

/// The answers since the first IMU has stopped.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Cadence {
    last: Option<Micros>,
    is_steady: bool,
}

impl Cadence {
    /// How long to wait for the answer to the sample of the time `now`.
    pub(super) fn wait(&self, now: Micros) -> Wait {
        let is_due = self.last.and_then(|last| now.since(last)) >= Some(INTERVAL);
        match (self.is_steady, is_due) {
            (true, true) => Wait::ForAnswer,
            (true, false) => Wait::AtMost(BETWEEN_ANSWERS),
            (false, _) => Wait::AtMost(WHILE_IT_CHANGES),
        }
    }

    /// Notes that PX4 has answered the sample of the time `now`.
    pub(super) fn answered(&mut self, now: Micros) {
        self.is_steady |= self.last.and_then(|last| now.since(last)) == Some(INTERVAL);
        self.last = Some(now);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn once_two_answers_are_an_interval_apart_each_further_one_has_to_come() {
        // The times that were measured, in milliseconds since the IMU stopped.
        let mut cadence = Cadence::default();
        let mut due = Vec::new();
        for now in (0..120).step_by(4) {
            let time = Micros(now * 1_000);
            if cadence.wait(time) == Wait::ForAnswer {
                due.push(now);
            }
            if [44, 56, 76, 96, 116].contains(&now) {
                cadence.answered(time);
            }
        }
        assert_eq!(due, [96, 116]);
    }
}
