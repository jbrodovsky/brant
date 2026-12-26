//! When PX4 answers after its first IMU has stopped.
//!
//! It then answers no longer each sample, and doesn't say which. **How long an answer takes must not decide what the motors
//! do**, or a busy computer would fly another flight with the same seed. So what is expected goes by the time of the
//! simulation. The waits only have to be long enough: an answer that comes after its sample is found by its time, and ends the
//! flight.

use std::time::Duration;

use strapdown::Micros;

/// From one answer to the next, once PX4 goes by another IMU. This was measured with PX4 1.18.0.
const INTERVAL: Micros = Micros(20_000);
/// How long to wait for an answer that is due. PX4 may still not give it, as the interval begins anew when it changes from
/// the second IMU to the third.
const WHEN_DUE: Duration = Duration::from_secs(1);
/// How long to wait for one that may come or not, while PX4 changes to another IMU.
const WHILE_IT_CHANGES: Duration = Duration::from_millis(250);
/// The same between two that are due.
const BETWEEN_ANSWERS: Duration = Duration::from_millis(10);
/// Without an answer for this long, PX4 has given up. It takes less than 0.1 s to change to another IMU.
const GIVEN_UP: Micros = Micros(1_000_000);

/// The answers up to now.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Cadence {
    last: Option<Micros>,
    is_steady: bool,
}

impl Cadence {
    /// How long to wait for the answer to the sample of the time `now`.
    pub(super) fn wait(&self, now: Micros) -> Duration {
        match (self.is_steady, self.since_last(now) >= Some(INTERVAL)) {
            (true, true) => WHEN_DUE,
            (true, false) => BETWEEN_ANSWERS,
            (false, _) => WHILE_IT_CHANGES,
        }
    }

    /// Notes that PX4 has answered the sample of the time `now`.
    pub(super) fn answered(&mut self, now: Micros) {
        self.is_steady = self.since_last(now) == Some(INTERVAL);
        self.last = Some(now);
    }

    /// Notes that PX4 hasn't answered the sample of the time `now`.
    pub(super) fn not_answered(&mut self, now: Micros) {
        self.is_steady &= self.since_last(now) < Some(INTERVAL);
    }

    /// Whether PX4 won't answer any more.
    pub(super) fn is_over(&self, now: Micros) -> bool {
        self.since_last(now) > Some(GIVEN_UP)
    }

    fn since_last(&self, now: Micros) -> Option<Micros> {
        self.last.and_then(|last| now.since(last))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The times of the samples up to 200 ms at which an answer is due, if PX4 answers at `answers`, all in milliseconds.
    fn due(answers: &[u64]) -> Vec<u64> {
        let mut cadence = Cadence::default();
        let mut due = Vec::new();
        for time in (0..200_000).step_by(4_000).map(Micros) {
            let now = time.0 / 1_000;
            if cadence.wait(time) == WHEN_DUE {
                due.push(now);
            }
            if answers.contains(&now) {
                cadence.answered(time);
            } else {
                cadence.not_answered(time);
            }
        }
        due
    }

    #[test]
    fn once_two_answers_are_an_interval_apart_the_next_is_due_after_another() {
        // The times that were measured, since the IMU stopped.
        assert_eq!(
            due(&[0, 44, 56, 76, 96, 116, 136, 156, 176, 196]),
            [96, 116, 136, 156, 176, 196]
        );
    }

    #[test]
    fn if_the_interval_begins_anew_the_next_are_waited_for_from_there() {
        assert_eq!(
            due(&[0, 20, 40, 72, 92, 112, 132, 152, 172, 192]),
            [40, 60, 112, 132, 152, 172, 192]
        );
    }

    #[test]
    fn it_is_over_after_a_second_without_an_answer() {
        let mut cadence = Cadence::default();
        assert!(!cadence.is_over(Micros(5_000_000)));
        cadence.answered(Micros(5_000_000));
        assert!(!cadence.is_over(Micros(6_000_000)));
        assert!(cadence.is_over(Micros(6_004_000)));
    }
}
