//! The times of samples that a device takes by its own clock and keeps until they are read.

use strapdown::Micros;

/// The gains begin as if this many reads had been made, so that the first few don't shake the interval.
const FIRST_READS: f64 = 50.0;

/// Later reads count as much as if there had only been this many before them, so that a slow drift is followed.
const MOST_READS: f64 = 2_000.0;

/// How far the interval can be from what the manual says, as a part of it.
const LARGEST_ERROR: f64 = 0.05;

/// If the samples are off by more than this many microseconds, some are missing.
const LARGEST_JUMP: f64 = 5_000.0;

/// Finds out when each sample was taken, and how long the interval between two really is.
///
/// The clock of a cheap chip is wrong by up to some percent, and so would be all angles that are summed up with the interval
/// that its manual gives. When its samples are read, the newest is between none and one interval old. This fits a line
/// through that, with a fading memory.
#[derive(Clone, Copy, Debug)]
pub(crate) struct SampleClock {
    /// What the manual says, in microseconds.
    nominal: f64,
    interval: f64,
    /// When the newest sample was taken, in microseconds.
    newest: Option<f64>,
    reads: f64,
}

/// When the samples of one read were taken.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Taken {
    /// When the interval of the first began, in microseconds.
    pub(crate) from: f64,
    /// How long that of each is.
    pub(crate) interval: f64,
    /// They follow directly on those of the read before.
    pub(crate) follows: bool,
}

impl SampleClock {
    pub(crate) const fn new(nominal: Micros) -> Self {
        let nominal = nominal.0 as f64;
        Self {
            nominal,
            interval: nominal,
            newest: None,
            reads: FIRST_READS,
        }
    }

    /// The next samples don't follow on the last ones.
    pub(crate) const fn interrupt(&mut self) {
        self.newest = None;
    }

    /// Places `samples` that were read at `now`.
    pub(crate) fn read(&mut self, samples: u32, now: Micros) -> Taken {
        let samples = f64::from(samples.max(1));
        let seen = now.0 as f64 - 0.5 * self.interval;
        let follows = self
            .newest
            .map(|before| (before, seen - (before + samples * self.interval)))
            .filter(|(_, off)| off.abs() < LARGEST_JUMP);
        let Some((before, off)) = follows else {
            self.newest = Some(seen);
            return Taken {
                from: seen - samples * self.interval,
                interval: self.interval,
                follows: false,
            };
        };
        // The gains of a line that is fitted to this many reads.
        let reads = self.reads;
        let position_gain = 2.0 * (2.0 * reads - 1.0) / (reads * (reads + 1.0));
        let interval_gain = 6.0 / (reads * (reads + 1.0));
        self.reads = (reads + 1.0).min(MOST_READS);
        let newest = before + samples * self.interval + position_gain * off;
        let error = LARGEST_ERROR * self.nominal;
        let interval = self.interval + interval_gain * off / samples;
        self.interval = interval.clamp(self.nominal - error, self.nominal + error);
        self.newest = Some(newest);
        Taken {
            from: before,
            interval: (newest - before) / samples,
            follows: true,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::SampleClock;
    use num_traits::ToPrimitive;
    use strapdown::Micros;

    /// The worst errors of the time and of the interval after five seconds, for a chip whose interval is `interval` us and not
    /// 1000. It is read every 4 ms, up to 2 ms late.
    fn worst_errors(interval: f64) -> (f64, f64) {
        let mut clock = SampleClock::new(Micros(1_000));
        let (mut taken, mut worst) = (0, (0.0_f64, 0.0_f64));
        for (read, on_time) in (1_u32..10_000).zip((4_000_u64..).step_by(4_000)) {
            let now = on_time.saturating_add(u64::from(read.wrapping_mul(7_919) % 2_000));
            let so_far = (now as f64 / interval).floor().to_u32().unwrap();
            let new = so_far.saturating_sub(taken);
            let samples = clock.read(new, Micros(now));
            let newest = samples.from + samples.interval * f64::from(new);
            taken = so_far;
            if read > 1_250 {
                worst.0 = worst.0.max((newest - f64::from(so_far) * interval).abs());
                worst.1 = worst.1.max((samples.interval / interval - 1.0).abs());
            }
        }
        worst
    }

    #[test]
    fn a_clock_that_is_wrong_by_percents_is_found_out() {
        for interval in [970.0, 990.0, 1_000.0, 1_003.7, 1_030.0] {
            let (time, part) = worst_errors(interval);
            assert!(time < 550.0 && part < 0.002, "{interval}: {time} us, {part}");
        }
    }

    #[test]
    fn missing_samples_are_noticed() {
        let mut clock = SampleClock::new(Micros(1_000));
        assert!(!clock.read(4, Micros(10_000)).follows);
        assert!(clock.read(4, Micros(14_000)).follows);
        assert!(!clock.read(4, Micros(30_000)).follows);
        clock.interrupt();
        assert!(!clock.read(4, Micros(34_000)).follows);
    }
}
