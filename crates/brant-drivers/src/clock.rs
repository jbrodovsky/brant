//! The clock of a device, as the clock of the computer shows it.

use strapdown::Micros;

/// If the two clocks disagree by more than this about how much time has passed, the device has started anew.
const RESTART: i64 = 500_000_000;

/// How much faster than the computer's clock a device's may be taken to run, as one part in this many: 100 parts in a million.
const DRIFT: i64 = 10_000;

/// Finds out when something was measured.
///
/// A message comes late, and not always by the same time: a USB adapter may hold bytes back for many milliseconds. But a
/// device that counts the time of its measurements shows how far they are apart. The message that came with the least delay
/// says how the two clocks belong together, and the others are placed by the count of the device.
///
/// So the times are late by the smallest delay of the line, which the driver has to subtract if it knows it. The first few
/// messages can be later than that.
///
/// # Examples
///
/// ```
/// use brant_drivers::DeviceClock;
/// use strapdown::Micros;
///
/// // Counts milliseconds, and begins anew after 30 s.
/// let mut clock = DeviceClock::new(Micros(1_000), 30_000);
/// clock.measured_at(29_990, Micros(5_000_000));
/// // The next is 20 ms younger by the count of the device, but came 33 ms later. It is placed in the middle of its millisecond.
/// assert_eq!(clock.measured_at(10, Micros(5_033_000)), Micros(5_020_502));
/// ```
#[derive(Clone, Copy, Debug)]
pub struct DeviceClock {
    tick: i64,
    wraps_after: i64,
    last: Option<Reading>,
}

/// All in nanoseconds.
#[derive(Clone, Copy, Debug)]
struct Reading {
    /// What the device counted, without the jump when its count begins anew.
    device: i64,
    arrived: i64,
    /// Added to `device`, it gives the time of the computer.
    offset: i64,
}

fn nanoseconds(time: Micros) -> i64 {
    i64::try_from(time.0).unwrap_or(i64::MAX).saturating_mul(1_000)
}

impl DeviceClock {
    /// A clock that counts up once each `tick`, and begins anew at zero after `wraps_after` ticks.
    pub fn new(tick: Micros, wraps_after: u32) -> Self {
        let tick = nanoseconds(tick);
        Self {
            tick,
            wraps_after: tick.saturating_mul(i64::from(wraps_after)),
            last: None,
        }
    }

    /// When something was measured, on the clock of the computer, if the device counted `ticks` then and its message came at
    /// `arrived_at`.
    pub fn measured_at(&mut self, ticks: u32, arrived_at: Micros) -> Micros {
        let count = self.tick.saturating_mul(i64::from(ticks));
        let arrived = nanoseconds(arrived_at);
        let reading = self
            .last
            .and_then(|last| self.follow(&last, count, arrived))
            .unwrap_or_else(|| Reading {
                device: count,
                arrived,
                offset: arrived.saturating_sub(count),
            });
        self.last = Some(reading);
        // The device has cut off the rest of the tick, which is half of one on average.
        let half_a_tick = self.tick.checked_div(2).unwrap_or(0);
        let measured = reading
            .device
            .saturating_add(reading.offset)
            .saturating_add(half_a_tick);
        let measured = measured.min(arrived).checked_div(1_000).unwrap_or(0);
        Micros(u64::try_from(measured).unwrap_or(0))
    }

    /// The reading after `last`, or `None` if the device must have started anew.
    fn follow(&self, last: &Reading, count: i64, arrived: i64) -> Option<Reading> {
        let passed = arrived.saturating_sub(last.arrived);
        // How far the count went on, apart from whole rounds of it.
        let went_on = count.saturating_sub(last.device).checked_rem_euclid(self.wraps_after)?;
        // As many rounds as fit the clock of the computer best.
        let half = self.wraps_after.checked_div(2)?;
        let rounds = passed.saturating_sub(went_on).saturating_add(half);
        let rounds = rounds.checked_div_euclid(self.wraps_after)?.max(0);
        let went_on = went_on.saturating_add(rounds.saturating_mul(self.wraps_after));
        if went_on.abs_diff(passed) > RESTART.unsigned_abs() {
            return None;
        }
        let device = last.device.saturating_add(went_on);
        // It creeps up, or a device whose clock is slow would be placed too early for ever.
        let creep = passed.max(0).checked_div(DRIFT)?;
        let offset = last.offset.saturating_add(creep);
        Some(Reading {
            device,
            arrived,
            offset: offset.min(arrived.saturating_sub(device)),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::DeviceClock;
    use num_traits::ToPrimitive;
    use strapdown::Micros;

    /// The worst error in microseconds after the first second. The device's clock runs `drift` parts in a million fast.
    fn worst_error(drift: f64) -> u64 {
        let mut clock = DeviceClock::new(Micros(1_000), 30_000);
        let mut worst = 0;
        for (message, true_time) in (0_u32..60_000).zip((1_000_000_u64..).step_by(2_667)) {
            let count = Micros(true_time).as_seconds() * (1.0 + drift * 1e-6) * 1e3 % 30_000.0;
            // From 0 to 16 ms late, as with a USB adapter.
            let delay = u64::from(message.wrapping_mul(7_919) % 16_000);
            let found = clock.measured_at(count.to_u32().unwrap(), Micros(true_time.saturating_add(delay)));
            if message > 400 {
                worst = worst.max(found.0.abs_diff(true_time));
            }
        }
        worst
    }

    #[test]
    fn a_shaky_line_hardly_matters() {
        for drift in [-50.0, 0.0, 50.0] {
            let worst = worst_error(drift);
            assert!(worst < 1_500, "{worst} us with {drift} ppm");
        }
    }

    #[test]
    fn a_device_that_starts_anew_is_placed_when_it_comes() {
        let mut clock = DeviceClock::new(Micros(1_000), 30_000);
        clock.measured_at(20_000, Micros(1_000_000));
        assert_eq!(clock.measured_at(3, Micros(4_000_000)), Micros(4_000_000));
    }

    #[test]
    fn a_long_pause_counts_whole_rounds() {
        let mut clock = DeviceClock::new(Micros(1_000), 30_000);
        clock.measured_at(0, Micros(1_000_000));
        let found = clock.measured_at(5_000, Micros(96_010_000));
        // Within the drift that is allowed for.
        assert!(found.0.abs_diff(96_000_500) < 10_000, "{found:?}");
    }
}
