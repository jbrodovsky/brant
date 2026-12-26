//! The times of messages that a device sends at a steady pace and doesn't date.

use strapdown::Micros;

/// After such a pause, in microseconds, the device has started anew.
const PAUSE: f64 = 500_000.0;

/// The line is through the messages of the last one or two of these, in microseconds, so that a slow drift is followed.
const WINDOW: f64 = 3_000_000.0;

/// Far more messages than ever matter at the same time: of a thousand it is some ten.
const MOST: usize = 32;

/// Finds out when each message was sent, and how long it is from one to the next.
///
/// Messages come late, and not always by the same time. But they can't come before they were sent. So if the times when they came
/// are drawn over their numbers, those when they were sent are on a line below all of them. This takes the line that is as close
/// to them as possible. All times are late by the smallest delay of the line.
#[derive(Clone, Copy, Debug)]
pub(crate) struct StreamClock {
    last: Option<Mark>,
    /// The messages of this window and the one before.
    hull: Hull,
    /// Those of this window.
    next_hull: Hull,
}

/// The messages that such a line can touch: the corners of the lower hull of them all, from the oldest to the newest.
#[derive(Clone, Copy, Debug)]
struct Hull {
    corners: [Mark; MOST],
    count: usize,
}

/// A message, by its number and the time when it came, in microseconds.
#[derive(Clone, Copy, Debug, Default)]
struct Mark {
    number: f64,
    time: f64,
}

/// When a message was sent, and how long it is from one to the next. Both are in microseconds.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Sending {
    pub(crate) time: f64,
    /// `None` with the first message, which doesn't show it.
    pub(crate) interval: Option<f64>,
}

impl StreamClock {
    pub(crate) const fn new() -> Self {
        Self {
            last: None,
            hull: Hull::new(),
            next_hull: Hull::new(),
        }
    }

    /// Places a message that came at `arrived_at`. It is the `steps`-th after the one before.
    pub(crate) fn message(&mut self, steps: f64, arrived_at: Micros) -> Sending {
        let time = arrived_at.0 as f64;
        let last = self.last.filter(|last| (0.0..PAUSE).contains(&(time - last.time)));
        if last.is_none() {
            *self = Self::new();
        }
        let number = last.map_or(0.0, |last| last.number + steps);
        let mark = Mark { number, time };
        self.last = Some(mark);
        if self.next_hull.first().is_some_and(|first| time - first.time > WINDOW) {
            self.hull = self.next_hull;
            self.next_hull = Hull::new();
        }
        self.hull.add(mark);
        self.next_hull.add(mark);
        let line = self.hull.closest_line();
        Sending {
            time: line.map_or(time, |(interval, corner)| {
                corner.time + (number - corner.number) * interval
            }),
            interval: line.map(|(interval, _)| interval),
        }
    }
}

impl Hull {
    const fn new() -> Self {
        Self {
            corners: [Mark { number: 0.0, time: 0.0 }; MOST],
            count: 0,
        }
    }

    fn corners(&self) -> &[Mark] {
        self.corners.get(..self.count).unwrap_or_default()
    }

    fn first(&self) -> Option<&Mark> {
        self.corners().first()
    }

    /// Adds the newest message, which is always a corner, and removes those that aren't any more.
    fn add(&mut self, mark: Mark) {
        while let [.., before, last] = self.corners()
            && slope(before, last) >= slope(last, &mark)
        {
            self.count = self.count.saturating_sub(1);
        }
        if self.count == MOST {
            self.corners.rotate_left(1);
            self.count = self.count.saturating_sub(1);
        }
        if let Some(place) = self.corners.get_mut(self.count) {
            *place = mark;
            self.count = self.count.saturating_add(1);
        }
    }

    /// The line below all messages that is closest to them: that through the two corners around the middle one. It gives the
    /// interval, and one of the corners.
    fn closest_line(&self) -> Option<(f64, Mark)> {
        let middle = f64::midpoint(self.first()?.number, self.corners().last()?.number);
        let mut pairs = self.corners().windows(2);
        let [before, after] = pairs.find(|pair| pair.last().is_some_and(|after| after.number >= middle))? else {
            return None;
        };
        Some((slope(before, after), *before))
    }
}

/// The time from one message to the next between these two.
fn slope(before: &Mark, after: &Mark) -> f64 {
    (after.time - before.time) / (after.number - before.number).max(1.0)
}

#[cfg(test)]
mod tests {
    use super::StreamClock;
    use num_traits::ToPrimitive;
    use strapdown::Micros;

    /// The worst errors of the times in microseconds, in the first two seconds and after them. A message is sent each `interval`
    /// microseconds, and comes up to `longest_delay` late, but never before an earlier one. One in `lost` doesn't come.
    fn worst_errors(interval: f64, longest_delay: u32, lost: u32) -> (f64, f64) {
        let mut clock = StreamClock::new();
        let (mut worst, mut last_came, mut steps) = ((0.0_f64, 0.0_f64), 0.0_f64, 0.0);
        for number in 0_u32..5_000 {
            steps += 1.0;
            if number > 0 && number.is_multiple_of(lost) {
                continue;
            }
            let sent = 1e6 + f64::from(number) * interval;
            let delay = f64::from(number.wrapping_mul(2_654_435_761) >> 8) / f64::from(1 << 24);
            last_came = last_came.max(sent + delay * f64::from(longest_delay));
            let found = clock.message(steps, Micros(last_came.to_u64().unwrap())).time;
            steps = 0.0;
            let worst = if sent < 3e6 { &mut worst.0 } else { &mut worst.1 };
            *worst = worst.max((found - sent).abs());
        }
        worst
    }

    #[test]
    fn a_shaky_line_hardly_matters() {
        for interval in [7_920.0, 8_000.0, 8_081.3] {
            let (at_first, later) = worst_errors(interval, 16_000, 1_000_000);
            assert!(
                at_first < 16_001.0 && later < 1_500.0,
                "{interval}: {at_first} us, {later} us"
            );
        }
    }

    #[test]
    fn a_good_line_gives_good_times_at_once() {
        let (at_first, later) = worst_errors(8_000.0, 0, 1_000_000);
        assert!(at_first < 2.0 && later < 2.0, "{at_first} us, {later} us");
    }

    #[test]
    fn lost_messages_are_counted() {
        let (_, later) = worst_errors(8_000.0, 16_000, 7);
        assert!(later < 1_500.0, "{later} us");
    }

    #[test]
    fn a_pause_starts_the_clock_anew() {
        let mut clock = StreamClock::new();
        for time in (1_000_000_u64..4_000_000).step_by(8_000) {
            clock.message(1.0, Micros(time));
        }
        assert!((clock.message(1.0, Micros(9_000_000)).time - 9e6).abs() < 1e-9);
    }
}
