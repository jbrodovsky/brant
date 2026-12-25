//! One number over time.

/// A time from a start to an end, in seconds.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Span {
    /// The start.
    pub start: f64,
    /// The end.
    pub end: f64,
}

impl Span {
    /// How long it is, in seconds.
    pub fn duration(&self) -> f64 {
        self.end - self.start
    }

    /// Whether `time` is in it.
    pub fn contains(&self, time: f64) -> bool {
        (self.start..=self.end).contains(&time)
    }
}

/// Whether `time` is in any of `spans`.
pub fn is_within(spans: &[Span], time: f64) -> bool {
    spans.iter().any(|span| span.contains(time))
}

/// A number over time, in the order of time. Both are finite, and there are as many of one as of the other.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Series {
    times: Vec<f64>,
    numbers: Vec<f64>,
}

impl FromIterator<(f64, f64)> for Series {
    /// The pairs of a time in seconds and a number, which are put in the order of time. A pair that isn't finite is left
    /// out.
    fn from_iter<I: IntoIterator<Item = (f64, f64)>>(pairs: I) -> Self {
        let mut pairs: Vec<(f64, f64)> = pairs
            .into_iter()
            .filter(|(time, number)| time.is_finite() && number.is_finite())
            .collect();
        if !pairs.is_sorted_by(|(one, _), (other, _)| one <= other) {
            pairs.sort_by(|(one, _), (other, _)| one.total_cmp(other));
        }
        let (times, numbers) = pairs.into_iter().unzip();
        Self { times, numbers }
    }
}

impl Series {
    /// No numbers.
    pub const fn new() -> Self {
        Self {
            times: Vec::new(),
            numbers: Vec::new(),
        }
    }

    /// The times, in seconds.
    pub fn times(&self) -> &[f64] {
        &self.times
    }

    /// The numbers.
    pub fn numbers(&self) -> &[f64] {
        &self.numbers
    }

    /// Each time with its number.
    pub fn points(&self) -> impl DoubleEndedIterator<Item = (f64, f64)> + '_ {
        self.times.iter().copied().zip(self.numbers.iter().copied())
    }

    /// How many numbers there are.
    pub const fn len(&self) -> usize {
        self.times.len()
    }

    /// Whether there are none.
    pub const fn is_empty(&self) -> bool {
        self.times.is_empty()
    }

    /// The part of it that is in any of `spans`.
    #[must_use]
    pub fn during(&self, spans: &[Span]) -> Self {
        self.points().filter(|(time, _)| is_within(spans, *time)).collect()
    }

    /// Without the numbers that only repeat the one before them. A log often holds a measurement for longer than until
    /// the next one is due.
    #[must_use]
    pub fn without_repeats(&self) -> Self {
        let mut last = None;
        self.points()
            .filter(|(_, number)| last.replace(number.to_bits()) != Some(number.to_bits()))
            .collect()
    }

    /// The number at `time`, or else on a straight line between its neighbours. `None` before the first and after the
    /// last, and if the neighbours are further apart than `reach` seconds.
    pub fn at(&self, time: f64, reach: f64) -> Option<f64> {
        let after = self.times.partition_point(|other| *other < time);
        let next = (*self.times.get(after)?, *self.numbers.get(after)?);
        if next.0 <= time {
            return Some(next.1);
        }
        let before = after.checked_sub(1)?;
        let last = (*self.times.get(before)?, *self.numbers.get(before)?);
        let apart = next.0 - last.0;
        if apart > reach {
            return None;
        }
        Some(last.1 + (time - last.0) / apart * (next.1 - last.1))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ramp() -> Series {
        [(0.0, 0.0), (1.0, 10.0), (2.0, f64::NAN), (5.0, 50.0)]
            .into_iter()
            .collect()
    }

    #[test]
    fn what_is_not_finite_is_left_out() {
        assert_eq!(ramp().times(), [0.0, 1.0, 5.0]);
        assert_eq!(ramp().len(), 3);
        assert!(!ramp().is_empty());
    }

    #[test]
    fn times_are_put_in_order() {
        let mixed: Series = [(2.0, 20.0), (1.0, 10.0)].into_iter().collect();
        assert_eq!(mixed.numbers(), [10.0, 20.0]);
    }

    #[test]
    fn a_number_between_two_is_on_the_line() {
        assert_eq!(ramp().at(0.5, 2.0), Some(5.0));
        assert_eq!(ramp().at(0.0, 2.0), Some(0.0));
        assert_eq!(ramp().at(5.0, 10.0), Some(50.0));
        assert_eq!(ramp().at(3.0, 2.0), None, "the neighbours are 4 s apart");
        assert_eq!(ramp().at(5.0, 2.0), Some(50.0), "it is there itself");
        assert_eq!(ramp().at(6.0, 2.0), None);
        assert_eq!(ramp().at(-1.0, 2.0), None);
    }

    #[test]
    fn a_part_and_repeats() {
        let spans = [Span { start: 0.5, end: 2.0 }];
        assert_eq!(ramp().during(&spans).numbers(), [10.0]);
        assert!((spans[0].duration() - 1.5).abs() < 1e-12);
        let held: Series = [(0.0, 1.0), (1.0, 1.0), (2.0, 2.0), (3.0, 1.0)].into_iter().collect();
        assert_eq!(held.without_repeats().times(), [0.0, 2.0, 3.0]);
    }
}
