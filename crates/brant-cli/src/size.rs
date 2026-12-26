//! How large something was over a flight or a drive.

/// How large something was over a time.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Size<Q> {
    /// The root of the mean square.
    pub rms: Q,
    /// The largest value, without its sign.
    pub largest: Q,
}

/// Adds up numbers for a [`Size`].
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct SizeTotal {
    count: f64,
    squares: f64,
    largest: f64,
}

impl SizeTotal {
    pub(crate) fn add(&mut self, number: f64) {
        self.count += 1.0;
        self.squares += number * number;
        self.largest = self.largest.max(number.abs());
    }

    pub(crate) fn rms(&self) -> f64 {
        (self.squares / self.count).sqrt()
    }

    /// As [`size`](Self::size), or `None` if there were no numbers.
    pub(crate) fn any_size<Q>(&self, unit: impl Fn(f64) -> Q) -> Option<Size<Q>> {
        (self.count > 0.0).then(|| self.size(unit))
    }

    /// The size of numbers that `unit` gives their unit.
    pub(crate) fn size<Q>(&self, unit: impl Fn(f64) -> Q) -> Size<Q> {
        Size {
            rms: unit(self.rms()),
            largest: unit(self.largest),
        }
    }
}
