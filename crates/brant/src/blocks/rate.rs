//! Blocks that don't run in every step.

/// Says when the blocks of a slower rate are due, and how much time has passed for them.
///
/// [`diagram!`](crate::blocks::diagram) makes one for each `rate`. All rates are due in the first step.
///
/// # Examples
///
/// ```
/// use brant::blocks::Rate;
///
/// let mut rate = Rate::every(3);
/// let mut due = [false; 6];
/// for due in &mut due {
///     *due = rate.is_due();
///     rate.advance(0.01);
/// }
/// assert_eq!(due, [true, false, false, true, false, false]);
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Rate {
    every: u32,
    /// How many steps ago the rate was last due.
    since: u32,
    /// The time of these steps, in seconds. `None` before the first one.
    elapsed: Option<f64>,
}

impl Rate {
    /// A rate that is due every `every` steps. Zero counts as one.
    #[must_use]
    pub const fn every(every: u32) -> Self {
        Self {
            every: if every == 0 { 1 } else { every },
            since: 0,
            elapsed: None,
        }
    }

    /// Whether the rate is due in this step.
    #[must_use]
    pub const fn is_due(&self) -> bool {
        self.since == 0
    }

    /// The time in seconds since the rate was last due, where `time_step` is the time since the last step.
    ///
    /// In the first step nothing came before, and the answer is what it will be if all steps are this long.
    #[must_use]
    pub fn time_step(&self, time_step: f64) -> f64 {
        self.elapsed
            .map_or_else(|| time_step * f64::from(self.every), |elapsed| elapsed + time_step)
    }

    /// Goes on to the next step.
    pub fn advance(&mut self, time_step: f64) {
        self.elapsed = Some(if self.is_due() { 0.0 } else { self.time_step(time_step) });
        self.since = self.since.saturating_add(1);
        if self.since >= self.every {
            self.since = 0;
        }
    }

    /// Goes back to the start.
    pub const fn reset(&mut self) {
        *self = Self::every(self.every);
    }
}

/// A measurement that came through a `keep`, for a block at a slower rate.
///
/// Its age matters to a filter: it says that the measurement is of now, while the vehicle has moved on since. If the
/// block runs often enough for that not to matter, [`without_age`] takes the age off.
///
/// The wire has to carry an `Option<T>`, and `T` has to be [`Copy`], since the diagram remembers it from one step to the next. A
/// `Vec` isn't, so take what the slow block needs out of it with a `function` first, such as an array.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Kept<T> {
    /// The measurement.
    pub value: T,
    /// How long ago it came, in seconds. Zero if it came in this step.
    pub age: f64,
}

/// Takes the age off a [`Kept`] measurement, for a block that doesn't ask for it.
///
/// # Examples
///
/// ```
/// use brant::blocks::{Kept, without_age};
///
/// assert_eq!(without_age(Some(Kept { value: 5.0, age: 0.02 })), Some(5.0));
/// assert_eq!(without_age::<f64>(None), None);
/// ```
#[must_use]
pub fn without_age<T>(kept: Option<Kept<T>>) -> Option<T> {
    let Kept { value, .. } = kept?;
    Some(value)
}

/// What can go through a `keep`. It is only there for the message.
#[doc(hidden)]
#[diagnostic::on_unimplemented(
    message = "`keep` takes an `Option` of something that is `Copy`, but this wire carries a `{Self}`",
    label = "this isn't a measurement that comes now and then",
    note = "`sample` takes what is on the wire at the moment"
)]
pub trait Keepable {}

impl<T: Copy> Keepable for Option<T> {}

/// What a diagram keeps for a wire with a `keep`. `S` is the type of its signal, an `Option`.
#[doc(hidden)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Keeper<S: Keepable> {
    last: S,
    /// How old it was in the last step.
    age: f64,
}

impl<T: Copy> Keeper<Option<T>> {
    /// Nothing came yet.
    #[must_use]
    pub const fn new() -> Self {
        Self { last: None, age: 0.0 }
    }

    /// What there is for the slower block now. `signal` is what is on the wire, and `is_new` whether its source ran.
    #[must_use]
    pub fn kept(&self, signal: Option<T>, is_new: bool, time_step: f64) -> Option<Kept<T>> {
        let new = signal.filter(|_| is_new).map(|value| Kept { value, age: 0.0 });
        let age = self.age + time_step;
        new.or_else(|| self.last.map(|value| Kept { value, age }))
    }

    /// Goes on to the next step. If the slower block `has_run`, nothing is left for the next time.
    pub fn advance(&mut self, signal: Option<T>, is_new: bool, has_run: bool, time_step: f64) {
        let kept = self.kept(signal, is_new, time_step).filter(|_| !has_run);
        self.age = kept.as_ref().map_or(0.0, |kept| kept.age);
        self.last = without_age(kept);
    }
}

impl<T: Copy> Default for Keeper<Option<T>> {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::Rate;
    use std::vec::Vec;

    /// The time steps that a block of this rate gets.
    fn time_steps(every: u32, steps: &[f64]) -> Vec<f64> {
        let mut rate = Rate::every(every);
        let mut seen = Vec::new();
        for step in steps {
            if rate.is_due() {
                seen.push(rate.time_step(*step));
            }
            rate.advance(*step);
        }
        seen
    }

    #[test]
    fn a_slow_block_gets_all_the_time_that_has_passed() {
        assert_eq!(time_steps(2, &[0.25; 5]), [0.5, 0.5, 0.5]);
        // The steps between are not all as long.
        assert_eq!(time_steps(2, &[0.25, 0.5, 0.25, 1.0, 0.125]), [0.5, 0.75, 1.125]);
    }

    #[test]
    fn a_rate_of_one_is_every_step() {
        assert_eq!(time_steps(1, &[0.25, 0.5]), [0.25, 0.5]);
        assert_eq!(Rate::every(0), Rate::every(1));
    }

    #[test]
    fn a_reset_makes_it_due() {
        let mut rate = Rate::every(3);
        rate.advance(0.1);
        assert!(!rate.is_due());
        rate.reset();
        assert_eq!(rate, Rate::every(3));
    }
}
