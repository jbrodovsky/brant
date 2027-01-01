//! A start that also says how noisy the IMU is, for the estimator that begins there.

use strapdown::{
    Aligner, Alignment, ExcessNoise, ImuId, InsNoise, Micros, NavError, NavSolution, NotAligned, PositionOrigin,
    SensorEvent, StartState,
};

/// Where a flight begins, and the noise that its estimator should be told.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MeasuredStart {
    /// What the estimator begins with.
    pub state: StartState,
    /// The stated noise, or more if the IMU was measured to be noisier: [`Alignment::noise`]. It belongs to `state`, so give
    /// the estimator the same settings besides it that the alignment had.
    pub noise: InsNoise,
}

impl AsRef<StartState> for MeasuredStart {
    fn as_ref(&self) -> &StartState {
        &self.state
    }
}

/// An [`Alignment`] that finds a [`MeasuredStart`]. Apart from that, it does the same.
///
/// **Use it if the alignment allows
/// [more noise](strapdown::AlignmentConfig::most_noise) than stated.** With the [`Alignment`] itself, a
/// [`Commander`](crate::Commander) can't tell the estimator of the noise, which would then trust the IMU too much.
///
/// **It is for a vehicle with one IMU.** For several there isn't anything like it yet: the start of a
/// [`RedundantAlignment`](strapdown::RedundantAlignment) has no noise in it. Either write an [`Aligner`] of your own around that,
/// which asks its [`noise_of`](strapdown::RedundantAlignment::noise_of) each IMU, or leave
/// [`most_noise`](strapdown::AlignmentConfig::most_noise) at 1.
#[derive(Clone, Debug)]
pub struct MeasuredAlignment(Alignment);

impl From<Alignment> for MeasuredAlignment {
    fn from(alignment: Alignment) -> Self {
        Self(alignment)
    }
}

impl Aligner for MeasuredAlignment {
    type Start = MeasuredStart;

    fn handle(&mut self, event: &SensorEvent) -> Result<(), NavError> {
        self.0.handle(event)
    }

    fn start(&self, now: Micros) -> Result<MeasuredStart, NotAligned> {
        Ok(MeasuredStart {
            state: self.0.start(now)?,
            noise: self.0.noise(),
        })
    }

    fn start_over(&mut self) {
        self.0.start_over();
    }

    fn start_over_after(&mut self, end: &NavSolution) {
        self.0.start_over_after(end);
    }

    fn take_positions_from(&mut self, origin: PositionOrigin) {
        self.0.take_positions_from(origin);
    }

    fn position_from(&self) -> PositionOrigin {
        self.0.position_from()
    }

    fn excess_noise(&self) -> Option<(ImuId, ExcessNoise)> {
        Aligner::excess_noise(&self.0)
    }
}
