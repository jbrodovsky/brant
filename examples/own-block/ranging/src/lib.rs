//! Distances to beacons from a radio that measures all of them too long by the same amount.
//!
//! The delay in the antenna of an ultra-wideband radio does that. It differs from one radio to the next, so the filter gets a state for
//! it, and finds it out during the flight. [`RangeOffset`] is the block with that state, and [`Range`] the measurement that shows it.
//!
//! The same code runs on the desktop, on a companion computer and on a microcontroller: [`navigation`] makes the INS of a vehicle.

#![no_std]

use strapdown::estimate::FilterError;
use strapdown::estimate::covariance::Dense;
use strapdown::estimate::filter::{Filter, InflateObserved, Update};
use strapdown::estimate::gaussian::{Ekf, GaussianReport};
use strapdown::estimate::model::{GaussianMeasurement, LinearizeMeasurement, MeasurementModel};
use strapdown::nalgebra::{Const, Matrix1, SMatrix, Vector1, Vector3};
use strapdown::uom::si::f64::Time;
use strapdown::{
    BlockSigmas, CustomMeasurement, CustomSample, CustomUpdate, Ecef, Fused, Ins, InsConfig, MeasurementKind, NavError,
    NavState, OutsideBlock, OutsideStates, Position, SourceId, StartState, Vec3, WithOutside, blocks,
};

/// The radio, as a source of measurements.
pub const RADIO: SourceId = SourceId(20);

// --8<-- [start:block]
/// How much too long the radio measures every distance. It hardly changes in a flight.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "config", derive(serde::Deserialize), serde(default, deny_unknown_fields))]
pub struct RangeOffset {
    /// How far off a radio is that nobody has calibrated, as a standard deviation in metres.
    pub start_m: f64,
    /// How far it wanders in a second, in metres.
    pub walk_m_per_sqrt_s: f64,
}

impl Default for RangeOffset {
    fn default() -> Self {
        Self {
            start_m: 5.0,
            walk_m_per_sqrt_s: 0.001,
        }
    }
}

impl OutsideBlock<1> for RangeOffset {
    const STATES: &'static OutsideStates = &OutsideStates {
        name: "range offset",
        states: &[("offset", "m")],
    };

    fn start_covariance(&self) -> Matrix1<f64> {
        Matrix1::new(self.start_m * self.start_m)
    }

    fn process_noise(&self, interval: Time) -> Matrix1<f64> {
        Matrix1::new(self.walk_m_per_sqrt_s * self.walk_m_per_sqrt_s * interval.value)
    }
}
// --8<-- [end:block]

// --8<-- [start:config]
/// What a config needs besides: the measurement that shows the state, and what else changes it.
#[cfg(feature = "config")]
impl strapdown_cli::replay::OwnBlock<1> for RangeOffset {
    type Measurement = Range;

    const SEEN_WITH: &'static [strapdown::StateBlock] = &[strapdown::StateBlock::Position];
    const SOURCES: &'static [SourceId] = &[RADIO];
}
// --8<-- [end:config]

// --8<-- [start:model]
/// A distance to a beacon.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Range {
    /// Where the beacon is.
    pub beacon: Vec3<Ecef, Position>,
    /// What the radio measured, in metres.
    pub distance_m: f64,
    /// The standard deviation of its noise, in metres.
    pub sigma_m: f64,
}

/// `E`, `N` and `B` say which other states the filter has. The model works with all of them.
impl<const E: usize, const N: usize, const B: u32> MeasurementModel<NavState<f64, E, N, B>> for Range {
    type Z = Vector1<f64>;
}

impl<const E: usize, const N: usize, const B: u32> GaussianMeasurement<NavState<f64, E, N, B>> for Range {
    fn observe(&self, state: &NavState<f64, E, N, B>) -> Vector1<f64> {
        let offset = state.outside::<1>().map_or(0.0, |offset| offset.x);
        Vector1::new((state.position - self.beacon).si().norm() + offset)
    }

    fn measurement_noise(&self, _: &NavState<f64, E, N, B>) -> Matrix1<f64> {
        Matrix1::new(self.sigma_m * self.sigma_m)
    }
}

impl<const E: usize, const N: usize, const B: u32> LinearizeMeasurement<NavState<f64, E, N, B>> for Range {
    /// How the distance changes with each state. The first three are the position, and those of an own block are the last.
    fn observation_jacobian(&self, state: &NavState<f64, E, N, B>) -> Result<SMatrix<f64, 1, N>, FilterError> {
        let away = (state.position - self.beacon).si().normalize();
        let mut jacobian = SMatrix::<f64, 1, N>::zeros();
        jacobian.fixed_view_mut::<1, 3>(0, 0).copy_from(&away.transpose());
        if let (Some(_), Some(last)) = (state.outside::<1>(), jacobian.iter_mut().last()) {
            *last = 1.0;
        }
        Ok(jacobian)
    }
}
// --8<-- [end:model]

// --8<-- [start:sample]
impl Range {
    /// The distance as the numbers of a sensor event, which a log keeps and [`from_sample`](CustomMeasurement::from_sample) reads.
    pub fn sample(&self) -> Option<CustomSample> {
        let [x, y, z] = (*self.beacon.si()).into();
        CustomSample::new(RADIO, &[x, y, z, self.distance_m, self.sigma_m])
    }
}

impl<F> CustomMeasurement<F, f64> for Range
where
    Self: MeasurementModel<F::State, Z = Vector1<f64>>,
    F: Filter + Update<Self, Report = GaussianReport<f64, Const<1>>> + InflateObserved<Self> + Clone,
{
    /// The autopilot counts the distances as a source of positions, so it goes on with them when GNSS is lost.
    fn kind(&self) -> MeasurementKind {
        MeasurementKind::Position(RADIO)
    }

    fn degrees_of_freedom(&self) -> u8 {
        1
    }

    fn check(&self) -> Result<(), NavError> {
        let is_usable = |length: f64| length.is_finite() && length > 0.0;
        if is_usable(self.distance_m) && is_usable(self.sigma_m) {
            return Ok(());
        }
        Err(NavError::Invalid {
            what: "distance to a beacon",
        })
    }

    fn from_sample(sample: &CustomSample) -> Option<Self> {
        let [x, y, z, distance_m, sigma_m] = *sample.values() else {
            return None;
        };
        (sample.source() == RADIO).then_some(Self {
            beacon: Vec3::from_si(Vector3::new(x, y, z)),
            distance_m,
            sigma_m,
        })
    }

    fn fuse(&self, update: CustomUpdate<'_, F, f64>) -> Result<Fused, NavError> {
        update.with(self, &Vector1::new(self.distance_m))
    }
}
// --8<-- [end:sample]

// --8<-- [start:vehicle]
const STATES: u32 = blocks::ACCEL_BIAS | blocks::GYRO_BIAS | blocks::outside(1);

/// The INS of a vehicle with the radio.
pub type Navigation = Ins<WithOutside<Ekf<NavState<f64, 1, 16, STATES>>, RangeOffset, 1>, f64, 1, 16, Range>;

/// Starts it from what the vehicle found out while it stood still.
///
/// # Errors
///
/// Returns a [`NavError`] if a number can't be used.
pub fn navigation(start: &StartState, offset: RangeOffset, config: InsConfig) -> Result<Navigation, NavError> {
    let covariance = start.covariance_with_outside::<f64, _, 1, 16, STATES>(&BlockSigmas::default(), &offset)?;
    let filter = Ekf::new(start.mean_with_blocks(), Dense::new(covariance)?)?;
    Ins::with_custom(WithOutside::new(filter, offset), start.time, config)
}
// --8<-- [end:vehicle]

#[cfg(test)]
mod tests {
    use strapdown::Rot;
    use strapdown::estimate::manifold::Manifold;
    use strapdown::nalgebra::{SVector, UnitQuaternion};

    use super::*;

    type State = NavState<f64, 1, 16, STATES>;

    fn range() -> Range {
        Range {
            beacon: Vec3::from_si(Vector3::new(6_378_237.0, 50.0, -20.0)),
            distance_m: 150.0,
            sigma_m: 0.3,
        }
    }

    fn state() -> State {
        let position = Vec3::from_si(Vector3::new(6_378_137.0, 10.0, 30.0));
        let attitude = Rot::from_raw(UnitQuaternion::identity());
        State::new(position, Vec3::zeros(), attitude)
    }

    #[test]
    fn the_jacobian_is_how_the_distance_changes() {
        let range = range();
        let jacobian = range.observation_jacobian(&state()).unwrap();
        for index in [0, 1, 2, 15] {
            let step = 1e-2;
            let mut change = SVector::<f64, 16>::zeros();
            change[index] = step;
            let changed = state().boxplus(&change);
            let slope = (range.observe(&changed) - range.observe(&state())).x / step;
            assert!(
                (slope - jacobian[index]).abs() < 1e-4,
                "{index}: {slope} {}",
                jacobian[index]
            );
        }
    }

    #[test]
    fn the_numbers_of_a_sample_give_the_distance_again() {
        type Of = WithOutside<Ekf<State>, RangeOffset, 1>;
        let read = <Range as CustomMeasurement<Of, f64>>::from_sample;
        assert_eq!(read(&range().sample().unwrap()), Some(range()));
        let of_another = CustomSample::new(SourceId(1), &[1.0; 5]).unwrap();
        assert_eq!(read(&of_another), None);
    }
}
