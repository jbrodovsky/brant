//! Finds the size of a robot's wheels, and how far apart they are, from a short test drive.

use core::f64::consts::TAU;

use strapdown::uom::si::angle::radian;
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length::meter;
use strapdown::{DifferentialDrive, NavError, WheelTicks};

/// Fewer counts than this don't show a size to better than a percent.
const FEWEST: f64 = 200.0;

/// A test drive in two parts: straight ahead, and turning on the spot. A tape measure and a mark on the floor are enough.
///
/// The longer both are, the better: 5 mm on 2 m are 0.25 %. This finds one size for both wheels. If the robot curves on a straight
/// way, they aren't the same, and this doesn't show it.
///
/// # Examples
///
/// ```
/// use brant_drivers::wheels::TestDrive;
/// use strapdown::uom::si::angle::revolution;
/// use strapdown::WheelTicks;
/// use strapdown::uom::si::angular_velocity::radian_per_second;
/// use strapdown::uom::si::f64::{Angle, AngularVelocity, Length, Velocity};
/// use strapdown::uom::si::length::meter;
/// use strapdown::uom::si::velocity::meter_per_second;
///
/// let wheels = TestDrive {
///     ticks_per_turn: 4096,
///     // What both wheels counted on the straight way, and its length by the tape measure.
///     straight: WheelTicks { left: 39_510, right: 39_510 },
///     distance: Length::new::<meter>(2.0),
///     // What they counted while the robot turned to the right, and how far it turned.
///     spin: WheelTicks { left: 49_650, right: -49_650 },
///     turned: Angle::new::<revolution>(5.0),
/// }
/// .wheels()?;
/// // The radius is 33 mm: at 1 m/s, a wheel turns by 1 / 0.033 radians in a second.
/// let rates = wheels.wheel_rates(Velocity::new::<meter_per_second>(1.0), AngularVelocity::default());
/// assert!((rates.left.get::<radian_per_second>() * 0.033 - 1.0).abs() < 1e-3);
/// # Ok::<(), strapdown::NavError>(())
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TestDrive {
    /// How many ticks a whole turn of the wheel has.
    pub ticks_per_turn: u32,
    /// How far each counter went on the straight way.
    pub straight: WheelTicks,
    /// How long that way was.
    pub distance: Length,
    /// How far each counter went while the robot turned on the spot.
    pub spin: WheelTicks,
    /// By how much the robot turned, positive to the right.
    pub turned: Angle,
}

impl TestDrive {
    /// The wheels that fit to this drive.
    ///
    /// # Errors
    ///
    /// Returns [`NavError::Invalid`] if one of the two parts was too short, or not what it should be: straight ahead, or a turn
    /// to the side that is stated. Returns [`NavError::NonFinite`] if the distance or the angle isn't finite.
    pub fn wheels(&self) -> Result<DifferentialDrive, NavError> {
        let ahead = f64::midpoint(f64::from(self.straight.left), f64::from(self.straight.right));
        let aside = f64::midpoint(f64::from(self.spin.left), -f64::from(self.spin.right));
        let turned = self.turned.get::<radian>();
        check(ahead >= FEWEST, "test drive: less than 200 counts straight ahead")?;
        check(
            aside.abs() >= FEWEST,
            "test drive: less than 200 counts while turning on the spot",
        )?;
        check(
            aside.signum() == turned.signum(),
            "test drive: the wheels turned the robot to the other side",
        )?;
        let per_tick = self.distance.get::<meter>() / ahead;
        let radius = per_tick * f64::from(self.ticks_per_turn) / TAU;
        let track_width = 2.0 * aside * per_tick / turned;
        DifferentialDrive::new(Length::new::<meter>(radius), Length::new::<meter>(track_width))
    }
}

const fn check(is_right: bool, what: &'static str) -> Result<(), NavError> {
    if is_right {
        Ok(())
    } else {
        Err(NavError::Invalid { what })
    }
}

#[cfg(test)]
mod tests {
    use super::TestDrive;
    use strapdown::uom::si::angle::revolution;
    use strapdown::uom::si::f64::{Angle, Length};
    use strapdown::uom::si::length::meter;
    use strapdown::{DifferentialDrive, WheelTicks};

    fn drive() -> TestDrive {
        TestDrive {
            ticks_per_turn: 1_000,
            straight: WheelTicks {
                left: 5_000,
                right: 5_000,
            },
            distance: Length::new::<meter>(core::f64::consts::PI),
            spin: WheelTicks {
                left: -10_000,
                right: 10_000,
            },
            turned: Angle::new::<revolution>(-10.0),
        }
    }

    /// Five turns of a wheel for pi metres, and one of the robot for each of the wheels: they are 0.2 m apart.
    #[test]
    fn finds_the_wheels() {
        let expected = DifferentialDrive::new(Length::new::<meter>(0.1), Length::new::<meter>(0.2)).unwrap();
        let found = std::format!("{:?}", drive().wheels().unwrap());
        assert_eq!(found, std::format!("{expected:?}"));
    }

    #[test]
    fn refuses_a_drive_that_shows_nothing() {
        let mut to_the_other_side = drive();
        to_the_other_side.turned = -to_the_other_side.turned;
        let mut too_short = drive();
        too_short.straight = WheelTicks { left: 100, right: 100 };
        let mut no_spin = drive();
        no_spin.spin = no_spin.straight;
        let mut no_distance = drive();
        no_distance.distance = Length::default();
        for wrong in [to_the_other_side, too_short, no_spin, no_distance] {
            assert!(wrong.wheels().is_err(), "{wrong:?}");
        }
    }
}
