//! An estimator with fixed gains: the simplest one that a multirotor can fly a mission on.
//!
//! It adds up what the IMU measures, and with each measurement it takes back a fixed part of the difference. It has no
//! covariance to calculate, so it says how good it is from what was tried and from how long it has been without a fix.

use brant_flight::strapdown::nalgebra::{UnitQuaternion, Vector3};
use brant_flight::strapdown::uom::si::f64::{Length, Time};
use brant_flight::strapdown::uom::si::{angle, length, time, velocity};
use brant_flight::strapdown::{
    BaroSample, Covariance, Ecef, Estimator, FixVelocity, Geodetic, GnssFix, ImuIncrement, MagModel, MagSample,
    MagneticField, MeasurementKind, MeasurementReport, Micros, Motion, NavError, NavSolution, NavState19, Ned, Outcome,
    Rot, RotationVector, SensorEvent, SensorSample, StartState, Vec3, mechanize, pressure_height,
};

// The part of a difference that each measurement takes back.
const POSITION_GAIN: f64 = 0.3;
const VELOCITY_GAIN: f64 = 0.5;
const HEIGHT_GAIN: f64 = 0.05;
/// How much faster the vehicle has to climb if it is too low, in m/s for each metre.
const CLIMB_GAIN: f64 = 0.015;
const BARO_BIAS_GAIN: f64 = 0.02;
const HEADING_GAIN: f64 = 0.05;
/// How far a wrong velocity tilts the vehicle, in radians for each m/s: a tenth of what would explain it in a second.
const TILT_GAIN: f64 = 0.1 / 9.81;
/// How much of each turn that is taken back is put down to the gyroscope's bias, in rad/s for each radian.
const GYRO_BIAS_GAIN: f64 = 0.02;

// --8<-- [start:estimator]
/// An estimator with fixed gains.
pub struct Observer {
    /// The time at which the IMU data end.
    time: Micros,
    state: NavState19<f64>,
    /// The newest IMU sample.
    previous: Option<ImuIncrement>,
    last_fix: Micros,
    magnetic_field: Vec3<Ned, MagneticField>,
}

impl Estimator for Observer {
    fn handle(&mut self, event: &SensorEvent, report: &mut dyn FnMut(MeasurementReport)) -> Result<(), NavError> {
        let time = event.measured_at;
        match &event.sample {
            SensorSample::Imu(sample) => self.move_on(time, sample)?,
            SensorSample::ImuGap { until } => self.bridge(time, *until)?,
            SensorSample::Gnss(fix) => {
                self.use_fix(time, fix)?;
                report(used(time, MeasurementKind::GnssPosition, 3));
                if matches!(fix.velocity, FixVelocity::Full { .. }) {
                    report(used(time, MeasurementKind::GnssVelocity, 3));
                }
            }
            SensorSample::Baro(sample) => {
                self.use_pressure(sample)?;
                report(used(time, MeasurementKind::BaroHeight, 1));
            }
            SensorSample::Mag(sample) => {
                self.use_field(sample)?;
                report(used(time, MeasurementKind::MagHeading, 1));
            }
            _ => {}
        }
        Ok(())
    }

    fn solution(&self) -> NavSolution {
        let [position, velocity] = self.deviations();
        NavSolution {
            time: self.time,
            position: self.state.position,
            velocity: self.state.velocity,
            attitude: self.state.attitude,
            accel_bias: self.state.accel_bias(),
            gyro_bias: self.state.gyro_bias(),
            position_covariance: Covariance::from_standard_deviations::<length::meter>([position, position, 1.0]),
            velocity_covariance: Covariance::from_standard_deviations::<velocity::meter_per_second>([velocity; 3]),
            attitude_covariance: Covariance::from_standard_deviations::<angle::degree>([0.5, 0.5, 3.0]),
        }
    }
}
// --8<-- [end:estimator]

/// Checks that `numbers` has no NaN and no infinity: a single one would stay in the solution for good. An error calls them
/// `what`.
fn check_finite(numbers: &Vector3<f64>, what: &'static str) -> Result<(), NavError> {
    if numbers.iter().all(|number| number.is_finite()) {
        Ok(())
    } else {
        Err(NavError::NonFinite { what })
    }
}

/// Checks that an IMU sample is one. To bridge a gap, the observer divides by the time that the last one took.
fn check_imu(sample: &ImuIncrement) -> Result<(), NavError> {
    if sample.interval == Micros(0) {
        return Err(NavError::Invalid { what: "IMU interval" });
    }
    check_finite(sample.angle.si(), "IMU angle")?;
    check_finite(sample.velocity.si(), "IMU velocity")
}

/// The report on a measurement that was used. There is no gate, so none is rejected.
const fn used(measured_at: Micros, kind: MeasurementKind, degrees_of_freedom: u8) -> MeasurementReport {
    MeasurementReport {
        measured_at,
        kind,
        nis: None,
        degrees_of_freedom,
        outcome: Outcome::Accepted,
    }
}

impl Observer {
    /// Starts from what the vehicle found out while it stood still.
    pub fn new(start: &StartState, magnetic_field: Vec3<Ned, MagneticField>) -> Self {
        Self {
            time: start.time,
            state: start.mean(),
            previous: None,
            last_fix: start.time,
            magnetic_field,
        }
    }

    /// The standard deviations of the position and the velocity to the north and to the east, in m and m/s.
    ///
    /// Without a fix, a tilt that is wrong by a third of a degree pushes the solution aside with 0.05 m/s^2.
    fn deviations(&self) -> [f64; 2] {
        let silence = self.time.since(self.last_fix).unwrap_or_default().as_seconds();
        let (position, velocity, push) = (1.0, 0.2, 0.05);
        [
            position + velocity * silence + push * silence * silence / 2.0,
            velocity + push * silence,
        ]
    }

    fn move_on(&mut self, end: Micros, sample: &ImuIncrement) -> Result<(), NavError> {
        check_imu(sample)?;
        let expected = Micros(self.time.0.saturating_add(sample.interval.0));
        if end != expected {
            return Err(NavError::TimeMismatch { expected, found: end });
        }
        self.state = mechanize(&self.state, &Motion::corrected(self.previous.as_ref(), sample));
        self.previous = Some(*sample);
        self.time = end;
        Ok(())
    }

    /// Takes the vehicle to go on moving as in the last sample until the IMU data go on.
    fn bridge(&mut self, from: Micros, until: Micros) -> Result<(), NavError> {
        let expected = self.time;
        let interval = until.since(from).filter(|_| from == expected);
        let interval = interval.ok_or(NavError::TimeMismatch { expected, found: from })?;
        if let Some(last) = self.previous {
            let longer = interval.as_seconds() / last.interval.as_seconds();
            let sample = ImuIncrement {
                angle: last.angle * longer,
                velocity: last.velocity * longer,
                interval,
            };
            self.state = mechanize(&self.state, &Motion::corrected(None, &sample));
        }
        self.time = until;
        Ok(())
    }

    fn use_fix(&mut self, time: Micros, fix: &GnssFix) -> Result<(), NavError> {
        check_finite(fix.position.si(), "GNSS position")?;
        if let FixVelocity::Full { velocity, .. } = &fix.velocity {
            check_finite(velocity.si(), "GNSS velocity")?;
        }
        let place = Geodetic::from_ecef(&self.state.position)?;
        let (to_ecef, to_ned) = (place.ned_to_ecef(), place.ned_to_ecef().inverse());
        // The fix is a little older or newer than the state.
        let age = Time::new::<time::second>(self.time.as_seconds() - time.as_seconds());
        let offset = to_ned * (fix.position + self.state.velocity * age - self.state.position);
        let [north, east, down] = offset.get::<length::meter>().into();
        // The barometer has the height, and the fixes only say how far that is off.
        let correction = Vec3::north_east_down::<length::meter>(POSITION_GAIN * north, POSITION_GAIN * east, 0.0);
        self.state.position = self.state.position + to_ecef * correction;
        let bias = self.state.baro_bias().unwrap_or_default();
        let too_low = Length::new::<length::meter>(-down);
        self.state = self.state.with_baro_bias(bias - BARO_BIAS_GAIN * too_low);

        if let FixVelocity::Full { velocity, .. } = &fix.velocity {
            let offset = *velocity - self.state.velocity;
            self.state.velocity = self.state.velocity + offset * VELOCITY_GAIN;
            // A vehicle that is tilted too little to the north is pushed too little to the north.
            let [north, east, _] = (to_ned * offset).get::<velocity::meter_per_second>().into();
            let turn = Vector3::new(TILT_GAIN * east, -TILT_GAIN * north, 0.0);
            self.turn(to_ecef, turn);
        }
        self.last_fix = time;
        Ok(())
    }

    fn use_pressure(&mut self, sample: &BaroSample) -> Result<(), NavError> {
        let place = Geodetic::from_ecef(&self.state.position)?;
        let measured = pressure_height(sample.pressure)? - self.state.baro_bias().unwrap_or_default();
        let too_low = (measured - place.height()).get::<length::meter>();
        let up = |meters: f64| Vec3::north_east_down::<length::meter>(0.0, 0.0, -meters);
        self.state.position = self.state.position + place.ned_to_ecef() * up(HEIGHT_GAIN * too_low);
        let rise = Vec3::north_east_down::<velocity::meter_per_second>(0.0, 0.0, -CLIMB_GAIN * too_low);
        self.state.velocity = self.state.velocity + place.ned_to_ecef() * rise;
        Ok(())
    }

    fn use_field(&mut self, sample: &MagSample) -> Result<(), NavError> {
        check_finite(sample.field.si(), "magnetometer field")?;
        let place = Geodetic::from_ecef(&self.state.position)?;
        let field = sample.field - self.state.mag_bias().unwrap_or_else(Vec3::zeros);
        let model = MagModel::new(&self.state, self.magnetic_field, sample.sigma)?;
        if let Some(turn) = model.measured_turn(field) {
            let turn = Vector3::new(0.0, 0.0, HEADING_GAIN * turn.radians());
            self.turn(place.ned_to_ecef(), turn);
        }
        Ok(())
    }

    /// Turns the attitude by `turn` about north, east and down, in radians. The gyroscope's bias may be the reason.
    fn turn(&mut self, to_ecef: Rot<Ned, Ecef>, turn: Vector3<f64>) {
        let turn = to_ecef * Vec3::<Ned, RotationVector>::from_si(turn);
        let turn_of_body = self.state.attitude.inverse() * turn;
        let gyro_bias = self.state.gyro_bias() - turn_of_body * GYRO_BIAS_GAIN / Time::new::<time::second>(1.0);
        self.state = self.state.with_biases(self.state.accel_bias(), gyro_bias);
        let turn = UnitQuaternion::from_scaled_axis(*turn.si());
        self.state.attitude = Rot::from_raw(turn * self.state.attitude.raw());
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use brant_examples::x500::{navigation_config, standing};
    use brant_flight::strapdown::uom::si::f64::MagneticFluxDensity;
    use brant_flight::strapdown::uom::si::magnetic_flux_density;

    /// An observer of a vehicle that stands still, from the time zero on.
    fn at_rest() -> Observer {
        let world = standing(1).unwrap();
        let truth = world.state();
        Observer {
            time: Micros(0),
            state: NavState19::new(truth.position, truth.velocity, truth.attitude),
            previous: None,
            last_fix: Micros(0),
            magnetic_field: navigation_config().magnetic_field.unwrap(),
        }
    }

    fn event(measured_at: u64, sample: SensorSample) -> SensorEvent {
        SensorEvent {
            measured_at: Micros(measured_at),
            available_at: Micros(measured_at),
            sample,
        }
    }

    fn resting_increment() -> ImuIncrement {
        ImuIncrement {
            angle: Vec3::zeros(),
            velocity: Vec3::forward_right_down::<velocity::meter_per_second>(0.0, 0.0, -9.81 * 0.004),
            interval: Micros(4_000),
        }
    }

    fn resting_sample() -> SensorSample {
        SensorSample::Imu(resting_increment())
    }

    /// Whoever flies with an estimator relies on this to bridge lost samples.
    #[test]
    fn it_keeps_the_rules_about_imu_data() {
        let mut observer = at_rest();
        let start = observer.solution().position;
        let mut handle = |event| observer.handle(&event, &mut |_| {});
        assert_eq!(handle(event(4_000, resting_sample())), Ok(()));
        let mismatch = |expected, found| {
            Err(NavError::TimeMismatch {
                expected: Micros(expected),
                found: Micros(found),
            })
        };
        assert_eq!(handle(event(104_000, resting_sample())), mismatch(8_000, 104_000));
        let gap = |from| event(from, SensorSample::ImuGap { until: Micros(100_000) });
        assert_eq!(handle(gap(5_000)), mismatch(4_000, 5_000));
        assert_eq!(handle(gap(4_000)), Ok(()));
        assert_eq!(handle(event(104_000, resting_sample())), Ok(()));
        let solution = observer.solution();
        assert_eq!(solution.time, Micros(104_000));
        assert!((solution.position - start).norm() < Length::new::<length::millimeter>(1.0));
    }

    /// After a refused sample, a gap is bridged with the last good one.
    #[test]
    fn it_refuses_what_would_spoil_the_solution_for_good() {
        let mut observer = at_rest();
        let start = observer.solution().position;
        let mut handle = |event| observer.handle(&event, &mut |_| {});
        assert_eq!(handle(event(4_000, resting_sample())), Ok(()));

        let good = resting_increment();
        let of_no_time = ImuIncrement {
            interval: Micros(0),
            ..good
        };
        let endless_turn = ImuIncrement {
            angle: Vec3::from_si(Vector3::new(0.0, f64::INFINITY, 0.0)),
            ..good
        };
        let no_velocity = ImuIncrement {
            velocity: Vec3::from_si(Vector3::new(f64::NAN, 0.0, 0.0)),
            ..good
        };
        let not_finite = |what| Err(NavError::NonFinite { what });
        for (time, sample, expected) in [
            (4_000, of_no_time, Err(NavError::Invalid { what: "IMU interval" })),
            (8_000, endless_turn, not_finite("IMU angle")),
            (8_000, no_velocity, not_finite("IMU velocity")),
        ] {
            assert_eq!(handle(event(time, SensorSample::Imu(sample))), expected);
        }
        let field = MagSample {
            field: Vec3::from_si(Vector3::new(f64::NAN, 0.0, 0.0)),
            sigma: MagneticFluxDensity::new::<magnetic_flux_density::microtesla>(1.0),
        };
        let refused = handle(event(4_000, SensorSample::Mag(field)));
        assert_eq!(refused, not_finite("magnetometer field"));

        let gap = SensorSample::ImuGap { until: Micros(100_000) };
        assert_eq!(handle(event(4_000, gap)), Ok(()));
        let solution = observer.solution();
        assert_eq!(solution.time, Micros(100_000));
        assert!((solution.position - start).norm() < Length::new::<length::millimeter>(1.0));
    }
}
