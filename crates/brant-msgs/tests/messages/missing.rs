//! What an alignment lacks, from the types of `strapdown` to those of the line.

use brant_msgs::message;
use strapdown::units::degree_per_hour;
use strapdown::uom::si::f64::{Acceleration, Angle, AngularVelocity, Length, MagneticFluxDensity, Velocity};
use strapdown::uom::si::{acceleration, angle, angular_velocity, length, magnetic_flux_density, velocity};
use strapdown::{ExcessNoise, HiddenMovement, ImuId, ImuTrouble, Micros, Missing, Movement, SensorProblem, SourceId};

use crate::samples;

fn degrees(number: f64) -> Angle {
    Angle::new::<angle::degree>(number)
}

fn meters(number: f64) -> Length {
    Length::new::<length::meter>(number)
}

/// Every reason of an alignment.
fn all_missing() -> Vec<Missing> {
    let microteslas = MagneticFluxDensity::new::<magnetic_flux_density::microtesla>;
    let turn = AngularVelocity::new::<angular_velocity::degree_per_second>;
    let push = Acceleration::new::<acceleration::meter_per_second_squared>;
    let movements = [
        HiddenMovement::Speed(Velocity::new::<velocity::meter_per_second>(1.23)),
        HiddenMovement::Tilt(degrees(4.56)),
        HiddenMovement::Distance(meters(78.9)),
        HiddenMovement::FieldChange(microteslas(-10.11)),
        HiddenMovement::Turn(degrees(12.13)),
    ];
    let problems = [
        SensorProblem::Silent,
        SensorProblem::HeardFor(Micros(3_000_000)),
        SensorProblem::Disagrees(meters(40.4)),
        SensorProblem::DisagreesOnHeading(degrees(25.6)),
        SensorProblem::DisagreesOnVelocity(Velocity::new::<velocity::meter_per_second>(3.45)),
    ];
    let time = |after| Missing::Time {
        stood: Micros(7_654_321),
        after,
    };
    let mut all = vec![
        Missing::ImuData,
        Missing::Moving(Movement {
            accel_spread: push(0.123),
            accel_offset: push(4.567),
            gyro_spread: turn(8.912),
            gyro_mean: turn(3.456),
        }),
        Missing::ImuSilent {
            since: Micros(12_345_678),
        },
        time(None),
        Missing::MagneticModel,
        Missing::RestartUncertainty,
        Missing::FieldTooWeak { sigma: degrees(41.0) },
        Missing::MagBiasTooLarge { sigma: degrees(23.0) },
        Missing::Disturbed {
            horizontal: microteslas(3.25),
            vertical: microteslas(-2.72),
        },
    ];
    all.extend(movements.map(|movement| time(Some(movement))));
    all.extend(movements.map(Missing::HiddenMovement));
    all.extend(problems.map(Missing::Fixes));
    all.extend(problems.map(|problem| Missing::Positions {
        source: SourceId(7),
        problem,
    }));
    all.extend(problems.map(Missing::BaroSamples));
    all.extend(problems.map(Missing::MagSamples));
    all.extend(problems.map(|problem| Missing::Headings {
        source: SourceId(7),
        problem,
    }));
    all.push(Missing::HeadingTooUncertain {
        source: SourceId(7),
        sigma: degrees(34.0),
    });
    all.extend([ImuTrouble::Silent, ImuTrouble::Disagrees].map(|trouble| Missing::Imu { imu: ImuId(2), trouble }));
    all.push(Missing::TooNoisy(ExcessNoise { accel: 1.0, gyro: 7.5 }));
    all.push(Missing::Velocities);
    all.extend(problems.map(Missing::Carrier));
    all.push(Missing::GyroTooCoarse { sigma: degrees(91.0) });
    all.push(Missing::NotTheEarthRate {
        horizontal: AngularVelocity::new::<degree_per_hour>(40.6),
        vertical: AngularVelocity::new::<degree_per_hour>(-3.7),
    });
    all.push(Missing::HeadingHidden { sigma: degrees(103.0) });
    all
}

#[test]
fn what_an_alignment_lacks_reads_the_same_on_the_other_side() {
    let all = all_missing();
    // Those of the samples are all that the line knows, and one of them is `Other`.
    assert_eq!(all.len() + 1, samples::all_missing().len());
    for missing in all {
        assert_eq!(message::Missing::from(missing).to_string(), missing.to_string());
    }
    let unknown = message::Missing::Other.to_string();
    assert_eq!(
        unknown,
        "something is missing that this version of the protocol has no word for"
    );
}
