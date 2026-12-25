//! Flights whose GNSS fixes come 200 ms late, as those of a real receiver do.

use std::path::Path;

use brant_cli::config::{FlightConfig, LateMeasurements};
use brant_cli::fly::{self, BadEnd, FlightError, FlightSummary};
use strapdown::MeasurementKind;

use crate::common::folder;

/// Flies `examples/<name>.toml` with fixes that come `delay_s` late.
fn fly_example(name: &str, delay_s: f64, late_measurements: LateMeasurements) -> Result<FlightSummary, FlightError> {
    let repository = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let mut config = FlightConfig::read(&repository.join(format!("examples/{name}.toml"))).unwrap();
    if let Some(mission) = &mut config.mission {
        mission.file = repository.join(&mission.file);
    }
    config.source.sensors.gnss_delay_s = delay_s;
    config.estimator.late_measurements = late_measurements;
    let name = name.replace('/', "_");
    config.output.folder = folder(&format!("late_{name}_{delay_s}_{late_measurements:?}"));
    fly::run(&config)
}

/// How many positions of the receiver were fused, and how many weren't used.
fn positions(summary: &FlightSummary) -> (usize, usize) {
    let measurements = summary.measurements.iter();
    let mut positions = measurements.filter(|measurement| measurement.kind == MeasurementKind::GnssPosition);
    let counts = positions.next().unwrap().counts;
    (counts.accepted, counts.unused)
}

/// The same flight with fixes on time is the measure.
#[test]
fn a_vehicle_flies_as_well_as_with_fixes_on_time() {
    for example in ["multirotor", "fixed-wing"] {
        let on_time = fly_example(example, 0.0, LateMeasurements::Unused).unwrap();
        for late_measurements in [LateMeasurements::Rollback, LateMeasurements::DelayedHorizon] {
            let late = fly_example(example, 0.2, late_measurements).unwrap();
            let (accepted, unused) = positions(&late);
            assert!(accepted > 100 && unused == 0, "{example}: {late}");
            assert!(late.failures.is_empty(), "{example}: {late}");
            assert!(
                late.position_error.size.rms < 1.1 * on_time.position_error.size.rms,
                "{example}: {on_time}\n{late}"
            );
            assert!(
                late.velocity_error.size.rms < 1.2 * on_time.velocity_error.size.rms,
                "{example}: {on_time}\n{late}"
            );
            for (leg, usual) in late.legs.iter().zip(&on_time.legs) {
                assert!(
                    leg.distance.rms < 1.2 * usual.distance.rms,
                    "{example}: {on_time}\n{late}"
                );
            }
        }
    }
}

/// From the ground to the ground, with 30 s without GNSS on the way. Only the fix from before the vehicle was armed is
/// too old for its estimator.
#[test]
fn a_mission_is_flown_to_its_end() {
    for example in ["demo/multirotor", "demo/fixed-wing"] {
        for late_measurements in [LateMeasurements::Rollback, LateMeasurements::DelayedHorizon] {
            let late = fly_example(example, 0.2, late_measurements).unwrap();
            let (accepted, unused) = positions(&late);
            assert!(accepted > 200 && unused <= 1, "{example}: {late}");
            assert!(late.failures.is_empty(), "{example}: {late}");
        }
    }
}

/// An estimator that isn't told what to do with late fixes has no GNSS. The vehicle notices that on the ground, and stays
/// there.
#[test]
fn a_mission_without_a_use_for_late_fixes_does_not_take_off() {
    for example in ["demo/multirotor", "demo/fixed-wing"] {
        let error = fly_example(example, 0.2, LateMeasurements::Unused).unwrap_err();
        let message = error.to_string();
        let FlightError::EndedBadly { summary, cause, .. } = error else {
            panic!("{message}");
        };
        assert!(matches!(cause, BadEnd::GaveUp), "{cause:?}");
        let (accepted, unused) = positions(&summary);
        assert!(accepted == 0 && unused > 0, "{summary}");
    }
}
