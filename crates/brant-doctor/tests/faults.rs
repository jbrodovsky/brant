//! Made-up flights with one thing wrong each. The rule for it has to find it, and no other rule may cry wolf.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use std::path::PathBuf;

use brant_doctor::{Diagnosis, Outcome, Severity, diagnose};
use brant_examples::logs::{Fault, px4_log};
use brant_logs::{Flight, Measurement, Threat, read_flight};

/// Puts the bytes of a log into a file, and reads it.
fn flight(fault: Fault, seed: u64) -> Flight {
    // Two tests at the same time must not share a file.
    let test = std::thread::current().name().unwrap_or_default().to_owned();
    let name = format!("{test}-{fault:?}-{seed}.ulg");
    let path = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(name);
    std::fs::write(&path, px4_log(fault, seed)).unwrap();
    read_flight(&path).unwrap()
}

/// The numbers of the rules that found something, in their order.
fn found(diagnosis: &Diagnosis) -> Vec<usize> {
    let is_found = |outcome: &Outcome| matches!(outcome, Outcome::Found { .. });
    let checks = diagnosis.checks.iter().filter(|check| is_found(&check.outcome));
    checks.map(|check| check.rule).collect()
}

/// Checks that exactly these `rules` find something, for three seeds.
#[track_caller]
fn assert_found(fault: Fault, rules: &[usize]) {
    for seed in 1..=3 {
        let diagnosis = diagnose(&flight(fault, seed));
        let titles: Vec<&str> = diagnosis
            .findings()
            .iter()
            .map(|(_, finding)| finding.title.as_str())
            .collect();
        assert_eq!(found(&diagnosis), rules, "{fault:?} with the seed {seed}: {titles:?}");
    }
}

/// The evidence and the title of what `rule` found first.
fn first(fault: Fault, rule: usize) -> (Severity, String, String) {
    let diagnosis = diagnose(&flight(fault, 1));
    let findings = diagnosis.findings();
    let (_, finding) = findings.iter().find(|(number, _)| *number == rule).unwrap();
    (finding.severity, finding.title.clone(), finding.evidence.clone())
}

#[test]
fn nothing_is_wrong_with_a_good_flight() {
    assert_found(Fault::None, &[]);
    let diagnosis = diagnose(&flight(Fault::None, 1));
    for check in &diagnosis.checks {
        assert!(matches!(check.outcome, Outcome::Clear { .. }), "{check:?}");
    }
    assert_eq!(diagnosis.worst, None);
}

#[test]
fn rule_1_noise() {
    assert_found(Fault::NoisyVelocity, &[1]);
    let (severity, _, evidence) = first(Fault::NoisyVelocity, 1);
    assert_eq!(severity, Severity::Serious);
    assert!(evidence.contains("3.0 times") || evidence.contains("3.1 times") || evidence.contains("2.9 times"));
}

#[test]
fn rule_2_offset() {
    assert_found(Fault::HeightOffset, &[2]);
    let (_, title, evidence) = first(Fault::HeightOffset, 2);
    assert_eq!(title, "The estimator's barometer height is always off to the same side");
    assert!(
        evidence.contains("+1.0 standard deviations, which is 0.98 m"),
        "{evidence}"
    );
}

#[test]
fn rule_3_memory() {
    assert_found(Fault::SwingingPosition, &[3]);
    assert_eq!(first(Fault::SwingingPosition, 3).0, Severity::Note);
}

#[test]
fn rule_4_refusals_with_the_reset_that_follows() {
    assert_found(Fault::GnssJump, &[4, 5, 12]);
    let (severity, _, evidence) = first(Fault::GnssJump, 4);
    assert_eq!(severity, Severity::Serious);
    assert!(evidence.contains("lasted 7.0 s and began at 1:00"), "{evidence}");
    assert!(
        evidence.contains("The horizontal position jumped by 60.0 m"),
        "{evidence}"
    );
    assert!(first(Fault::GnssJump, 12).2.contains("60 m, at 1:"));
}

#[test]
fn rule_5_resets() {
    assert_found(Fault::HeadingReset, &[5]);
    let (severity, _, evidence) = first(Fault::HeadingReset, 5);
    assert_eq!(severity, Severity::Warning);
    assert_eq!(evidence, "It jumped 1 time, by up to 40.0 degrees at 1:00.");
}

#[test]
fn rule_6_vibration_and_clipping() {
    assert_found(Fault::Vibration, &[6]);
    let diagnosis = diagnose(&flight(Fault::Vibration, 1));
    let titles: Vec<&str> = diagnosis
        .findings()
        .iter()
        .map(|(_, finding)| finding.title.as_str())
        .collect();
    assert_eq!(
        titles,
        [
            "The IMU vibrates too much",
            "Accelerometer 0 reached the end of its range"
        ]
    );
}

#[test]
fn rule_7_biases() {
    assert_found(Fault::BiasDrift, &[7]);
    assert!(first(Fault::BiasDrift, 7).1.contains("accelerometer"));
}

#[test]
fn rule_8_magnetometer() {
    assert_found(Fault::CompassInterference, &[8]);
    assert!(first(Fault::CompassInterference, 8).2.contains("correlation of 1.00"));
}

#[test]
fn rule_9_barometer() {
    // The throttle swings slowly, and so do the errors: that is a note of rule 3.
    assert_found(Fault::BarometerWash, &[3, 9]);
    assert!(first(Fault::BarometerWash, 9).0 > first(Fault::BarometerWash, 3).0);
}

#[test]
fn rule_10_delay() {
    assert_found(Fault::LateFixes, &[10]);
    let (_, _, evidence) = first(Fault::LateFixes, 10);
    assert!(
        evidence.contains("look 25") || evidence.contains("look 24"),
        "{evidence}"
    );
    assert!(evidence.contains("EKF2_GPS_DELAY is set to 110 ms"), "{evidence}");
}

#[test]
fn rule_11_lost_samples() {
    assert_found(Fault::LostSamples, &[11]);
    assert!(
        first(Fault::LostSamples, 11)
            .2
            .contains("The longest is 155 ms, at 1:00")
    );
}

#[test]
fn rule_12_loss_of_gnss() {
    assert_found(Fault::GnssLoss, &[5, 12]);
    assert_eq!(first(Fault::GnssLoss, 12).0, Severity::Serious);
}

#[test]
fn a_rule_without_its_signal_says_so() {
    let mut flight = flight(Fault::None, 1);
    let span = flight.logged;
    flight.airborne = None;
    let all_but_time = diagnose(&flight);
    let empty = diagnose(&Flight::unknown(flight.autopilot, span));
    for diagnosis in [all_but_time, empty] {
        // Rule 11 can look for timestamps that go backwards without knowing when the vehicle flew.
        for check in diagnosis.checks.iter().filter(|check| check.rule != 11) {
            let Outcome::NotChecked { why } = &check.outcome else {
                panic!("{check:?}");
            };
            assert!(why.contains(' '), "{why}");
        }
    }
}

#[test]
fn time_that_goes_backwards_is_found() {
    let mut flight = flight(Fault::None, 1);
    let times = &mut flight.streams.iter_mut().find(|stream| stream.is_imu).unwrap().times;
    times.swap(5000, 5001);
    let diagnosis = diagnose(&flight);
    assert_eq!(found(&diagnosis), [11]);
    assert_eq!(diagnosis.worst, Some(Severity::Serious));
    assert_eq!(diagnosis.timing[0].backwards, 1);
}

/// What rule 6 says about a log whose release doesn't have a vibration of its own, if the accelerometer jumps by `size`
/// between two samples.
fn computed_vibration(size: f64) -> Option<Severity> {
    let mut flight = flight(Fault::None, 1);
    flight.vibrations.clear();
    flight.computed_vibration = (0..140).map(|second| (f64::from(second), size)).collect();
    diagnose(&flight).worst
}

#[test]
fn rule_6_vibration_that_the_autopilot_does_not_log() {
    assert_eq!(computed_vibration(4.0), None);
    assert_eq!(computed_vibration(6.0), Some(Severity::Note));
    assert_eq!(computed_vibration(12.0), Some(Severity::Warning));
}

#[test]
fn rule_12_what_the_receiver_says_about_jamming() {
    let severity = |jamming, spoofing| {
        let mut flight = flight(Fault::None, 1);
        for fix in flight.gnss.iter_mut().flatten() {
            (fix.jamming, fix.spoofing) = (Some(jamming), Some(spoofing));
        }
        diagnose(&flight).worst
    };
    assert_eq!(severity(Threat::Absent, Threat::Absent), None);
    assert_eq!(severity(Threat::Suspected, Threat::Absent), Some(Severity::Note));
    assert_eq!(severity(Threat::Suspected, Threat::Suspected), Some(Severity::Warning));
    assert_eq!(severity(Threat::Certain, Threat::Absent), Some(Severity::Serious));
}

#[test]
fn a_small_step_back_in_time_is_a_change_of_the_imu() {
    let mut flight = flight(Fault::None, 1);
    let times = &mut flight.streams.iter_mut().find(|stream| stream.is_imu).unwrap().times;
    for time in times.iter_mut().skip(5000) {
        *time -= 0.007;
    }
    assert_eq!(diagnose(&flight).worst, Some(Severity::Note));
}

#[test]
fn the_axes_of_a_measurement_have_one_finding() {
    let mut flight = flight(Fault::None, 1);
    for innovations in &mut flight.innovations {
        if innovations.measurement == Measurement::GnssVelocity {
            let off = if innovations.axis == "east" { 2.0 } else { 1.5 };
            innovations.normalized = innovations
                .normalized
                .points()
                .map(|(time, one)| (time, one + off))
                .collect();
        }
    }
    let diagnosis = diagnose(&flight);
    let [(2, finding)] = diagnosis.findings()[..] else {
        panic!("{:?}", diagnosis.findings());
    };
    assert_eq!(
        finding.title,
        "The estimator's GNSS velocity east is always off to the same side"
    );
    assert!(
        finding
            .evidence
            .ends_with("It is similar, but less, for north and down."),
        "{}",
        finding.evidence
    );
}
