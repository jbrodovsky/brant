//! Made-up flights with one thing wrong each. The rule for it has to find it, and no other rule may cry wolf.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use std::path::PathBuf;

use brant::doctor::{Diagnosis, Finding, Outcome, Severity, diagnose};
use brant::logs::{Event, EventKind, Flight, Measurement, Series, Span, Threat, read_flight};
use brant_examples::logs::{Fault, px4_log};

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
fn a_finding_says_as_a_number_when_it_shows() {
    let faults = [
        Fault::GnssJump,
        Fault::HeadingReset,
        Fault::LostSamples,
        Fault::GnssLoss,
    ];
    for fault in faults {
        let diagnosis = diagnose(&flight(fault, 1));
        for (rule, finding) in diagnosis.findings() {
            let seconds = finding.at_s.unwrap().round();
            let words = format!("{:.0}:{:02.0}", (seconds / 60.0).floor(), seconds % 60.0);
            assert!(
                finding.evidence.contains(&words),
                "{rule}: {words}, {}",
                finding.evidence
            );
        }
    }
    let whole = diagnose(&flight(Fault::HeightOffset, 1));
    assert!(whole.findings().iter().all(|(_, finding)| finding.at_s.is_none()));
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
            "Accelerometer 0 reached the end of its range",
            "The IMU vibrates too much"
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

/// A good flight that was two flights: from 10 s to 60 s, and from 80 s to 130 s.
fn two_flights() -> Flight {
    let mut flight = flight(Fault::None, 1);
    flight.airborne = Some(vec![
        Span { start: 10.0, end: 60.0 },
        Span {
            start: 80.0,
            end: 130.0,
        },
    ]);
    flight
}

/// `number` of the time in seconds, ten times a second for the whole log.
fn over_time(number: impl Fn(f64) -> f64) -> Series {
    (0..1400)
        .map(|count| f64::from(count) / 10.0)
        .map(|time| (time, number(time)))
        .collect()
}

/// What `rule` found first in `flight`.
fn first_in(flight: &Flight, rule: usize) -> Option<(Severity, String, String)> {
    let diagnosis = diagnose(flight);
    let findings = diagnosis.findings();
    let (_, finding) = findings.iter().find(|(number, _)| *number == rule)?;
    Some((finding.severity, finding.title.clone(), finding.evidence.clone()))
}

#[test]
fn what_happens_between_two_flights_is_not_in_the_air() {
    assert_eq!(diagnose(&two_flights()).worst, None);

    let mut landed_hard = two_flights();
    landed_hard.vibrations[0].clipped = over_time(|time| if time < 70.0 { 0.0 } else { 500.0 });
    assert_eq!(diagnose(&landed_hard).worst, None);

    let mut logger_paused = two_flights();
    for stream in &mut logger_paused.streams {
        stream.times.retain(|time| !(59.0..81.0).contains(time));
    }
    assert_eq!(first_in(&logger_paused, 11), None);

    let mut refused_at_the_landing = two_flights();
    refused_at_the_landing.refusals[0].refused = over_time(|time| f64::from(u8::from((59.5..79.0).contains(&time))));
    let (severity, _, evidence) = first_in(&refused_at_the_landing, 4).unwrap();
    assert_eq!(severity, Severity::Note, "{evidence}");
}

#[test]
fn rule_8_an_uneven_compass_does_not_hide_the_one_that_follows_the_motors() {
    let mut flight = flight(Fault::CompassInterference, 1);
    let expected = first_in(&flight, 8).unwrap();
    // Its field changes a lot, and hardly with the load.
    let mut state = 1_u32;
    let wild = flight.magnetic_strengths[0]
        .times()
        .iter()
        .map(|time| {
            state = state.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let noise = f64::from(state >> 16) / 65_536.0 - 0.5;
            (
                *time,
                0.5 + 8.0 * noise + 0.6 * flight.throttle.at(*time, 1.0).unwrap_or_default(),
            )
        })
        .collect();
    flight.magnetic_strengths.push(wild);
    let diagnosis = diagnose(&flight);
    let is_expected = |finding: &Finding| (finding.severity, &finding.title) == (expected.0, &expected.1);
    assert!(
        diagnosis
            .findings()
            .iter()
            .any(|(rule, finding)| *rule == 8 && is_expected(finding))
    );
}

#[test]
fn rule_8_a_step_counts_without_enough_points_for_a_line() {
    let mut flight = flight(Fault::None, 1);
    let few = |time: f64| (time, if time < 10.0 { 0.5 } else { 0.8 });
    flight.magnetic_strengths = vec![(0..28).map(|count| few(f64::from(count) * 5.0)).collect()];
    let (severity, title, _) = first_in(&flight, 8).unwrap();
    assert_eq!(severity, Severity::Serious);
    assert!(title.contains("in the air than on the ground"), "{title}");
}

#[test]
fn rule_9_the_ground_counts_without_a_load() {
    let mut flight = flight(Fault::None, 1);
    (flight.throttle, flight.current) = (Series::new(), Series::new());
    assert_eq!(first_in(&flight, 9), None);
    let height = |time: f64| (time - 10.0).clamp(0.0, 20.0);
    flight.height = over_time(height);
    for innovations in &mut flight.innovations {
        if innovations.measurement == Measurement::BaroHeight {
            innovations.raw = over_time(|time| if height(time) < 2.0 { 2.0 } else { 0.0 });
        }
    }
    let (_, title, _) = first_in(&flight, 9).unwrap();
    assert_eq!(title, "The barometer is wrong near the ground");
}

#[test]
fn rule_5_losing_the_position_in_the_air_counts_even_if_it_was_so_before() {
    let lost = |time| Event {
        time,
        duration: 8.0,
        kind: EventKind::DeadReckoning,
        text: "Lost".to_owned(),
    };
    let mut flight = flight(Fault::None, 1);
    flight.events = vec![lost(5.0)];
    let (severity, _, evidence) = first_in(&flight, 5).unwrap();
    assert_eq!(severity, Severity::Note);
    assert!(evidence.ends_with("It was so before the take-off."), "{evidence}");
    flight.events.push(lost(65.0));
    let (severity, _, evidence) = first_in(&flight, 5).unwrap();
    assert_eq!(severity, Severity::Serious);
    assert!(evidence.ends_with("began in the air was at 1:05."), "{evidence}");
}

#[test]
fn rule_8_the_worse_of_a_step_and_a_line_is_shown() {
    let with_field_on_the_ground = |ground: f64| {
        let mut flight = flight(Fault::None, 1);
        flight.current = Series::new();
        let follows = |(time, throttle): (f64, f64)| (time, if time < 10.0 { ground } else { 0.5 + 0.2 * throttle });
        flight.magnetic_strengths = vec![flight.throttle.points().map(follows).collect()];
        first_in(&flight, 8).unwrap()
    };
    let (severity, title, _) = with_field_on_the_ground(0.6);
    assert_eq!(
        (severity, title.as_str()),
        (Severity::Warning, "Magnetometer 0 follows the throttle")
    );
    let (severity, title, _) = with_field_on_the_ground(0.3);
    assert_eq!(severity, Severity::Serious);
    assert!(title.contains("in the air than on the ground"), "{title}");
}

#[test]
fn rule_12_silence_on_the_ground_is_no_break_in_the_air() {
    let silent = |from: f64, to: f64| {
        let mut flight = two_flights();
        flight.gnss[0].retain(|fix| !(from..to).contains(&fix.time));
        first_in(&flight, 12)
    };
    assert_eq!(silent(60.1, 80.0), None, "between two flights");
    assert_eq!(silent(1.0, 10.0), None, "before the first one");
    let (severity, _, evidence) = silent(70.0, 83.0).unwrap();
    assert_eq!(
        severity,
        Severity::Warning,
        "only 3 s of it were in the air: {evidence}"
    );
    assert!(evidence.contains("The longest break took 3."), "{evidence}");
}
