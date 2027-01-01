//! The three forms of the report.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use brant::doctor::{Diagnosis, diagnose, report};
use brant::logs::read_flight;
use brant_examples::logs::{Fault, px4_log};

fn diagnosis(name: &str, fault: Fault) -> Diagnosis {
    let path = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join(name);
    std::fs::write(&path, px4_log(fault, 1)).unwrap();
    diagnose(&read_flight(&path).unwrap())
}

#[test]
fn text_has_the_worst_first_and_every_rule() {
    let text = report::text(&diagnosis("text.ulg", Fault::GnssJump));
    assert!(
        text.starts_with("PX4 1.16.0 on MADE_UP1, 140 s of log. It was in the air for 120 s.\n"),
        "{text}"
    );
    let serious = text.find("SERIOUS [rule 4]").unwrap();
    assert!(serious < text.find("Nothing wrong:").unwrap());
    assert!(text.contains("\n  7. IMU biases that don't settle: "));
    assert!(text.lines().all(|line| line.chars().count() <= 100));
}

#[test]
fn html_stands_alone() {
    let html = report::html(&diagnosis("html.ulg", Fault::CompassInterference), "a <b> & \"c\".ulg");
    assert!(html.contains("<title>a &lt;b&gt; &amp; &quot;c&quot;.ulg: brant doctor</title>"));
    assert!(html.contains("<svg") && html.contains("<circle"));
    for outside in ["http:", "https:", "<script", "<link", "url("] {
        assert!(!html.contains(outside), "{outside}");
    }
    for element in ["article", "svg", "table", "section"] {
        let opened = html.matches(&format!("<{element}")).count();
        assert_eq!(opened, html.matches(&format!("</{element}>")).count(), "{element}");
    }
    assert!(!html.contains("NaN"));
}

#[test]
fn json_has_every_rule_and_the_worst_severity() {
    let text = report::json(&diagnosis("json.ulg", Fault::GnssLoss)).unwrap();
    let json: serde_json::Value = serde_json::from_str(&text).unwrap();
    assert_eq!(json["format"], 1);
    assert_eq!(json["worst"], "serious");
    assert_eq!(json["is_local"], false);
    let checks = json["checks"].as_array().unwrap();
    assert_eq!(checks.len(), 12);
    assert_eq!(checks[11]["rule"], 12);
    assert_eq!(checks[11]["outcome"], "found");
    assert_eq!(checks[11]["findings"][0]["severity"], "serious");
    assert_eq!(checks[0]["outcome"], "clear");
    assert_eq!(json["timing"][0]["name"], "sensor_combined");
}

#[test]
fn a_log_that_says_little_is_not_called_good() {
    let path = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("little.ulg");
    std::fs::write(&path, px4_log(Fault::None, 1)).unwrap();
    let mut flight = read_flight(&path).unwrap();
    assert!(report::text(&diagnose(&flight)).contains("\nNothing wrong was found.\n"));
    flight.airborne = Some(Vec::new());
    let text = report::text(&diagnose(&flight));
    assert!(
        text.contains("\nNothing wrong was found, but only 1 of 12 rules could be checked.\n"),
        "{text}"
    );
}
