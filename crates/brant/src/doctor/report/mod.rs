//! A diagnosis as something to read.

mod html;
mod svg;
mod text;

use crate::doctor::{Check, Diagnosis, Outcome};

pub use html::html;
pub use text::text;

/// `diagnosis` as JSON for other programs, such as a script that checks each flight of a test.
///
/// # Errors
///
/// Returns an error of `serde_json`, which doesn't happen for a [`Diagnosis`] of [`diagnose`](crate::doctor::diagnose).
pub fn json(diagnosis: &Diagnosis) -> serde_json::Result<String> {
    serde_json::to_string_pretty(diagnosis)
}

/// A few words on the vehicle, its software and the flight.
fn subject(diagnosis: &Diagnosis) -> String {
    let mut words = diagnosis.autopilot.clone();
    if let Some(version) = &diagnosis.version {
        // ArduPilot's version already says who it is.
        if version.starts_with("Ardu") {
            words.clone_from(version);
        } else {
            words = format!("{words} {version}");
        }
    }
    if let Some(board) = &diagnosis.board {
        words = format!("{words} on {board}");
    }
    let flown = match diagnosis.in_the_air {
        None => "The log doesn't say when it was in the air".to_owned(),
        Some(0.0) => "It wasn't in the air".to_owned(),
        Some(seconds) => format!("It was in the air for {seconds:.0} s"),
    };
    let frame = if diagnosis.is_local {
        " in a local frame, nowhere on the Earth"
    } else {
        ""
    };
    format!("{words}, {:.0} s of log{frame}. {flown}.", diagnosis.logged)
}

/// A sentence on what could not be read, if there is something.
fn damage(diagnosis: &Diagnosis) -> Option<String> {
    let mut words = Vec::new();
    if diagnosis.unreadable_bytes > 0 {
        words.push(format!(
            "{} bytes of the file could not be read.",
            diagnosis.unreadable_bytes
        ));
    }
    if diagnosis.cut_short {
        words.push("The file ends within a message, as it does when the power goes off.".to_owned());
    }
    (!words.is_empty()).then(|| words.join(" "))
}

/// One line on the result, such as `2 serious, 1 warning`.
fn summary(diagnosis: &Diagnosis) -> String {
    use crate::doctor::Severity::{Note, Serious, Warning};
    let findings = diagnosis.findings();
    let counts: Vec<String> = [
        (Serious, "serious", "serious"),
        (Warning, "warning", "warnings"),
        (Note, "note", "notes"),
    ]
    .into_iter()
    .filter_map(|(severity, one, many)| {
        let count = findings
            .iter()
            .filter(|(_, finding)| finding.severity == severity)
            .count();
        (count > 0).then(|| format!("{count} {}", if count == 1 { one } else { many }))
    })
    .collect();
    if counts.is_empty() {
        let count = diagnosis.checks.len();
        let is_checked = |check: &&Check| !matches!(check.outcome, Outcome::NotChecked { .. });
        match diagnosis.checks.iter().filter(is_checked).count() {
            checked if checked < count / 2 => {
                format!("Nothing wrong was found, but only {checked} of {count} rules could be checked")
            }
            _ => "Nothing wrong was found".to_owned(),
        }
    } else {
        counts.join(", ")
    }
}
