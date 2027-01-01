//! What the doctor says on a log.

use std::fmt;

use crate::logs::{Flight, Span};
use serde::Serialize;

use crate::doctor::chart::Chart;
use crate::doctor::rules;
use crate::doctor::timing::{StreamTiming, timing};

/// How bad a finding is.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum Severity {
    /// Worth knowing. It needs no action by itself.
    Note,
    /// Something is off. Look into it before the next demanding flight.
    Warning,
    /// The navigation was or could have been lost. Don't fly again before it is understood.
    Serious,
}

impl fmt::Display for Severity {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.pad(match self {
            Self::Note => "note",
            Self::Warning => "warning",
            Self::Serious => "serious",
        })
    }
}

/// One thing that a rule found.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Finding {
    /// How bad it is.
    pub severity: Severity,
    /// What is wrong, in one sentence without its full stop.
    pub title: String,
    /// The numbers that show it. Times are counted from the start of the log.
    pub evidence: String,
    /// When it shows best, in seconds from the start of the log. `None` if it is about the whole flight.
    pub at_s: Option<f64>,
    /// What could cause it, the most likely first.
    pub causes: Vec<String>,
    /// What to do about it, in this order.
    pub actions: Vec<String>,
    /// A picture of the evidence.
    #[serde(skip)]
    pub chart: Option<Chart>,
}

/// What came out of one rule.
#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(tag = "outcome", rename_all = "snake_case")]
pub enum Outcome {
    /// The log lacks what the rule needs, so it says nothing on the flight.
    NotChecked {
        /// What is missing.
        why: String,
    },
    /// Nothing is wrong.
    Clear {
        /// What was looked at.
        checked: String,
    },
    /// Something is wrong.
    Found {
        /// What it is, the worst first.
        findings: Vec<Finding>,
    },
}

/// One rule and what came out of it.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Check {
    /// The number of the rule, from 1.
    pub rule: usize,
    /// What the rule looks at.
    pub name: &'static str,
    /// What came out.
    #[serde(flatten)]
    pub outcome: Outcome,
}

/// Everything that the doctor says on one log.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Diagnosis {
    /// The number of this form of the JSON. It counts up when a field changes its meaning or goes away.
    pub format: u32,
    /// The autopilot that wrote the log.
    pub autopilot: String,
    /// Its version, if the log says it.
    pub version: Option<String>,
    /// The board, if the log says it.
    pub board: Option<String>,
    /// Whether the log is in a local frame, such as that of a room, and so nowhere on the Earth.
    pub is_local: bool,
    /// How long the log is, in seconds.
    pub logged: f64,
    /// How long the vehicle was in the air, in seconds. `None` if the log doesn't say.
    pub in_the_air: Option<f64>,
    /// How many bytes of the file could not be read.
    pub unreadable_bytes: usize,
    /// Whether the file ends within a message.
    pub cut_short: bool,
    /// The worst severity of any finding.
    pub worst: Option<Severity>,
    /// Every rule, by its number.
    pub checks: Vec<Check>,
    /// How regular each sensor's data are.
    pub timing: Vec<StreamTiming>,
}

impl Diagnosis {
    /// Every finding with the number of its rule, the worst first.
    pub fn findings(&self) -> Vec<(usize, &Finding)> {
        let mut all: Vec<(usize, &Finding)> = self
            .checks
            .iter()
            .flat_map(|check| {
                let findings = match &check.outcome {
                    Outcome::Found { findings } => findings.as_slice(),
                    Outcome::NotChecked { .. } | Outcome::Clear { .. } => &[],
                };
                findings.iter().map(|finding| (check.rule, finding))
            })
            .collect();
        all.sort_by_key(|(_, finding)| std::cmp::Reverse(finding.severity));
        all
    }
}

/// Looks for what is wrong with the navigation of `flight`.
pub fn diagnose(flight: &Flight) -> Diagnosis {
    let checks: Vec<Check> = (1..)
        .zip(rules::ALL)
        .map(|(rule, (name, check))| Check {
            rule,
            name,
            outcome: check(flight).unwrap_or_else(|why| Outcome::NotChecked { why }),
        })
        .collect();
    let mut diagnosis = Diagnosis {
        format: 1,
        autopilot: flight.autopilot.to_string(),
        version: flight.version.clone(),
        board: flight.board.clone(),
        is_local: flight.is_local,
        logged: flight.logged.duration(),
        in_the_air: flight
            .airborne
            .as_ref()
            .map(|spans| spans.iter().map(Span::duration).sum()),
        unreadable_bytes: flight.damage.skipped_bytes,
        cut_short: flight.damage.cut_short,
        worst: None,
        checks,
        timing: flight.streams.iter().map(timing).collect(),
    };
    diagnosis.worst = diagnosis.findings().first().map(|(_, finding)| finding.severity);
    diagnosis
}
