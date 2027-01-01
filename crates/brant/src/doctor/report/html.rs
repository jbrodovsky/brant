//! The report as one HTML file.

use super::svg::svg;
use crate::doctor::{Diagnosis, Finding, Outcome, Severity, StreamTiming};

const STYLE: &str = include_str!("style.css");

/// `diagnosis` as one HTML page called `title`, which is the name of the log. It needs no other file, no network and no
/// script, so it can be mailed, or kept beside the log.
pub fn html(diagnosis: &Diagnosis, title: &str) -> String {
    let findings: String = diagnosis
        .findings()
        .into_iter()
        .map(|(rule, finding)| article(rule, finding))
        .collect();
    let damage = super::damage(diagnosis).map_or_else(String::new, |damage| format!("<p>{}</p>\n", escaped(&damage)));
    format!(
        "<!DOCTYPE html>\n<html lang=\"en\">\n<head>\n<meta charset=\"utf-8\">\n\
         <meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">\n\
         <title>{title}: brant doctor</title>\n<style>\n{STYLE}</style>\n</head>\n<body>\n<main>\n\
         <h1>{title}</h1>\n<p>{subject}</p>\n{damage}<p class=\"summary\">{summary}</p>\n{findings}{rules}{timing}\
         <footer>Written by <code>brant doctor</code>. It finds what the log shows, and the causes are its best guesses. \
         No finding doesn't mean that the vehicle is safe to fly.</footer>\n</main>\n</body>\n</html>\n",
        title = escaped(title),
        subject = escaped(&super::subject(diagnosis)),
        summary = super::summary(diagnosis),
        rules = rules(diagnosis),
        timing = timing(&diagnosis.timing),
    )
}

/// `text` without what HTML would take for its own.
pub(super) fn escaped(text: &str) -> String {
    text.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
}

fn article(rule: usize, finding: &Finding) -> String {
    let chart = finding.chart.as_ref().map_or_else(String::new, svg);
    format!(
        "<article class=\"{severity}\">\n<h2>{label} {title}</h2>\n<p>{evidence}</p>\n{chart}\
         <div class=\"advice\">\n<section><h3>Likely causes</h3>{causes}</section>\n\
         <section><h3>What to do</h3>{actions}</section>\n</div>\n<p class=\"rule\">Rule {rule}</p>\n</article>\n",
        severity = finding.severity,
        label = label(finding.severity),
        title = escaped(&finding.title),
        evidence = escaped(&finding.evidence),
        causes = list(&finding.causes),
        actions = list(&finding.actions),
    )
}

/// The severity as a word with a mark, so that it doesn't depend on the colour.
fn label(severity: Severity) -> String {
    let mark = match severity {
        Severity::Note => "i",
        Severity::Warning => "!",
        Severity::Serious => "!!",
    };
    format!("<span class=\"severity\"><b>{mark}</b> {severity}</span>")
}

fn list(texts: &[String]) -> String {
    let items: Vec<String> = texts.iter().map(|text| format!("<li>{}</li>", escaped(text))).collect();
    format!("<ol>{}</ol>", items.concat())
}

/// The table of all rules, also of those that found nothing.
fn rules(diagnosis: &Diagnosis) -> String {
    let rows: Vec<String> = diagnosis
        .checks
        .iter()
        .map(|check| {
            let (word, text) = match &check.outcome {
                Outcome::NotChecked { why } => ("not checked", format!("{}.", crate::doctor::rules::capitalized(why))),
                Outcome::Clear { checked } => ("nothing wrong", checked.clone()),
                Outcome::Found { findings } => {
                    let titles: Vec<String> = findings.iter().map(|finding| format!("{}.", finding.title)).collect();
                    ("found", titles.join(" "))
                }
            };
            format!(
                "<tr><td>{}</td><td>{}</td><td>{word}</td><td>{}</td></tr>\n",
                check.rule,
                escaped(check.name),
                escaped(&text)
            )
        })
        .collect();
    format!(
        "<h2>All rules</h2>\n<div class=\"wide\"><table>\n<tr><th>Rule</th><th>What it looks at</th><th>Result</th>\
         <th>Details</th></tr>\n{}</table></div>\n",
        rows.concat()
    )
}

/// The table of how regular each sensor's data are.
fn timing(streams: &[StreamTiming]) -> String {
    if streams.is_empty() {
        return String::new();
    }
    let milliseconds = |time: Option<f64>| time.map_or_else(|| "–".to_owned(), |time| format!("{:.1}", time * 1e3));
    let rows: Vec<String> = streams
        .iter()
        .map(|stream| {
            format!(
                "<tr><td>{}</td><td>{}</td><td>{}</td><td>{}</td><td>{}</td><td>{}</td><td>{}</td></tr>\n",
                escaped(&stream.name),
                stream.samples,
                milliseconds(stream.interval),
                milliseconds(stream.jitter),
                stream.gaps,
                milliseconds(stream.longest_gap),
                stream.backwards
            )
        })
        .collect();
    format!(
        "<h2>Timing of the sensors' data</h2>\n<p>As they are in the log, which often keeps only some of the samples. \
         The jitter is how much later than usual one sample in a hundred comes. A gap is longer than 2.5 usual \
         intervals.</p>\n<div class=\"wide\"><table class=\"numbers\">\n<tr><th>Data</th><th>Samples</th>\
         <th>Usual interval (ms)</th><th>Jitter (ms)</th><th>Gaps</th><th>Longest gap (ms)</th>\
         <th>Times backwards</th></tr>\n{}</table></div>\n",
        rows.concat()
    )
}
