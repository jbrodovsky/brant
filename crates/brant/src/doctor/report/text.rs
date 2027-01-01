//! The report for a terminal.

use crate::doctor::{Diagnosis, Outcome};

/// How many letters fit on a line.
const WIDTH: usize = 100;

/// `diagnosis` as plain text.
pub fn text(diagnosis: &Diagnosis) -> String {
    let mut lines = vec![super::subject(diagnosis)];
    lines.extend(super::damage(diagnosis));
    lines.push(format!("{}.", super::summary(diagnosis)));
    for (rule, finding) in diagnosis.findings() {
        lines.push(String::new());
        lines.push(format!(
            "{} [rule {rule}] {}",
            finding.severity.to_string().to_uppercase(),
            finding.title
        ));
        lines.extend(wrapped(&finding.evidence, "  ", "  "));
        for (heading, texts) in [("Likely causes:", &finding.causes), ("What to do:", &finding.actions)] {
            lines.push(format!("  {heading}"));
            lines.extend(texts.iter().flat_map(|text| wrapped(text, "  - ", "    ")));
        }
    }
    let (mut clear, mut not_checked) = (Vec::new(), Vec::new());
    for check in &diagnosis.checks {
        match &check.outcome {
            Outcome::Clear { checked } => {
                clear.extend(wrapped(
                    &format!("{}. {}: {checked}", check.rule, check.name),
                    "  ",
                    "     ",
                ));
            }
            Outcome::NotChecked { why } => {
                not_checked.extend(wrapped(
                    &format!("{}. {}: {why}.", check.rule, check.name),
                    "  ",
                    "     ",
                ));
            }
            Outcome::Found { .. } => {}
        }
    }
    for (heading, rules) in [("Nothing wrong:", clear), ("Not checked:", not_checked)] {
        if !rules.is_empty() {
            lines.push(String::new());
            lines.push(heading.to_owned());
            lines.extend(rules);
        }
    }
    lines.push(String::new());
    lines.join("\n")
}

/// `text` in lines of at most [`WIDTH`] letters. The first line begins with `first`, and the others with `rest`.
fn wrapped(text: &str, first: &str, rest: &str) -> Vec<String> {
    let mut lines = Vec::new();
    let mut line = first.to_owned();
    let mut is_empty = true;
    for word in text.split_whitespace() {
        let length = line.chars().count().saturating_add(word.chars().count());
        if !is_empty && length >= WIDTH {
            lines.push(std::mem::replace(&mut line, rest.to_owned()));
            is_empty = true;
        }
        if !is_empty {
            line.push(' ');
        }
        line.push_str(word);
        is_empty = false;
    }
    lines.push(line);
    lines
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn long_texts_are_wrapped() {
        let lines = wrapped(&"word ".repeat(50), "- ", "  ");
        assert_eq!(lines.len(), 3);
        assert!(lines.iter().all(|line| line.len() <= WIDTH));
        assert!(lines[0].starts_with("- word") && lines[1].starts_with("  word"));
    }
}
