//! Pictures of the evidence, as plain data.

use crate::logs::{Series, Span};

/// The largest number of slots that a line is thinned to. Each keeps its lowest and highest point.
const SLOTS: usize = 400;

/// What a chart shows.
#[derive(Clone, Debug, PartialEq)]
pub enum Marks {
    /// Numbers over the time since the start of the log, in seconds. Each line has a name.
    Lines(Vec<(String, Vec<(f64, f64)>)>),
    /// Points, and a straight line by its slope and its offset at x = 0.
    Points {
        /// The points.
        points: Vec<(f64, f64)>,
        /// The slope and the offset.
        line: (f64, f64),
    },
}

/// A picture of the evidence for a finding.
#[derive(Clone, Debug, PartialEq)]
pub struct Chart {
    /// What it shows.
    pub title: String,
    /// What is along x, with the unit.
    pub x_label: String,
    /// What is along y, with the unit.
    pub y_label: String,
    /// The lines or points.
    pub marks: Marks,
    /// Heights that mean something, with their names.
    pub limits: Vec<(f64, String)>,
    /// The times that the finding is about, since the start of the log.
    pub spans: Vec<Span>,
}

impl Chart {
    /// A chart of numbers over the time since `start`.
    pub(super) fn over_time(title: &str, y_label: &str, start: f64, lines: &[(&str, &Series)]) -> Self {
        let lines = lines
            .iter()
            .map(|(name, series)| ((*name).to_owned(), thinned(series, start)))
            .collect();
        Self {
            title: title.to_owned(),
            x_label: "time since the start of the log (s)".to_owned(),
            y_label: y_label.to_owned(),
            marks: Marks::Lines(lines),
            limits: Vec::new(),
            spans: Vec::new(),
        }
    }

    /// Adds a limit at `height`.
    pub(super) fn with_limit(mut self, height: f64, name: &str) -> Self {
        self.limits.push((height, name.to_owned()));
        self
    }

    /// Marks these `spans`, whose times are since the same moment as those of the log. `start` is that of the log.
    pub(super) fn with_spans(mut self, spans: &[Span], start: f64) -> Self {
        self.spans.extend(spans.iter().map(|span| Span {
            start: span.start - start,
            end: span.end - start,
        }));
        self
    }
}

/// The points of `series` since `start`, but not many more than can be seen.
fn thinned(series: &Series, start: f64) -> Vec<(f64, f64)> {
    let points: Vec<(f64, f64)> = series.points().map(|(time, number)| (time - start, number)).collect();
    let slot = points.len().div_ceil(SLOTS).max(1);
    if slot <= 2 {
        return points;
    }
    points.chunks(slot).flat_map(extremes).collect()
}

/// The lowest and the highest of `points`, in the order of time.
fn extremes(points: &[(f64, f64)]) -> Vec<(f64, f64)> {
    let lowest = points.iter().min_by(|one, other| one.1.total_cmp(&other.1));
    let highest = points.iter().max_by(|one, other| one.1.total_cmp(&other.1));
    let mut both: Vec<(f64, f64)> = lowest.into_iter().chain(highest).copied().collect();
    both.sort_by(|one, other| one.0.total_cmp(&other.0));
    both
}
