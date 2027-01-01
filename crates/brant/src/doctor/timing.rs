//! How regular the data of a sensor are.

use crate::logs::{Span, Stream};
use serde::Serialize;

use crate::doctor::statistics::percentile;

/// A break between two samples counts as a gap from this many usual intervals on.
const GAP: f64 = 2.5;

/// How regular the data of one sensor are.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct StreamTiming {
    /// What the autopilot calls the data.
    pub name: String,
    /// How many samples there are.
    pub samples: usize,
    /// The usual time from one sample to the next, in seconds: the median.
    pub interval: Option<f64>,
    /// How much later than usual one in a hundred samples comes, in seconds.
    pub jitter: Option<f64>,
    /// How many gaps of more than 2.5 usual intervals there are.
    pub gaps: usize,
    /// The longest gap, in seconds.
    pub longest_gap: Option<f64>,
    /// How often the time went backwards.
    pub backwards: usize,
}

/// The timing of `stream`.
pub(super) fn timing(stream: &Stream) -> StreamTiming {
    let steps: Vec<f64> = steps(stream).map(|span| span.duration()).collect();
    let interval = percentile(&steps, 50);
    let late = percentile(&steps, 99);
    let gaps = gaps(stream);
    StreamTiming {
        name: stream.name.clone(),
        samples: stream.times.len(),
        interval,
        jitter: late.zip(interval).map(|(late, usual)| late - usual),
        gaps: gaps.len(),
        longest_gap: gaps.iter().map(Span::duration).reduce(f64::max),
        backwards: backwards(stream).count(),
    }
}

/// The times from each sample to the next.
fn steps(stream: &Stream) -> impl Iterator<Item = Span> + '_ {
    let next = stream.times.iter().skip(1);
    stream.times.iter().zip(next).map(|(start, end)| Span {
        start: *start,
        end: *end,
    })
}

/// The steps to a sample that is older than the one before it. They end before they start.
pub(super) fn backwards(stream: &Stream) -> impl Iterator<Item = Span> + '_ {
    steps(stream).filter(|step| step.end < step.start)
}

/// The usual time from one sample to the next, in seconds: the median.
pub(super) fn interval(stream: &Stream) -> Option<f64> {
    let durations: Vec<f64> = steps(stream).map(|step| step.duration()).collect();
    percentile(&durations, 50)
}

/// The breaks that are much longer than usual.
pub(super) fn gaps(stream: &Stream) -> Vec<Span> {
    let Some(usual) = interval(stream) else {
        return Vec::new();
    };
    steps(stream).filter(|step| step.duration() > GAP * usual).collect()
}
