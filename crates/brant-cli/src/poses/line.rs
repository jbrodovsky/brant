//! One line of text with a pose.

use std::fmt;

/// Where a sensor was.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Pose {
    /// In seconds, on any clock.
    pub(super) time_s: f64,
    pub(super) position_m: [f64; 3],
    /// The turn from the sensor's axes to those of the frame: x, y, z and w.
    pub(super) turn: [f64; 4],
}

/// What a line can say.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Line {
    Pose(Pose),
    /// The program has begun anew.
    Reset,
}

/// Why a line is no pose.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Problem {
    Count(usize),
    Number,
    Turn,
}

impl fmt::Display for Problem {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Count(count) => write!(f, "it has {count} parts, and `time x y z qx qy qz qw` are eight"),
            Self::Number => write!(f, "a part of it is no finite number"),
            Self::Turn => write!(
                f,
                "its last four numbers are no turn, because their squares don't add up to 1"
            ),
        }
    }
}

/// Reads one line. `None` if there is nothing in it.
pub(super) fn read(line: &str) -> Result<Option<Line>, Problem> {
    let line = line.trim();
    if line.is_empty() || line.starts_with('#') {
        return Ok(None);
    }
    if line == "reset" {
        return Ok(Some(Line::Reset));
    }
    let parts = || {
        line.split(|separator: char| separator == ',' || separator.is_whitespace())
            .filter(|part| !part.is_empty())
    };
    let mut numbers = [0.0_f64; 8];
    let count = parts().count();
    if count != numbers.len() {
        return Err(Problem::Count(count));
    }
    for (number, part) in numbers.iter_mut().zip(parts()) {
        *number = part.parse().map_err(|_| Problem::Number)?;
    }
    if !numbers.iter().all(|number| number.is_finite()) {
        return Err(Problem::Number);
    }
    let [time_s, x, y, z, turn @ ..] = numbers;
    let square: f64 = turn.iter().map(|number| number * number).sum();
    if !(0.98..1.02).contains(&square) {
        return Err(Problem::Turn);
    }
    Ok(Some(Line::Pose(Pose {
        time_s,
        position_m: [x, y, z],
        turn,
    })))
}
