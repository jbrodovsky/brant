//! Tables of the results: one line per flight for a spreadsheet, and a summary for a person.

use std::fmt::Write as _;

use crate::flight::{Contender, Flight};
use crate::route::{Passage, Route};
use crate::score::Score;
use crate::uncertainty::{Honesty, Wasserstein};

/// A flight with everything that is known of it.
#[derive(Clone, Debug, PartialEq)]
pub struct ScoredFlight {
    /// The flight.
    pub flight: Flight,
    /// When it came past each metre of its route.
    pub passages: Vec<Passage>,
    /// How well it was flown.
    pub score: Score,
    /// How well the autopilot knew where it was.
    pub honesty: Honesty,
}

impl ScoredFlight {
    /// Scores `flight`, which should have flown along `route`.
    pub fn new(route: &Route, flight: Flight) -> Self {
        let passages = route.passages(&flight.truth);
        Self {
            score: Score::new(route, &flight, &passages),
            honesty: Honesty::new(&flight, &passages),
            passages,
            flight,
        }
    }

    /// Whether it did what it should, and nothing went wrong.
    pub const fn is_good(&self) -> bool {
        self.score.is_finished && self.flight.problems.is_empty()
    }
}

/// One number of a flight, for both tables.
struct Column {
    /// Its name in the CSV file, with its unit.
    name: &'static str,
    /// What the summary calls it. `None` if only the CSV file has it.
    title: Option<&'static str>,
    number: fn(&ScoredFlight) -> Option<f64>,
}

const COLUMNS: [Column; 18] = [
    Column {
        name: "beside_route_rms_m",
        title: Some("beside the route, RMS (m)"),
        number: |flight| flight.score.beside_route.map(|spread| spread.rms),
    },
    Column {
        name: "beside_route_largest_m",
        title: Some("beside the route, largest (m)"),
        number: |flight| flight.score.beside_route.map(|spread| spread.largest),
    },
    Column {
        name: "height_on_level_legs_rms_m",
        title: Some("height off the level legs, RMS (m)"),
        number: |flight| flight.score.height_off_route.map(|spread| spread.rms),
    },
    Column {
        name: "height_on_level_legs_largest_m",
        title: Some("height off the level legs, largest (m)"),
        number: |flight| flight.score.height_off_route.map(|spread| spread.largest),
    },
    Column {
        name: "hover_rms_m",
        title: Some("hover off its place, RMS (m)"),
        number: |flight| flight.score.hover.map(|spread| spread.rms),
    },
    Column {
        name: "hover_largest_m",
        title: None,
        number: |flight| flight.score.hover.map(|spread| spread.largest),
    },
    Column {
        name: "landing_distance_m",
        title: Some("landing off its place (m)"),
        number: |flight| flight.score.landing_distance,
    },
    Column {
        name: "landing_speed_m_s",
        title: Some("speed at touchdown (m/s)"),
        number: |flight| flight.score.landing_speed,
    },
    Column {
        name: "duration_s",
        title: Some("time in the air (s)"),
        number: |flight| flight.score.duration,
    },
    Column {
        name: "largest_speed_m_s",
        title: None,
        number: |flight| Some(flight.score.largest_speed),
    },
    Column {
        name: "navigation_level_rms_m",
        title: Some("navigation, level error, RMS (m)"),
        number: |flight| flight.honesty.level.map(|spread| spread.rms),
    },
    Column {
        name: "navigation_level_largest_m",
        title: Some("navigation, level error, largest (m)"),
        number: |flight| flight.honesty.level.map(|spread| spread.largest),
    },
    Column {
        name: "navigation_height_rms_m",
        title: Some("navigation, height error, RMS (m)"),
        number: |flight| flight.honesty.height.map(|spread| spread.rms),
    },
    Column {
        name: "navigation_height_largest_m",
        title: None,
        number: |flight| flight.honesty.height.map(|spread| spread.largest),
    },
    Column {
        name: "position_nees",
        title: Some("position NEES (1 is right)"),
        number: |flight| flight.honesty.position_nees,
    },
    Column {
        name: "velocity_nees",
        title: Some("velocity NEES (1 is right)"),
        number: |flight| flight.honesty.velocity_nees,
    },
    Column {
        name: "position_log_score",
        title: Some("position log score (lower is better)"),
        number: |flight| flight.honesty.position_log_score,
    },
    Column {
        name: "stations_passed",
        title: None,
        number: |flight| Some(flight.passages.len() as f64),
    },
];

/// One line per flight, with the name of the sensor `case`. Problems and warnings are in the last two columns.
pub fn csv(case: &str, flights: &[ScoredFlight]) -> String {
    let names: Vec<_> = COLUMNS.iter().map(|column| column.name).collect();
    let mut text = format!("contender,case,seed,finished,{},problems,warnings\n", names.join(","));
    for scored in flights {
        let numbers: Vec<_> = COLUMNS
            .iter()
            .map(|column| (column.number)(scored).map_or_else(String::new, |number| format!("{number:.4}")))
            .collect();
        let [problems, warnings] =
            [&scored.flight.problems, &scored.flight.warnings].map(|words| words.join("; ").replace('"', "'"));
        // Writing to a `String` never fails.
        let _ = writeln!(
            text,
            "{},{case},{},{},{},\"{problems}\",\"{warnings}\"",
            scored.flight.contender,
            scored.flight.seed,
            scored.score.is_finished,
            numbers.join(","),
        );
    }
    text
}

/// The median and the worst of each score, side by side. Flights that didn't end well are counted at the top, and what
/// they did reach is in the numbers.
pub fn summary(case: &str, flights: &[ScoredFlight]) -> String {
    let of = |contender| -> Vec<&ScoredFlight> {
        flights
            .iter()
            .filter(|scored| scored.flight.contender == contender)
            .collect()
    };
    let contenders = [Contender::Brant, Contender::Px4].map(|contender| (contender, of(contender)));
    let mut text = format!("| {case} |");
    for (contender, _) in &contenders {
        let _ = write!(text, " {contender}, median | {contender}, worst |");
    }
    text.push_str("\n|---|---:|---:|---:|---:|\n");
    let mut add_count = |title, counts: fn(&ScoredFlight) -> bool| {
        let _ = write!(text, "| {title} |");
        for (_, flights) in &contenders {
            let good = flights.iter().filter(|scored| counts(scored)).count();
            let _ = write!(text, " {good} of {} | |", flights.len());
        }
        text.push('\n');
    };
    add_count("flew the whole mission", |scored| scored.score.is_finished);
    add_count("and never left it for a failsafe", ScoredFlight::is_good);
    for column in &COLUMNS {
        let Some(title) = column.title else {
            continue;
        };
        let _ = write!(text, "| {title} |");
        for (_, flights) in &contenders {
            let numbers = flights.iter().filter_map(|scored| (column.number)(scored)).collect();
            let [median, worst] = median_and_largest(numbers).map_or_else(
                || ["-", "-"].map(str::to_owned),
                |numbers| numbers.map(|number| format!("{number:.2}")),
            );
            let _ = write!(text, " {median} | {worst} |");
        }
        text.push('\n');
    }
    let distances = contenders.map(|(_, flights)| {
        let flights: Vec<_> = flights
            .iter()
            .map(|scored| (&scored.flight, scored.passages.as_slice()))
            .collect();
        Wasserstein::new(&flights)
    });
    for (title, number) in [
        ("level", (|distance: &Wasserstein| distance.level) as fn(&_) -> f64),
        ("height", |distance: &Wasserstein| distance.height),
    ] {
        let _ = write!(text, "| Wasserstein-2, {title}, all flights together (m) |");
        for distance in &distances {
            let words = distance
                .as_ref()
                .map_or_else(|| "-".to_owned(), |distance| format!("{:.2}", number(distance)));
            let _ = write!(text, " {words} | |");
        }
        text.push('\n');
    }
    text
}

fn median_and_largest(mut numbers: Vec<f64>) -> Option<[f64; 2]> {
    numbers.sort_by(f64::total_cmp);
    let last = numbers.len().checked_sub(1)?;
    let half = last / 2;
    let middle = f64::midpoint(*numbers.get(half)?, *numbers.get(last.saturating_sub(half))?);
    Some([middle, *numbers.last()?])
}

/// The true way of `flight` as CSV: the time, and the metres north, east and up from the start, ten times per second.
pub fn track_csv(flight: &Flight) -> String {
    let mut text = "time_s,north_m,east_m,up_m\n".to_owned();
    let mut next = 0.0;
    for point in &flight.truth {
        let time = point.time.as_seconds();
        if time >= next {
            next = time + 0.1;
            let _ = writeln!(
                text,
                "{time:.3},{:.3},{:.3},{:.3}",
                point.place.x, point.place.y, point.place.z
            );
        }
    }
    text
}
