//! Rule 12: how good the GNSS fixes were, and whether they jumped.

use crate::logs::{Flight, GnssFix, Series, Span, Threat, is_within};

use super::timestamps::is_loggers;
use super::{Verdict, clock, counted, in_the_air, on_the_earth, outcome, owned, since_start};
use crate::doctor::chart::Chart;
use crate::doctor::diagnosis::{Finding, Severity};
use crate::doctor::statistics::percentile;

/// The length of a degree of latitude, in m. It changes by less than 1 % over the Earth.
const DEGREE: f64 = 111_200.0;
/// The shortest break between two fixes that is worth a word, in seconds.
const BREAK: f64 = 1.0;
/// The smallest jump that is worth a word, in m.
const JUMP: f64 = 5.0;
/// How many times larger than the error that the receiver gives itself a jump is at least. Two fixes with much noise are
/// that far apart less than once in 200,000 times.
const SURE: f64 = 7.0;

/// Rule 12.
pub(super) fn check(flight: &Flight) -> Verdict {
    on_the_earth(flight)?;
    let flown = in_the_air(flight)?;
    if flight.gnss.iter().all(Vec::is_empty) {
        return Err("the log has no GNSS fixes".to_owned());
    }
    let mut findings = Vec::new();
    for (number, fixes) in flight.gnss.iter().enumerate().filter(|(_, fixes)| !fixes.is_empty()) {
        let receiver = Receiver {
            flight,
            flown: &flown,
            name: if flight.gnss.len() == 1 {
                "the GNSS receiver".to_owned()
            } else {
                format!("GNSS receiver {number}")
            },
            fixes,
            in_air: fixes.iter().filter(|fix| is_within(&flown, fix.time)).collect(),
        };
        if !fixes.iter().any(|fix| fix.is_3d) {
            findings.push(receiver.never_had_a_fix());
            continue;
        }
        findings.extend(receiver.breaks());
        findings.extend(receiver.lost_fixes());
        findings.extend(receiver.jumps());
        findings.extend(receiver.few_satellites());
        findings.extend(receiver.inaccurate());
        findings.extend(receiver.attacked());
    }
    let checked = "There were fixes all the time in the air, without a jump, and none of what the log has on their \
                   quality is bad.";
    Ok(outcome(findings, checked.to_owned()))
}

/// What a receiver sent.
struct Receiver<'a> {
    flight: &'a Flight,
    flown: &'a [Span],
    name: String,
    fixes: &'a [GnssFix],
    /// The fixes in the air.
    in_air: Vec<&'a GnssFix>,
}

impl Receiver<'_> {
    fn finding(
        &self,
        severity: Severity,
        what: &str,
        evidence: String,
        causes: &[&str],
        actions: &[&str],
        chart: Option<Chart>,
    ) -> Finding {
        Finding {
            severity,
            title: super::capitalized(&format!("{} {what}", self.name)),
            evidence,
            causes: owned(causes),
            actions: owned(actions),
            chart,
            at_s: None,
        }
    }

    /// The `finding`, which shows best at this time.
    fn at(&self, time: f64, finding: Finding) -> Finding {
        Finding {
            at_s: Some(since_start(self.flight, time)),
            ..finding
        }
    }

    fn never_had_a_fix(&self) -> Finding {
        self.finding(
            Severity::Note,
            "never had a position",
            format!(
                "None of its {} messages has a fix in three dimensions.",
                self.fixes.len()
            ),
            &["The vehicle was indoors, or the antenna isn't connected."],
            &["Outdoors, wait for a fix before you take off."],
            None,
        )
    }

    /// The times in the air without any message.
    fn breaks(&self) -> Option<Finding> {
        let times: Vec<f64> = self.fixes.iter().map(|fix| fix.time).collect();
        let steps: Vec<f64> = times
            .iter()
            .zip(times.iter().skip(1))
            .map(|(one, next)| next - one)
            .collect();
        let usual = percentile(&steps, 50)?;
        let long = BREAK.max(2.5 * usual);
        let mut breaks: Vec<Span> = Vec::new();
        for air in self.flown {
            // The start and the end of the flight count, too: a receiver may never send again. Silence on the ground
            // doesn't count.
            let inside = times.iter().copied().filter(|time| air.contains(*time));
            let mut last = air.start;
            for time in inside.chain([air.end]) {
                if time - last > long {
                    breaks.push(Span { start: last, end: time });
                }
                last = time;
            }
        }
        breaks.retain(|gap| !is_loggers(self.flight, gap));
        let longest = breaks
            .iter()
            .max_by(|one, other| one.duration().total_cmp(&other.duration()))?;
        let severity = if longest.duration() > 5.0 {
            Severity::Serious
        } else {
            Severity::Warning
        };
        Some(self.at(longest.start, self.finding(
            severity,
            "stopped sending in the air",
            format!(
                "It did so {}, though a message is due every {usual:.1} s. The longest break took {:.1} s and began at \
                 {}.",
                counted(breaks.len(), "time", "times"),
                longest.duration(),
                clock(self.flight, longest.start)
            ),
            &[
                "The cable or a connector of the receiver is loose.",
                "The receiver sends more than its serial line can carry.",
                "The receiver lost its power for a moment, or restarted.",
            ],
            &[
                "Move the cable while you watch the fixes on the ground.",
                "Raise the baud rate, or switch off messages that nothing uses.",
            ],
            None,
        )))
    }

    /// The times in the air with messages but without a fix.
    fn lost_fixes(&self) -> Option<Finding> {
        let lost: Vec<&&GnssFix> = self.in_air.iter().filter(|fix| !fix.is_3d).collect();
        let first = lost.first()?;
        let share = 100.0 * lost.len() as f64 / self.in_air.len() as f64;
        let severity = if share > 5.0 {
            Severity::Serious
        } else {
            Severity::Warning
        };
        Some(self.at(
            first.time,
            self.finding(
                severity,
                "lost its fix in the air",
                format!(
                    "{share:.1} % of its messages in the air have no fix in three dimensions. The first one was at {}.",
                    clock(self.flight, first.time)
                ),
                &[
                    "Something hid the sky, such as buildings, trees or the vehicle itself in a turn.",
                    "Something on board or nearby jams the receiver, such as a video transmitter or a USB 3 cable.",
                ],
                &[
                    "Mount the antenna on top, with a ground plane and a free view.",
                    "Switch transmitters off one after the other on the ground, and watch the signal strengths.",
                ],
                self.satellites(),
            ),
        ))
    }

    /// Positions that don't fit the velocity.
    fn jumps(&self) -> Option<Finding> {
        let with_fix: Vec<&&GnssFix> = self.in_air.iter().filter(|fix| fix.is_3d).collect();
        let jumps: Vec<(f64, f64)> = with_fix
            .iter()
            .zip(with_fix.iter().skip(1))
            .filter_map(|(one, next)| {
                let [noise, next_noise] = [one, next].map(|fix| fix.horizontal_accuracy.unwrap_or(0.0));
                let size = jump(one, next)?;
                (size > JUMP.max(SURE * noise.max(next_noise))).then_some((next.time, size))
            })
            .collect();
        let (time, largest) = jumps.iter().copied().max_by(|one, other| one.1.total_cmp(&other.1))?;
        let severity = if largest > 4.0 * JUMP {
            Severity::Serious
        } else {
            Severity::Warning
        };
        Some(self.at(time, self.finding(
            severity,
            "jumped",
            format!(
                "Its position moved {} by more than its velocity explains. The largest jump is {largest:.0} m, at {}.",
                counted(jumps.len(), "time", "times"),
                clock(self.flight, time)
            ),
            &[
                "Signals came by way of a reflection from a building, the ground or the vehicle.",
                "The receiver gained or lost a source of corrections.",
                "Somebody transmits false signals (spoofing).",
            ],
            &[
                "Look at rule 4, on whether the estimator refused these positions, and what followed.",
                "Mount the antenna on top, with a ground plane and a free view, and use a receiver with two frequencies.",
            ],
            None,
        )))
    }

    fn few_satellites(&self) -> Option<Finding> {
        let counts: Vec<f64> = self.in_air.iter().filter_map(|fix| fix.satellites).collect();
        let few = percentile(&counts, 5).filter(|few| *few < 8.0)?;
        let severity = if few < 6.0 { Severity::Warning } else { Severity::Note };
        Some(self.finding(
            severity,
            "used few satellites",
            format!("For 5 % of the time in the air, it used {few:.0} or fewer. Today, 12 or more are usual."),
            &[
                "The antenna sees only a part of the sky.",
                "The receiver uses only one system, such as GPS alone.",
            ],
            &["Give the antenna a free view, and switch on Galileo, GLONASS and BeiDou."],
            self.satellites(),
        ))
    }

    fn satellites(&self) -> Option<Chart> {
        let counts: Series = self
            .fixes
            .iter()
            .filter_map(|fix| Some((fix.time, fix.satellites?)))
            .collect();
        (!counts.is_empty()).then(|| {
            Chart::over_time(
                "Satellites used",
                "satellites",
                self.flight.logged.start,
                &[("satellites", &counts)],
            )
        })
    }

    fn inaccurate(&self) -> Option<Finding> {
        let accuracy: Series = self
            .in_air
            .iter()
            .filter(|fix| fix.is_3d)
            .filter_map(|fix| Some((fix.time, fix.horizontal_accuracy?)))
            .collect();
        let bad = percentile(accuracy.numbers(), 95).filter(|bad| *bad > 3.0)?;
        let severity = if bad > 10.0 {
            Severity::Serious
        } else {
            Severity::Warning
        };
        Some(
            self.finding(
                severity,
                "was unsure of its position",
                format!(
                    "For 5 % of the time in the air, it gave its horizontal position an error of {bad:.1} m or more."
                ),
                &["The sky was partly hidden, or the signals were weak or jammed."],
                &["Mount the antenna with a free view, away from transmitters and from the computer."],
                Some(
                    Chart::over_time(
                        "Error of the horizontal position, as the receiver sees it",
                        "error (m)",
                        self.flight.logged.start,
                        &[("error", &accuracy)],
                    )
                    .with_limit(3.0, "warning"),
                ),
            ),
        )
    }

    /// What the receiver says about false signals, and if there are none, about jamming.
    fn attacked(&self) -> Option<Finding> {
        let times = |threat_of: fn(&GnssFix) -> Option<Threat>, threat| -> Vec<f64> {
            let fixes = self.in_air.iter().filter(|fix| threat_of(fix) == Some(threat));
            fixes.map(|fix| fix.time).collect()
        };
        let (spoofing, jamming) = (|fix: &GnssFix| fix.spoofing, |fix: &GnssFix| fix.jamming);
        let (what, severity, times) = [
            (
                "says that it gets false signals",
                Severity::Serious,
                times(spoofing, Threat::Certain),
            ),
            (
                "says that it is jammed",
                Severity::Serious,
                times(jamming, Threat::Certain),
            ),
            (
                "suspects false signals",
                Severity::Warning,
                times(spoofing, Threat::Suspected),
            ),
            // Many receivers say so in every flight.
            (
                "sees interference, but copes with it",
                Severity::Note,
                times(jamming, Threat::Suspected),
            ),
        ]
        .into_iter()
        .find(|(_, _, times)| !times.is_empty())?;
        let first = times.first()?;
        let share = 100.0 * times.len() as f64 / self.in_air.len() as f64;
        Some(self.at(
            *first,
            self.finding(
                if share > 5.0 {
                    severity
                } else {
                    severity.min(Severity::Warning)
                },
                what,
                format!(
                    "It says so in {share:.1} % of its messages in the air, first at {}.",
                    clock(self.flight, *first)
                ),
                &[
                    "A transmitter, a computer or a USB 3 cable on board is too close to the antenna.",
                    "Somebody in the area jams or fakes GNSS.",
                ],
                &[
                    "See if the same happens at another place.",
                    "Switch what transmits on board off, one after the other on the ground, and see when it ends.",
                ],
                None,
            ),
        ))
    }
}

/// How far the position moved from `one` fix to the `next` beyond what their velocities explain, in m.
fn jump(one: &GnssFix, next: &GnssFix) -> Option<f64> {
    let duration = next.time - one.time;
    if !(0.0..2.0).contains(&duration) {
        return None;
    }
    let ([latitude, longitude], [next_latitude, next_longitude]) = (one.place_deg?, next.place_deg?);
    let (velocity, next_velocity) = (one.velocity?, next.velocity?);
    let moved = [
        (next_latitude - latitude) * DEGREE,
        (next_longitude - longitude) * DEGREE * libm::cos(latitude.to_radians()),
    ];
    let expected = [0, 1].map(|axis: usize| {
        let speeds = velocity.get(axis).copied().zip(next_velocity.get(axis).copied());
        speeds.map_or(0.0, |(speed, next_speed)| f64::midpoint(speed, next_speed) * duration)
    });
    let [north, east] = moved;
    let [expected_north, expected_east] = expected;
    Some(libm::hypot(north - expected_north, east - expected_east))
}
