//! How a drive went: how close the robot came to its goals and to the walls, and how well it knew where it was.

use std::fmt::{self, Display, Formatter};

use brant_flight::GuardReason;
use brant_route::{DockProgress, Reason};
use brant_world::{Touched, position, seen_from};
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::angle::{self, radian};
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length::{centimeter, meter};
use strapdown::{Micros, PlanarPose};
use strapdown_cli::table::table;

use crate::extension::ExtensionSummary;
use crate::score::Score;
use crate::size::{Size, SizeTotal};

/// How the drive to one goal ended.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct GoalSummary {
    /// The goal, north and east in metres.
    pub goal: Vector2<f64>,
    /// Why the robot gave up, if it did.
    pub gave_up: Option<Reason>,
    /// When it was there, or gave up.
    pub end: Micros,
    /// How far from the goal the robot truly was in the end.
    pub off: Length,
}

/// How the robot brought its tool over the floor.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct FloorSummary {
    /// How wide the tool is.
    pub tool: Length,
    /// Which part of the floor that the tool can reach it has been over, from 0 to 1, by the map of the robot.
    pub done: f64,
    /// Whether nothing is left but what the robot can't get to and bits of less than half the size of the tool.
    pub is_finished: bool,
    /// The middles of the cells of the map that are left, north and east in metres.
    pub left: Vec<Vector2<f64>>,
    /// When it was done, or stopped.
    pub end: Micros,
}

impl FloorSummary {
    /// Before it has begun.
    pub(super) const fn new(tool: Length) -> Self {
        Self {
            tool,
            done: 0.0,
            is_finished: false,
            left: Vec::new(),
            end: Micros(0),
        }
    }
}

impl Display for FloorSummary {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "Its tool of {:.0} cm was over {:.1} % of the floor that it can reach.",
            self.tool.get::<centimeter>(),
            100.0 * self.done,
        )?;
        if self.is_finished {
            return Ok(());
        }
        write!(f, " It isn't done.")
    }
}

/// How the robot came onto its dock.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct DockSummary {
    /// Why the robot gave up, if it did.
    pub gave_up: Option<Reason>,
    /// When it was there, or gave up.
    pub end: Micros,
    /// How far it truly was from where a docked robot stands: ahead of that, and to the right.
    pub off: [Length; 2],
    /// How far it was turned from where it should point, clockwise.
    pub askew: Angle,
}

impl DockSummary {
    /// Of a robot that is at `truth` and should be at `dock`.
    pub(super) fn new(dock: &PlanarPose, truth: &PlanarPose, progress: DockProgress, end: Micros) -> Self {
        let off = seen_from(dock, truth);
        let turned = off.heading.get::<radian>();
        Self {
            gave_up: match progress {
                DockProgress::GaveUp(reason) => Some(reason),
                _ => None,
            },
            end,
            off: [off.north, off.east],
            askew: Angle::new::<radian>(turned.sin().atan2(turned.cos())),
        }
    }
}

impl Display for DockSummary {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        let why = match self.gave_up {
            None => {
                let [ahead, aside] = self.off.map(|off| off.get::<centimeter>().abs());
                let askew = self.askew.get::<angle::degree>().abs();
                return write!(
                    f,
                    "It docked at {:.1} s: {aside:.1} cm beside the middle, {ahead:.1} cm too far or too short, and {askew:.1} degrees \
                     askew.",
                    self.end.as_seconds()
                );
            }
            Some(reason) => why_gave_up_dock(reason),
        };
        write!(f, "It gave up its dock: {why}.")
    }
}

/// Why the robot gave up a goal, in words that go on after a colon.
pub(crate) const fn why_gave_up(reason: Reason) -> &'static str {
    match reason {
        Reason::NoWay => "there is no way",
        Reason::Blocked => "something is in the way",
    }
}

/// The same for its dock.
pub(crate) const fn why_gave_up_dock(reason: Reason) -> &'static str {
    match reason {
        Reason::NoWay => "there is no way",
        Reason::Blocked => "something is in the way, or it missed it each time",
    }
}

/// How often the collision guard stepped in. A time is counted from when it does until it lets the guide have its way again.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
#[non_exhaustive]
pub struct GuardSummary {
    /// How many times it only slowed the robot down.
    pub slowed: u32,
    /// How many times it stopped it.
    pub stopped: u32,
    /// What it does now.
    now: Option<GuardReason>,
}

impl GuardSummary {
    /// Takes what the guard said to a command.
    pub(super) fn note(&mut self, reason: Option<GuardReason>) {
        let is_stop = |reason: Option<GuardReason>| reason.is_some_and(|reason| reason != GuardReason::Slowed);
        if is_stop(reason) && !is_stop(self.now) {
            self.stopped = self.stopped.saturating_add(1);
        } else if reason.is_some() && self.now.is_none() {
            self.slowed = self.slowed.saturating_add(1);
        }
        self.now = reason;
    }
}

/// Why a drive was over before the robot had tried all of its goals, or didn't end as it should.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub enum Stopped {
    /// Whoever started the drive has stopped it, or is gone.
    Asked,
    /// The lidar said nothing for 10 s. The robot stood still by then.
    NoLidar,
    /// The robot had a map, and didn't find itself where it was told that it is.
    NotFound,
    /// The robot hadn't come to the end of the way on which it maps the rooms by this time. That is many times as long as the way
    /// should take.
    StillMapping(Micros),
    /// The autopilot stopped the robot and disarmed it, for this reason.
    Disarmed(String),
    /// The robot was at its last goal or had given it up, but didn't come to rest within 30 s after that. So it was never disarmed.
    StillArmed,
}

impl Display for Stopped {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        match self {
            Self::Asked => write!(f, "somebody stopped it"),
            Self::NoLidar => write!(f, "its lidar was silent"),
            Self::NotFound => write!(f, "it didn't find itself on the map where it was told to be"),
            Self::StillMapping(limit) => write!(
                f,
                "it was still mapping after {:.0} s, which is many times as long as the `way` of the floor plan should take",
                limit.as_seconds()
            ),
            Self::Disarmed(why) => write!(f, "{why}"),
            Self::StillArmed => write!(f, "it didn't come to rest, so it is still armed"),
        }
    }
}

/// How it all went. Its [`Display`] is what `brant drive` prints.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct DriveSummary {
    /// The name of the floor plan.
    pub plan: String,
    /// How long the drive took, with the mapping.
    pub duration: Micros,
    /// When the robot had seen the whole building, or had found itself on the map that it had, and began to drive to its goals. If it
    /// [stopped](Self::stopped) before that, this is when it did.
    pub mapped: Micros,
    /// Whether the robot came as far as that.
    pub knows_rooms: bool,
    /// Whether a ground station commanded the robot, so that it had no goals.
    pub is_commanded: bool,
    /// Whether it had a map from the start.
    pub had_map: bool,
    /// Whether somebody steered it along the `way` of the floor plan first. If not, and if it had no map, it set out for its goals at once.
    pub was_steered: bool,
    /// Whether it had a GNSS receiver.
    pub has_gnss: bool,
    /// One for each goal, in their order. If the robot [stopped](Self::stopped), those that it hasn't come to are missing.
    pub goals: Vec<GoalSummary>,
    /// How the robot brought a tool over the floor, if it has one and came as far as that.
    pub floor: Option<FloorSummary>,
    /// Whether it was to dock.
    pub has_dock: bool,
    /// How it came onto its dock. `None` if it has none, or if the drive was over before that.
    pub docked: Option<DockSummary>,
    /// Why the drive was over early or didn't end as it should, if that is so.
    pub stopped: Option<Stopped>,
    /// How far the robot was from where it took itself to be on its map, at the end of each scan.
    pub position_error: Size<Length>,
    /// How far it was turned from where it thought that it faced, at the end of each scan.
    pub heading_error: Size<Angle>,
    /// How far the robot was from where its autopilot had it, at the end of each scan. That goes by everything that finds the robot.
    pub navigation_position_error: Size<Length>,
    /// How far it was turned from where its autopilot had it.
    pub navigation_heading_error: Size<Angle>,
    /// How its navigation did over time. That is for a study of many drives, and isn't printed.
    pub score: Score,
    /// How far the robot truly drove, with the mapping.
    pub driven: Length,
    /// The least distance from the side of the robot to a wall, or to something else that it could touch, from the start on. Negative
    /// if it touched that.
    pub nearest: Length,
    /// What of the [surroundings](super::DriveConfig::surroundings) it touched first. `None` if it only touched a wall of the floor plan.
    pub touched: Option<Touched>,
    /// How often the collision guard had to step in while the robot drove by itself.
    pub guard: GuardSummary,
    /// What the [extension](crate::extension) that took part says of the drive, with its name.
    pub extension: Option<(&'static str, ExtensionSummary)>,
}

/// Adds up how far the robot was wrong.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct ErrorTotal {
    position: SizeTotal,
    heading: SizeTotal,
}

impl ErrorTotal {
    /// Adds the pose that the robot `believed` to have, and the true one.
    pub(super) fn add(&mut self, believed: &PlanarPose, truth: &PlanarPose) {
        self.position.add((position(believed) - position(truth)).norm());
        // The nearer way round.
        let turned = (believed.heading - truth.heading).get::<radian>();
        self.heading.add(turned.sin().atan2(turned.cos()));
    }

    pub(super) fn position(&self) -> Size<Length> {
        self.position.size(Length::new::<meter>)
    }

    pub(super) fn heading(&self) -> Size<Angle> {
        self.heading.size(Angle::new::<radian>)
    }
}

impl DriveSummary {
    /// Whether the robot came to every goal, was done with the floor if it has a tool for that, came onto its dock if it has one,
    /// and touched nothing.
    pub fn is_success(&self) -> bool {
        let has_arrived = self.goals.iter().all(|goal| goal.gave_up.is_none());
        let is_covered = self.floor.as_ref().is_none_or(|floor| floor.is_finished);
        let is_docked = !self.has_dock || self.docked.is_some_and(|docked| docked.gave_up.is_none());
        self.stopped.is_none()
            && has_arrived
            && is_covered
            && is_docked
            && self.touched.is_none()
            && self.nearest > Length::default()
    }

    /// Why the drive ended badly, as `brant drive` says it. `None` if it was a [success](Self::is_success).
    pub fn bad_end(&self) -> Option<String> {
        if self.is_success() {
            return None;
        }
        Some(match &self.stopped {
            Some(why @ Stopped::StillArmed) => format!("the drive has no end: {why}"),
            Some(why) if self.is_commanded => format!("the robot stopped: {why}"),
            Some(why) => format!("the robot stopped before its last goal: {why}"),
            None if self.is_commanded => "the robot touched something".to_owned(),
            None => "the robot gave a goal up or touched something".to_owned(),
        })
    }

    fn goals_table(&self) -> String {
        let rows: Vec<_> = (1_usize..)
            .zip(&self.goals)
            .map(|(number, summary)| {
                [
                    number.to_string(),
                    format!("{:.2}", summary.goal.x),
                    format!("{:.2}", summary.goal.y),
                    format!("{:.1}", summary.end.as_seconds()),
                    format!("{:.2}", summary.off.get::<meter>()),
                ]
            })
            .collect();
        table(
            ["goal", "north (m)", "east (m)", "until (s)", "off the goal (m)"],
            &rows,
        )
    }

    /// How wrong the robot was on its map and, with GNSS, in its navigation, which then is right where the map isn't.
    fn write_errors(&self, f: &mut Formatter<'_>) -> fmt::Result {
        let on_the_map = errors_table("error on the map", &self.position_error, &self.heading_error);
        writeln!(f, "{on_the_map}")?;
        if !self.has_gnss {
            return Ok(());
        }
        let (position, heading) = (&self.navigation_position_error, &self.navigation_heading_error);
        writeln!(f, "{}", errors_table("error of the navigation", position, heading))
    }

    /// How long the drive took, and what the robot did before it set out for its goals.
    fn write_beginning(&self, f: &mut Formatter<'_>) -> fmt::Result {
        let (duration, mapped, plan) = (self.duration.as_seconds(), self.mapped.as_seconds(), &self.plan);
        let did = match (self.knows_rooms, self.had_map) {
            _ if self.is_commanded => {
                return writeln!(
                    f,
                    "The drive took {duration:.1} s. A ground station commanded the robot in \"{plan}\".\n"
                );
            }
            (true, false) if !self.was_steered => {
                return writeln!(
                    f,
                    "The drive took {duration:.1} s. The robot set out at once in \"{plan}\", without a map.\n"
                );
            }
            (true, true) => "found itself in",
            (true, false) => "mapped",
            (false, true) => "didn't find itself in",
            (false, false) => "mapped only a part of",
        };
        writeln!(
            f,
            "The drive took {duration:.1} s. In the first {mapped:.1} s, the robot {did} \"{plan}\".\n"
        )
    }
}

fn errors_table(name: &str, position: &Size<Length>, heading: &Size<Angle>) -> String {
    let row = |name: &str, [rms, largest]: [f64; 2]| [name.to_owned(), format!("{rms:.3}"), format!("{largest:.3}")];
    let rows = [
        row(
            "position (m)",
            [position.rms, position.largest].map(|error| error.get::<meter>()),
        ),
        row(
            "heading (degrees)",
            [heading.rms, heading.largest].map(|error| error.get::<angle::degree>()),
        ),
    ];
    table([name, "RMS", "largest"], &rows)
}

impl Display for DriveSummary {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        self.write_beginning(f)?;
        if self.is_commanded {
            self.write_errors(f)?;
            self.write_end(f)?;
            return self.write_extension(f);
        }
        if !self.goals.is_empty() {
            writeln!(f, "{}", self.goals_table())?;
        }
        self.write_errors(f)?;
        for (number, goal) in (1_usize..).zip(&self.goals) {
            match goal.gave_up {
                None => {}
                Some(reason) => writeln!(f, "It gave up goal {number}: {}.", why_gave_up(reason))?,
            }
        }
        if let Some(floor) = &self.floor {
            writeln!(f, "{floor}")?;
        }
        if let Some(docked) = &self.docked {
            writeln!(f, "{docked}")?;
        }
        self.write_end(f)?;
        self.write_extension(f)
    }
}

impl DriveSummary {
    fn write_extension(&self, f: &mut Formatter<'_>) -> fmt::Result {
        match &self.extension {
            Some((_, said)) => write!(f, "\n\n{said}"),
            None => Ok(()),
        }
    }

    /// Why it was over, and how near it came to anything.
    fn write_end(&self, f: &mut Formatter<'_>) -> fmt::Result {
        match &self.stopped {
            None => {}
            Some(stopped @ Stopped::StillArmed) => writeln!(f, "The drive has no end: {stopped}.")?,
            Some(stopped) if self.is_commanded => writeln!(f, "It stopped: {stopped}.")?,
            Some(stopped) if self.floor.is_some() || self.has_dock => {
                writeln!(f, "It stopped before it was done: {stopped}.")?;
            }
            Some(stopped) => {
                let next = self.goals.len().saturating_add(1);
                writeln!(f, "It stopped before it was at goal {next}: {stopped}.")?;
            }
        }
        if self.guard.slowed.max(self.guard.stopped) > 0 {
            let GuardSummary { slowed, stopped, .. } = self.guard;
            writeln!(
                f,
                "Times that the collision guard slowed the robot: {slowed}. Stopped it: {stopped}."
            )?;
        }
        let nearest = self.nearest.get::<centimeter>();
        if let Some(touched) = &self.touched {
            write!(f, "It touched {touched}.")
        } else if nearest <= 0.0 {
            write!(f, "It touched a wall.")
        } else if nearest < 1.0 {
            write!(f, "It touched nothing, but came nearer than 1 cm to a wall.")
        } else {
            // Rounded down, because it says what the robot kept at least.
            let nearest = nearest.floor();
            write!(
                f,
                "It touched nothing, and was never nearer than {nearest:.0} cm to a wall."
            )
        }
    }
}

#[cfg(test)]
mod tests {
    use super::GuardSummary;
    use brant_flight::GuardReason::{Blocked, LidarQuiet, Slowed};

    #[test]
    fn each_time_that_the_guard_steps_in_counts_once() {
        let mut summary = GuardSummary::default();
        let said = [
            None,
            Some(Slowed),
            Some(Slowed),
            Some(Blocked),
            Some(LidarQuiet),
            Some(Slowed),
        ];
        for reason in said.into_iter().chain([None, Some(Blocked), None, Some(Slowed)]) {
            summary.note(reason);
        }
        assert_eq!((summary.slowed, summary.stopped), (2, 2));
    }
}
