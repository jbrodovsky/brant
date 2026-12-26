//! How a drive went: how close the robot came to its goals and to the walls, and how well it knew where it was.

use std::fmt::{self, Display, Formatter};

use brant_route::Reason;
use brant_world::position;
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::angle::{self, radian};
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length::{centimeter, meter};
use strapdown::{Micros, PlanarPose};
use strapdown_cli::table::table;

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

/// How it all went. Its [`Display`] is what `brant drive` prints.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct DriveSummary {
    /// The name of the floor plan.
    pub plan: String,
    /// How long the drive took, with the mapping.
    pub duration: Micros,
    /// When the robot had seen the whole building, and began to drive by itself.
    pub mapped: Micros,
    /// One for each goal, in their order.
    pub goals: Vec<GoalSummary>,
    /// How far the robot was from where it took itself to be on its map, at the end of each scan.
    pub position_error: Size<Length>,
    /// How far it was turned from where it thought that it faced, at the end of each scan.
    pub heading_error: Size<Angle>,
    /// The least distance from the side of the robot to a wall, from the start on. Negative if it touched one.
    pub nearest: Length,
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
    /// Whether the robot came to every goal and touched nothing.
    pub fn is_success(&self) -> bool {
        self.goals.iter().all(|goal| goal.gave_up.is_none()) && self.nearest > Length::default()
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

    fn errors_table(&self) -> String {
        let row =
            |name: &str, [rms, largest]: [f64; 2]| [name.to_owned(), format!("{rms:.3}"), format!("{largest:.3}")];
        let (position, heading) = (&self.position_error, &self.heading_error);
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
        table(["error on the map", "RMS", "largest"], &rows)
    }
}

impl Display for DriveSummary {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        let (duration, mapped) = (self.duration.as_seconds(), self.mapped.as_seconds());
        writeln!(
            f,
            "The drive took {duration:.1} s. In the first {mapped:.1} s, the robot mapped \"{}\".\n",
            self.plan
        )?;
        writeln!(f, "{}", self.goals_table())?;
        writeln!(f, "{}", self.errors_table())?;
        for (number, goal) in (1_usize..).zip(&self.goals) {
            match goal.gave_up {
                None => {}
                Some(Reason::NoWay) => writeln!(f, "It gave up goal {number}: there is no way.")?,
                Some(Reason::Blocked) => writeln!(f, "It gave up goal {number}: something is in the way.")?,
            }
        }
        let nearest = self.nearest.get::<centimeter>();
        if nearest <= 0.0 {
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
