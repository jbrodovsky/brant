//! The questions about a route: where to go, and what is in the way.

use std::io::{BufRead, Write};
use std::path::PathBuf;

use toml::Value;

use super::console::Console;
use super::guided::{VEHICLES, hundredths, name_of};
use super::mission::{FAR, HIGH, ask_fences};
use super::template::Template;
use super::{FileKind, SetupError};
use crate::config::{FenceKind, HillConfig};

const GROUND: &str = "[ground]";
const GOAL: &str = "[goal]";
const HILL: &str = "[[hill]]";
const FENCE: &str = "[[fence]]";

/// More hills than this are easier to write in the file.
const MOST_HILLS: usize = 20;

/// Asks in `output` for a route, reads the answers from `input`, and writes the file for `[route].file`.
///
/// An empty answer takes the default. One that can't be used is asked for again. The file explains each number. If it can't
/// be written to `file`, or if that is `None`, its name is asked for. Returns the name of the file.
///
/// It doesn't plan the route. [`plan_mission`](crate::plan::plan_mission) does, and says what is in the way if there is no
/// way.
///
/// # Errors
///
/// Returns a [`SetupError`] if `file` is there already, if the answers end too early, or if a question can't be asked.
/// Then nothing was written.
///
/// # Examples
///
/// ```no_run
/// use std::io;
///
/// use brant_cli::setup::guide_route;
///
/// let path = guide_route(io::stdin().lock(), io::stdout().lock(), None)?;
/// assert!(path.exists());
/// # Ok::<(), brant_cli::setup::SetupError>(())
/// ```
pub fn guide_route(input: impl BufRead, output: impl Write, file: Option<PathBuf>) -> Result<PathBuf, SetupError> {
    SetupError::refuse_existing(file.as_deref())?;
    let mut guide = RouteGuide {
        console: Console::new(input, output),
        template: Template::read(FileKind::Route.template()),
    };
    guide
        .console
        .say("This makes a file for `[route].file`. Enter takes what is in [brackets].")?;
    guide.ask_everything()?;
    let text = guide.template.to_string();
    guide.console.write_file(file, "The file to write", "route.toml", &text)
}

/// A route whose questions are being asked.
struct RouteGuide<R, W> {
    console: Console<R, W>,
    template: Template,
}

impl<R: BufRead, W: Write> RouteGuide<R, W> {
    fn ask_everything(&mut self) -> Result<(), SetupError> {
        let vehicle = self.console.choose("Which vehicle?", &VEHICLES, "multirotor")?;
        self.set("[vehicle]", 0, "kind", name_of(vehicle))?;
        self.ask_start()?;
        let goal = self.ask_goal()?;
        self.ask_ground(goal)?;
        self.ask_margins()?;
        self.ask_hills(goal)?;
        self.ask_fences()
    }

    fn set(
        &mut self,
        section: &'static str,
        number: usize,
        key: &'static str,
        value: impl Into<Value>,
    ) -> Result<(), SetupError> {
        self.template.set(section, number, key, &value.into())
    }

    fn ask_start(&mut self) -> Result<(), SetupError> {
        self.console.say("\nWhere does it start?")?;
        let question = "Height of the ground above the ellipsoid, in metres";
        let height = self.console.number(question, 250.0, -900.0..=19_900.0)?;
        self.set("[start]", 0, "height_above_ellipsoid_m", height)?;
        let height = self
            .console
            .number("How high it climbs first, in metres", 60.0, 1.0..=HIGH)?;
        self.set("[start]", 0, "take_off_height_m", height)
    }

    /// Asks where to go. Returns how far north and east that is.
    fn ask_goal(&mut self) -> Result<[f64; 2], SetupError> {
        self.console
            .say("\nWhere does it go? All that follows is in metres from the start.")?;
        let north = self.console.number("How far north", 3500.0, -FAR..=FAR)?;
        let east = self.console.number("How far east", 500.0, -FAR..=FAR)?;
        let height = self.console.number("How high", 120.0, 1.0..=HIGH)?;
        let question = "How long it stays there, in seconds";
        let loiter = self.console.number(question, 60.0, 1.0..=1e5)?;
        let question = "The radius of the circle that a fixed-wing flies there";
        let radius = self.console.number(question, 200.0, 1.0..=FAR)?;
        for (key, number) in [
            ("north_m", north),
            ("east_m", east),
            ("height_m", height),
            ("loiter_s", loiter),
            ("loiter_radius_m", radius),
        ] {
            self.set(GOAL, 0, key, number)?;
        }
        Ok([north, east])
    }

    /// Asks how much room there is, and draws a rectangle around the start and the goal.
    fn ask_ground(&mut self, [north, east]: [f64; 2]) -> Result<(), SetupError> {
        let question = "How far beyond the start and the goal it may fly, to each side";
        let room = self.console.number(question, 1500.0, 1.0..=FAR)?;
        for (key, edge) in [
            ("south_m", north.min(0.0) - room),
            ("west_m", east.min(0.0) - room),
            ("north_m", north.max(0.0) + room),
            ("east_m", east.max(0.0) + room),
        ] {
            self.set(GROUND, 0, key, hundredths(edge))?;
        }
        Ok(())
    }

    fn ask_margins(&mut self) -> Result<(), SetupError> {
        let question = "How far to stay away from the ground and from fences";
        let clearance = self.console.number(question, 20.0, 0.0..=HIGH)?;
        self.template.set_top("clearance_m", &clearance.into())?;
        let wind = self
            .console
            .number("The most wind to expect, in m/s", 5.0, 0.0..=50.0)?;
        self.template.set_top("wind_m_s", &wind.into())
    }

    fn ask_hills(&mut self, [north, east]: [f64; 2]) -> Result<(), SetupError> {
        self.console
            .say("\nThe ground is as high as the start, but for hills.")?;
        let mut hills = Vec::new();
        while hills.len() < MOST_HILLS {
            let question = if hills.is_empty() {
                "Is there a hill?"
            } else {
                "Another hill?"
            };
            if !self.console.confirm(question, false)? {
                break;
            }
            let half_way = |number: f64| hundredths(number / 2.0);
            hills.push(HillConfig {
                north_m: self
                    .console
                    .number("How far north its top is", half_way(north), -FAR..=FAR)?,
                east_m: self
                    .console
                    .number("How far east its top is", half_way(east), -FAR..=FAR)?,
                height_m: self.console.number("How high its top is", 100.0, 1.0..=HIGH)?,
                width_m: self
                    .console
                    .number("How wide its foot is, from side to side", 1000.0, 1.0..=FAR)?,
            });
        }
        self.template.repeat(HILL, hills.len());
        for (number, hill) in (0..).zip(hills) {
            for (key, value) in [
                ("north_m", hill.north_m),
                ("east_m", hill.east_m),
                ("height_m", hill.height_m),
                ("width_m", hill.width_m),
            ] {
                self.set(HILL, number, key, value)?;
            }
        }
        Ok(())
    }

    fn ask_fences(&mut self) -> Result<(), SetupError> {
        let fences = ask_fences(&mut self.console)?;
        self.template.repeat(FENCE, fences.len());
        for (number, fence) in (0..).zip(fences) {
            let kind = match fence.kind {
                FenceKind::KeepIn => "keep-in",
                FenceKind::KeepOut => "keep-out",
            };
            self.set(FENCE, number, "kind", kind)?;
            let corners: Vec<Value> = fence
                .corners_m
                .iter()
                .map(|corner| Value::from(corner.to_vec()))
                .collect();
            self.set(FENCE, number, "corners_m", corners)?;
        }
        Ok(())
    }
}
