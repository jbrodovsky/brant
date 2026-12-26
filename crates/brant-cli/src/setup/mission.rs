//! The questions about a mission, and about the fences that a mission and a route have.

use std::io::{BufRead, Write};
use std::path::PathBuf;

use brant_flight::{MOST_FENCES, MOST_ITEMS};

use super::SetupError;
use super::console::{Choice, Console};
use crate::config::{FenceConfig, FenceKind, ItemConfig, MissionConfig};

/// The farthest that a place can be from the start, in metres.
pub(super) const FAR: f64 = 100_000.0;
/// The highest that a place can be above the start, in metres.
pub(super) const HIGH: f64 = 20_000.0;
/// The lowest that a vehicle can be asked to fly, in metres above the start.
const LOW: f64 = 1.0;
/// A place with a loiter, the return and the landing.
const ITEMS_OF_THE_LAST_PLACE: usize = 4;

/// How a mission ends.
const ENDS: [Choice<bool>; 2] = [
    Choice {
        value: true,
        name: "return",
        about: "it flies back along its waypoints, and lands where it took off",
    },
    Choice {
        value: false,
        name: "land-there",
        about: "it lands at its last waypoint",
    },
];

const FENCES: [Choice<FenceKind>; 2] = [
    Choice {
        value: FenceKind::KeepIn,
        name: "keep-in",
        about: "it has to stay inside",
    },
    Choice {
        value: FenceKind::KeepOut,
        name: "keep-out",
        about: "it has to stay outside",
    },
];

/// Asks in `output` for a mission, reads the answers from `input`, and writes the mission file.
///
/// An empty answer takes the default. One that can't be used is asked for again. If the file can't be written to `file`, or if
/// that is `None`, its name is asked for. Returns the name of the file.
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
/// use brant_cli::setup::guide_mission;
///
/// let path = guide_mission(io::stdin().lock(), io::stdout().lock(), None)?;
/// assert!(path.exists());
/// # Ok::<(), brant_cli::setup::SetupError>(())
/// ```
pub fn guide_mission(input: impl BufRead, output: impl Write, file: Option<PathBuf>) -> Result<PathBuf, SetupError> {
    SetupError::refuse_existing(file.as_deref())?;
    let mut console = Console::new(input, output);
    console.say("This makes a mission file. Enter takes what is in [brackets].")?;
    let text = ask_mission(&mut console)?;
    console.write_file(file, "The mission file to write", "mission.toml", &text)
}

/// Asks for a mission. Returns the text of its file.
pub(super) fn ask_mission<R: BufRead, W: Write>(console: &mut Console<R, W>) -> Result<String, SetupError> {
    console.say("\nPlaces and heights are in metres from the start, where it takes off.")?;
    let height_m = console.number("How high it climbs first", 60.0, LOW..=HIGH)?;
    let mut mission = MissionConfig {
        item: vec![ItemConfig::TakeOff { height_m }],
        fence: Vec::new(),
    };
    let mut suggested = [800.0, 300.0, 100.0];
    loop {
        let [north, east, height] = ask_waypoint(console, &mut mission, suggested)?;
        let is_full = mission.item.len().saturating_add(ITEMS_OF_THE_LAST_PLACE) > MOST_ITEMS;
        if is_full || !console.confirm("Another waypoint?", false)? {
            break;
        }
        // Any place that isn't the last one.
        suggested = [north, (east + 500.0).min(FAR), height];
    }
    if console.choose("How does it end?", &ENDS, "return")? {
        mission.item.push(ItemConfig::Return {});
    }
    mission.item.push(ItemConfig::Land {});
    mission.fence = ask_fences(console)?;
    Ok(format!(
        "# A mission, which a flight names under `[mission]`.\n\
         #\n\
         # Places and heights are in metres from the start, where the vehicle takes off. The\n\
         # items are done one after the other.\n\
         \n\
         {mission}"
    ))
}

/// Asks for a waypoint until the mission can have it, and how long to stay there. Returns where it is.
fn ask_waypoint<R: BufRead, W: Write>(
    console: &mut Console<R, W>,
    mission: &mut MissionConfig,
    [north, east, height]: [f64; 3],
) -> Result<[f64; 3], SetupError> {
    loop {
        console.say("\nWhere does it fly?")?;
        let north_m = console.number("How far north", north, -FAR..=FAR)?;
        let east_m = console.number("How far east", east, -FAR..=FAR)?;
        let height_m = console.number("How high", height, LOW..=HIGH)?;
        let mut with_it = mission.clone();
        with_it.item.push(ItemConfig::Waypoint {
            north_m,
            east_m,
            height_m,
        });
        let mut whole = with_it.clone();
        whole.item.push(ItemConfig::Land {});
        if let Err(error) = whole.mission() {
            console.say(&format!("  It can't fly there: {}.", error.problem))?;
            continue;
        }
        *mission = with_it;
        let seconds = console.number("How long it stays there, in seconds (0 flies on)", 0.0, 0.0..=1e5)?;
        if seconds > 0.0 {
            let question = "The radius of the circle that a fixed-wing flies there";
            let radius_m = console.number(question, 200.0, 1.0..=FAR)?;
            mission.item.push(ItemConfig::Loiter { seconds, radius_m });
        }
        return Ok([north_m, east_m, height_m]);
    }
}

/// Asks for fences, each with four edges.
pub(super) fn ask_fences<R: BufRead, W: Write>(console: &mut Console<R, W>) -> Result<Vec<FenceConfig>, SetupError> {
    let mut fences = Vec::new();
    console.say("")?;
    while fences.len() < MOST_FENCES {
        let question = if fences.is_empty() {
            "Is there a fence?"
        } else {
            "Another fence?"
        };
        if !console.confirm(question, false)? {
            break;
        }
        let kind = console.choose("What is it for?", &FENCES, "keep-out")?;
        console.say("Its edges, in metres. You can give it another shape in the file.")?;
        let edge: f64 = match kind {
            FenceKind::KeepIn => 1500.0,
            FenceKind::KeepOut => 100.0,
        };
        let first = match kind {
            FenceKind::KeepIn => -edge,
            FenceKind::KeepOut => 400.0,
        };
        let last = FAR - 1.0;
        let south = console.number("How far north its southern edge is", first, -FAR..=last)?;
        let north = console.number(
            "How far north its northern edge is",
            south + 2.0 * edge,
            south + 1.0..=FAR,
        )?;
        let west = console.number("How far east its western edge is", -edge, -FAR..=last)?;
        let east = console.number("How far east its eastern edge is", west + 2.0 * edge, west + 1.0..=FAR)?;
        fences.push(FenceConfig {
            kind,
            corners_m: vec![[south, west], [north, west], [north, east], [south, east]],
        });
        console.say("")?;
    }
    Ok(fences)
}
