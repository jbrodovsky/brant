//! The questions about a mission, and about the fences that a mission and a route have.

use std::io::{BufRead, Write};
use std::path::PathBuf;

use brant_flight::{Fences, MOST_FENCES, MOST_ITEMS, Obstacle};
use strapdown::Geodetic;
use strapdown::LatitudeLongitude;
use strapdown::uom::si::f64::{Angle, Length};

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

/// What to change if the mission leads across a fence.
const CHANGES: [Choice<bool>; 2] = [
    Choice {
        value: true,
        name: "waypoint",
        about: "the place that it flies to there",
    },
    Choice {
        value: false,
        name: "fences",
        about: "all of them",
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
    while let Some((problem, item)) = conflict(&mission) {
        console.say(&format!("  It can't fly like that: {problem}."))?;
        revise(console, &mut mission, item)?;
    }
    Ok(format!(
        "# A mission, which a flight names under `[mission]`.\n\
         #\n\
         # Places and heights are in metres from the start, where the vehicle takes off. The\n\
         # items are done one after the other.\n\
         \n\
         {mission}"
    ))
}

/// Why `mission` can't be flown with its fences, and the number of the item that leads across one, if one does.
fn conflict(mission: &MissionConfig) -> Option<(String, Option<usize>)> {
    let items = match mission.mission() {
        Ok(items) => items,
        Err(error) => return Some((error.to_string(), None)),
    };
    let fences = match mission.geofences() {
        Ok(fences) => fences,
        Err(error) => return Some((error.to_string(), None)),
    };
    // Both are measured from the start, so any place on the Earth does.
    let equator = LatitudeLongitude {
        latitude: Angle::default(),
        longitude: Angle::default(),
    };
    let start = Geodetic::new(equator, Length::default()).ok()?;
    let checked = match Fences::new(start, &fences) {
        Ok(fences) => fences.check(&items),
        Err(error) => return Some((error.to_string(), None)),
    };
    let obstacle = checked.err()?;
    let item = match obstacle {
        Obstacle::CrossesFence { item, .. } => Some(item),
        _ => None,
    };
    Some((obstacle.to_string(), item))
}

/// Asks for another place for the item with this number, or for other fences.
fn revise<R: BufRead, W: Write>(
    console: &mut Console<R, W>,
    mission: &mut MissionConfig,
    item: Option<usize>,
) -> Result<(), SetupError> {
    let index = item.and_then(|number| number.checked_sub(1));
    let waypoint = index.and_then(|index| mission.item.get(index).copied().map(|item| (index, item)));
    // If the start is in a forbidden place, no waypoint can help.
    if let Some((
        index,
        ItemConfig::Waypoint {
            north_m,
            east_m,
            height_m,
        },
    )) = waypoint
        && console.choose("What do you want to change?", &CHANGES, "fences")?
    {
        let place = [north_m, east_m, height_m];
        ask_place(console, place, |waypoint| {
            let mut changed = mission.clone();
            if let Some(item) = changed.item.get_mut(index) {
                *item = waypoint;
            }
            changed
        })
        .map(|(changed, _)| *mission = changed)
    } else {
        mission.fence = ask_fences(console)?;
        Ok(())
    }
}

/// Asks for a place until the mission `with` it can be flown, but for its fences. Returns that mission and the place.
fn ask_place<R: BufRead, W: Write>(
    console: &mut Console<R, W>,
    [north, east, height]: [f64; 3],
    with: impl Fn(ItemConfig) -> MissionConfig,
) -> Result<(MissionConfig, [f64; 3]), SetupError> {
    loop {
        console.say("\nWhere does it fly?")?;
        let north_m = console.number("How far north", north, -FAR..=FAR)?;
        let east_m = console.number("How far east", east, -FAR..=FAR)?;
        let height_m = console.number("How high", height, LOW..=HIGH)?;
        let mission = with(ItemConfig::Waypoint {
            north_m,
            east_m,
            height_m,
        });
        match mission.mission() {
            Ok(_) => return Ok((mission, [north_m, east_m, height_m])),
            Err(error) => console.say(&format!("  It can't fly there: {}.", error.problem))?,
        }
    }
}

/// Asks for a waypoint until the mission can have it, and how long to stay there. Returns where it is.
fn ask_waypoint<R: BufRead, W: Write>(
    console: &mut Console<R, W>,
    mission: &mut MissionConfig,
    suggested: [f64; 3],
) -> Result<[f64; 3], SetupError> {
    let (whole, place) = ask_place(console, suggested, |waypoint| {
        let mut whole = mission.clone();
        whole.item.extend([waypoint, ItemConfig::Land {}]);
        whole
    })?;
    *mission = whole;
    // It lands only after the last one.
    mission.item.pop();
    let seconds = console.number("How long it stays there, in seconds (0 flies on)", 0.0, 0.0..=1e5)?;
    if seconds > 0.0 {
        let question = "The radius of the circle that a fixed-wing flies there";
        let radius_m = console.number(question, 200.0, 1.0..=FAR)?;
        mission.item.push(ItemConfig::Loiter { seconds, radius_m });
    }
    Ok(place)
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
