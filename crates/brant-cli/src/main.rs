//! The `brant` command-line tool.

use std::error::Error;
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::process::ExitCode;

use brant_cli::config::{FlightConfig, ItemConfig, MissionConfig, RouteConfig};
use brant_cli::drive::{self, DriveConfig};
use brant_cli::fly::{self, FlightError};
use brant_cli::plan::{plan_mission, write_mission};
use brant_world::FloorPlan;
use clap::{Parser, Subcommand};
use strapdown::nalgebra::Vector2;

/// Flights with the Brant autopilot in a simulator, routes for them, and a robot that maps rooms and drives through them.
#[derive(Debug, Parser)]
#[command(name = "brant", version, arg_required_else_help = true)]
struct Arguments {
    #[command(subcommand)]
    command: Command,
}

#[derive(Debug, Subcommand)]
enum Command {
    /// Fly a multirotor or a fixed-wing in a simulator, as a config file says, and print how it went.
    ///
    /// The config names legs to fly in the air, or a mission file from `plan` to fly from the ground to the ground. Or it
    /// opens the vehicle to a ground station that speaks MAVLink, such as QGroundControl, which plans the mission.
    ///
    /// The config also names a folder. Once the flight is over, it holds flight.mcap, a log with what the estimator was
    /// given, its solutions and reports, the truth and the actuators, and two plots, track.svg and height-airspeed.svg.
    /// The log can be replayed. A flight that ends badly leaves older ones as they were, and its log is
    /// failed-flight.mcap. It also prints how it went until then.
    Fly {
        /// The TOML config file. Paths in it are relative to the folder in which this command runs.
        config: PathBuf,
    },
    /// Plan a mission to a goal and back, around fences and hills, and write it to a file.
    ///
    /// The route file names the vehicle, the goal, the hills and the fences. If there is no way, the error says what is
    /// in it. The mission file appears once it is complete: a failed plan leaves an older one as it was.
    Plan {
        /// The TOML route file.
        route: PathBuf,
        /// The mission file to write, replacing any file there.
        #[arg(short, long, value_name = "FILE.toml")]
        output: PathBuf,
    },
    /// Let a robot map simulated rooms, and then drive where you say by that map.
    ///
    /// Without --rooms, it is an office of six rooms. The folder gets the map, and drive.svg, a plot with the way of the
    /// robot. It is an error if the robot gives a goal up or touches a wall.
    Drive {
        /// Where to go, north and east in metres, such as 7.5,9.5. Give it again for the next goal.
        #[arg(long, value_name = "NORTH,EAST", required = true, value_parser = place, allow_hyphen_values = true)]
        to: Vec<Vector2<f64>>,
        /// A TOML floor plan of your own.
        #[arg(long, value_name = "FILE.toml")]
        rooms: Option<PathBuf>,
        /// Another number gives other errors of the sensors.
        #[arg(long, default_value_t = 1)]
        seed: u64,
        /// The folder for the results, replacing older ones there.
        #[arg(short, long, value_name = "FOLDER", default_value = "target/drive")]
        output: PathBuf,
    },
}

/// Reads a place such as `7.5,9.5`.
fn place(text: &str) -> Result<Vector2<f64>, String> {
    let numbers = text.split_once(',').and_then(|(north, east)| {
        let number = |text: &str| text.trim().parse::<f64>().ok().filter(|number| number.is_finite());
        Some(Vector2::new(number(north)?, number(east)?))
    });
    numbers.ok_or_else(|| "it has to be two numbers with a comma between them, such as 7.5,9.5".into())
}

/// Does what `command` says.
fn execute(command: &Command) -> Result<String, Box<dyn Error>> {
    Ok(match command {
        Command::Fly { config } => fly_as(config)?,
        Command::Plan { route, output } => {
            let mission = plan_mission(&RouteConfig::read(route)?)?;
            write_mission(&mission, output)?;
            format!("{}: {}\n", output.display(), describe(&mission))
        }
        Command::Drive {
            to,
            rooms,
            seed,
            output,
        } => drive_as(&DriveConfig {
            plan: rooms.as_ref().map_or_else(FloorPlan::office, FloorPlan::load)?,
            goals: to.clone(),
            seed: *seed,
            output: output.clone(),
        })?,
    })
}

/// Drives as `config` says. Returns the summary, or prints it if the robot didn't get everywhere without touching a wall.
fn drive_as(config: &DriveConfig) -> Result<String, Box<dyn Error>> {
    let summary = drive::run(config)?;
    let plot = config.output.join("drive.svg");
    let text = format!("{summary}\nThe plot is {}.\n", plot.display());
    if summary.is_success() {
        return Ok(text);
    }
    print_to(io::stdout().lock(), &text)?;
    Err("the robot gave a goal up or touched a wall".into())
}

/// The way to the goal of `mission` in a few words.
fn describe(mission: &MissionConfig) -> String {
    let places = mission.item.iter().filter_map(|item| match *item {
        ItemConfig::Waypoint { north_m, east_m, .. } => Some([north_m, east_m]),
        _ => None,
    });
    let mut last = [0.0; 2];
    let mut length = 0.0;
    let mut count = 0_u32;
    for [north, east] in places {
        length += libm::hypot(north - last[0], east - last[1]);
        last = [north, east];
        count = count.saturating_add(1);
    }
    let waypoints = if count == 1 { "waypoint" } else { "waypoints" };
    format!("{count} {waypoints}, {:.2} km to the goal", length / 1e3)
}

/// Flies as the config file at `config` says. If that takes long, it says so first. Returns the summary, or prints how
/// it went so far if the flight ends badly.
fn fly_as(config: &Path) -> Result<String, Box<dyn Error>> {
    let config = FlightConfig::read(config)?;
    if let Some(warning) = fly::warning(&config)? {
        print_to(io::stderr().lock(), &format!("warning: {warning}\n"))?;
    }
    if let Some(mavlink) = &config.mavlink {
        let (address, listen) = (&mavlink.address, &mavlink.listen);
        let words = format!("The vehicle speaks MAVLink to {address} and listens at {listen}. Ctrl-C ends it.\n");
        print_to(io::stderr().lock(), &words)?;
    }
    let flown = fly::run(&config);
    if let Err(FlightError::EndedBadly { summary, .. }) = &flown {
        // If this can't be printed, the error still says why the flight ended.
        print_to(io::stdout().lock(), &format!("{summary}\n")).ok();
    }
    Ok(format!("{}\n", flown?))
}

/// Prints `text` to `stream`. That nobody reads a pipe any more, as after `| head`, is no error.
fn print_to(mut stream: impl Write, text: &str) -> io::Result<()> {
    match write!(stream, "{text}").and_then(|()| stream.flush()) {
        Err(cause) if cause.kind() == io::ErrorKind::BrokenPipe => Ok(()),
        printed => printed,
    }
}

fn main() -> ExitCode {
    let done = execute(&Arguments::parse().command).and_then(|results| {
        print_to(io::stdout().lock(), &results)
            .map_err(|cause| format!("the results are in place, but could not be printed: {cause}").into())
    });
    let Err(error) = done else {
        return ExitCode::SUCCESS;
    };
    // If this can't be printed either, the exit code still says it.
    print_to(io::stderr().lock(), &format!("error: {error}\n")).ok();
    ExitCode::FAILURE
}
