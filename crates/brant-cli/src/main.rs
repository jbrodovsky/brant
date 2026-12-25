//! The `brant` command-line tool.

use std::error::Error;
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::process::ExitCode;

use brant_cli::config::{FlightConfig, ItemConfig, MissionConfig, RouteConfig};
use brant_cli::fly::{self, FlightError};
use brant_cli::plan::{plan_mission, write_mission};
use clap::{Parser, Subcommand};

/// Flights with the Brant autopilot in a simulator, and routes for them.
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
    })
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
