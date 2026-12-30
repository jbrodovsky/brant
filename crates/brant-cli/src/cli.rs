//! The whole command line of `brant`.
//!
//! [`run`] does what the arguments of the program say. With an [extension](crate::extension), a program of another name or place is
//! `brant` with something added to its flights, drives and trips.

use std::error::Error;
use std::ffi::OsStr;
use std::fmt::Display;
use std::fs;
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::process::{self, ExitCode, Stdio};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread;

use crate::budget;
use crate::config::{
    ConfigError, DriveFile, FlightConfig, FrameKind, ItemConfig, MavlinkConfig, MissionConfig, Output, PlaceConfig,
    RecordConfig, RouteConfig, SailConfig, TagsConfig,
};
use crate::diagram::{Sheet, Viewer};
use crate::doctor;
use crate::drive::{self, DriveConfig, Stopped};
use crate::extension::{Extended, Extension, Table};
use crate::fly::{self, FlightError, FlightSummary};
use crate::outage::{self, OutageConfig};
use crate::plan::{plan_mission, write_mission};
use crate::record;
use crate::reference;
use crate::results;
use crate::sail;
use crate::setup::{self, FileKind};
use crate::tags::{self, LOCATION_HEADS};
use brant_doctor::{Severity, report};
use clap::{CommandFactory, Parser, Subcommand, ValueEnum};
use serde_json::{Value, json};
use strapdown_cli::config::ReplayConfig;
use strapdown_cli::replay::{self, Summary};

/// Flights with the Brant autopilot in a simulator, routes for them, a robot that maps rooms and drives through them, a boat, and
/// what is wrong in a flight log or a block diagram, and what a flight would have been like without GNSS. On Linux, it also
/// records real sensors. `brant setup` makes a config file to start from.
#[derive(Debug, Parser)]
#[command(name = "brant", version, arg_required_else_help = true)]
struct Arguments {
    #[command(subcommand)]
    command: Command,
}

#[derive(Debug, Subcommand)]
enum Command {
    /// Print a config file to start from, with every option, or make one from your answers.
    ///
    /// The file works as it is. What isn't needed is commented out, with its default and what it does.
    ///
    /// With --guided, it asks which vehicle flies, what, where, in which wind and with which parts, and writes the file
    /// with your answers in it. It has all other options too. For a route and a mission, it asks where to go, and what is in
    /// the way. A file that is there already is never replaced.
    Setup {
        /// What the file is for.
        #[arg(value_enum, default_value_t = SetupKind::Flight)]
        kind: SetupKind,
        /// Ask for the settings one by one. Not for a drive or a recording.
        #[arg(long)]
        guided: bool,
        /// Write to this new file. Without it, the file is printed, or --guided asks for a name.
        #[arg(short, long, value_name = "FILE.toml")]
        output: Option<PathBuf>,
    },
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
        /// Fly in a local frame, such as a room, whatever the config says: without GNSS, and by `[navigation.pose]`.
        ///
        /// Positions are then north, east and up of an origin of your own, which is nowhere on the Earth. The navigation still has
        /// all three dimensions: what is planar is only the frame.
        #[arg(long, conflicts_with = "geodetic")]
        planar: bool,
        /// Fly on the Earth, whatever the config says: from `[source.start]`, on the day `date`. This is the default.
        #[arg(long)]
        geodetic: bool,
        /// Which random numbers the sensors and the gusts get, instead of what the config says.
        #[arg(long)]
        seed: Option<u64>,
        /// The folder for the results, instead of the one in the config.
        #[arg(short, long, value_name = "FOLDER")]
        output: Option<PathBuf>,
        /// Write how it went as JSON to this file, too. Also if the flight ends badly.
        #[arg(long, value_name = "FILE.json")]
        json: Option<PathBuf>,
        /// Obey lines on the standard input while it runs: `pause`, `go on`, and `speed 4` for four seconds in one. It is for a
        /// program that starts this one, and needs `[mavlink]` in the config.
        #[arg(long)]
        pace_from_stdin: bool,
    },
    /// Say which error of a sensor costs a flight the most.
    ///
    /// It flies the config many times: with all errors, with each source of errors alone, and with none. The table has what
    /// each one costs, and how large the whole error would be with half of it, as with a better sensor. With `gnss_outage`
    /// in the config, that is the largest error of the position in the outage, and otherwise the RMS over the flight.
    ///
    /// It uses all cores of the computer, and writes no files.
    Budget {
        /// The TOML config file of the flight. Paths in it are relative to the folder in which this command runs.
        config: PathBuf,
        /// How many flights to fly with each set of errors. The first has the seed of the config, and the next one the next.
        #[arg(long, default_value_t = 20)]
        runs: u32,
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
    /// Let a robot map simulated rooms, or give it a map of them, and have it drive where you say by that map.
    ///
    /// It takes a config file with the same sections as that of `fly`, or just --to. The rooms are an office of six, unless
    /// there is a floor plan. With the map of an earlier drive in the [map] section of its config, the robot doesn't map them again, but
    /// finds itself on it.
    ///
    /// The folder gets drive.mcap, a log with what the sensors measured, the poses that the robot made of it and the truth, and a plot,
    /// track.svg. If the robot has made a map, that is there, too. It is an error if the robot gives a goal up, touches a wall, or stops
    /// before its last goal: because its lidar falls silent, it doesn't find itself on its map, or its autopilot gives up. Nor may it
    /// fail to come to rest in the end.
    Drive {
        /// The TOML config file. Paths in it are relative to the folder in which this command runs.
        config: Option<PathBuf>,
        /// Where to go, north and east in metres, such as 7.5,9.5. Give it again for the next goal. These take the place of
        /// all goals in the config.
        #[arg(long, value_name = "NORTH,EAST", required_unless_present = "config", value_parser = place,
            allow_hyphen_values = true)]
        to: Vec<PlaceConfig>,
        /// Navigate in the frame of the floor plan, which is nowhere on the Earth, whatever the config says. This is the default.
        #[arg(long, conflicts_with = "geodetic")]
        planar: bool,
        /// Navigate on the Earth, whatever the config says. It needs a config with `[navigation.origin]`: where the origin of the
        /// floor plan is. The log then has places on the Earth, and the map, the goals and `[map]` stay in metres on the plan.
        #[arg(long)]
        geodetic: bool,
        /// A TOML floor plan of your own, instead of the one in the config.
        #[arg(long, value_name = "FILE.toml")]
        rooms: Option<PathBuf>,
        /// Which random numbers the sensors get, instead of what the config says. Without a config, it is 1.
        #[arg(long)]
        seed: Option<u64>,
        /// The folder for the results, instead of the one in the config. Without a config, it is target/drive.
        #[arg(short, long, value_name = "FOLDER")]
        output: Option<PathBuf>,
        /// Obey lines on the standard input while it runs: `pause`, `go on`, and `speed 4` for four seconds in one. It is for a
        /// program that starts this one, and needs `[mavlink]` in the config.
        #[arg(long)]
        pace_from_stdin: bool,
    },
    /// Sail a boat through a mission in a simulator, as a config file says, and print how it went.
    ///
    /// The config has the same sections as that of `fly`, and names a mission file of the same kind. Its water can have a current and
    /// waves. The boat goes to the places of the mission, whatever their heights are, holds its place against the current, and comes
    /// back. If it loses its navigation, it stops its propellers.
    ///
    /// The folder that the config names gets sail.mcap, a log that can be replayed, and two plots, track.svg and speed-heading.svg.
    /// A trip that ends badly leaves older ones as they were, and its log is failed-sail.mcap.
    Sail {
        /// The TOML config file. Paths in it are relative to the folder in which this command runs.
        config: PathBuf,
        /// Sail in a local frame, such as a harbour, whatever the config says: without GNSS, on the level plane of the water. The boat
        /// goes by `[navigation.pose]`, or from `[navigation.start]` on by its `[[sensors.odometry]]`.
        #[arg(long, conflicts_with = "geodetic")]
        planar: bool,
        /// Sail on the Earth, whatever the config says: from `[source.start]`, on the day `date`. This is the default.
        #[arg(long)]
        geodetic: bool,
        /// Which random numbers the sensors and the waves get, instead of what the config says.
        #[arg(long)]
        seed: Option<u64>,
        /// The folder for the results, instead of the one in the config.
        #[arg(short, long, value_name = "FOLDER")]
        output: Option<PathBuf>,
        /// Write how it went as JSON to this file, too. Also if the trip ends badly.
        #[arg(long, value_name = "FILE.json")]
        json: Option<PathBuf>,
        /// Obey lines on the standard input while it runs: `pause`, `go on`, and `speed 4` for four seconds in one. It is for a
        /// program that starts this one, and needs `[mavlink]` in the config.
        #[arg(long)]
        pace_from_stdin: bool,
    },
    /// Read a GNSS receiver and an IMU on a Linux computer, navigate with them, and write a log that can be replayed.
    ///
    /// The config file says how they are connected: `brant setup record` prints one. The vehicle has to stand for 10 s at first.
    /// Then the log begins. It has all that the sensors measured and where the vehicle was by that. Ctrl-C ends it.
    ///
    /// No device ends the recording by falling silent. No driver has read a real device yet.
    Record {
        /// The TOML config file.
        config: PathBuf,
        /// The log to write. It has to be a new file.
        #[arg(short, long, value_name = "FILE.mcap")]
        output: PathBuf,
    },
    /// Say what is wrong with the navigation in a flight log of PX4, ArduPilot or Brant, and how it shows.
    ///
    /// Twelve rules look at the log, and each finding comes with its evidence, likely causes and what to do. A rule that
    /// lacks a signal says so. Nothing leaves this computer.
    ///
    /// The exit code is 0 if the log could be read, whatever is in it, and 1 if not. With `--fail-on`, it is 3 if there
    /// is a finding that bad.
    Doctor {
        /// The log: ULog (.ulg), DataFlash (.bin) or MCAP (.mcap).
        log: PathBuf,
        /// Write the report as one HTML page with plots to this file, too.
        #[arg(long, value_name = "FILE.html")]
        html: Option<PathBuf>,
        /// Write the report as JSON to this file, too.
        #[arg(long, value_name = "FILE.json")]
        json: Option<PathBuf>,
        /// End with the exit code 3 if a finding is this bad, or worse.
        #[arg(long, value_name = "SEVERITY")]
        fail_on: Option<FailOn>,
    },
    /// Turn a flight log into one that `strapdown replay` can run through other filters, or into a table for analysis.
    ///
    /// The name of the output says which. A .mcap file has the data of the IMU and the fixes of the first GNSS receiver,
    /// from 2 s before the first take-off on, and is made from a log of PX4 or ArduPilot. A .parquet file has a row for
    /// each number that the log has on the navigation, also from a log of Brant.
    ///
    /// The file appears once it is complete: if this fails, an older one stays as it was.
    Convert {
        /// The log: ULog (.ulg), DataFlash (.bin) or, for a table, MCAP (.mcap).
        log: PathBuf,
        /// The file to write, .mcap or .parquet, replacing any file there.
        #[arg(short, long, value_name = "FILE")]
        output: PathBuf,
        /// How long before the autopilot got a fix it was measured, in seconds, instead of what the log says.
        /// Only for a .mcap file: a table has the times at which the autopilot got them.
        #[arg(long, value_name = "SECONDS")]
        gnss_delay_s: Option<f64>,
    },
    /// Run a log through the navigation filters that a config file names, and print how they did.
    ///
    /// This is `strapdown replay`. The log is one of `fly` or `record`, or a .mcap file of `convert`. The config also
    /// names a folder. Once the replay is complete, it holds replay.mcap, a log with the solutions of each filter, and
    /// track.svg.
    Replay {
        /// The TOML config file. Paths in it are relative to the folder in which this command runs.
        config: PathBuf,
        /// Write how the filters did as JSON to this file, too.
        #[arg(long, value_name = "FILE.json")]
        json: Option<PathBuf>,
    },
    /// Check the block diagrams in a Rust file without compiling it, and show them in a browser while you write.
    ///
    /// It reads each `diagram!` in the file and says which wires are wrong: a wrong name, an open port, a loop without a
    /// `state`, or a change of rate that isn't written down. The types and units of the signals are only checked when you
    /// compile.
    ///
    /// With --watch, a page shows the drawings and marks the mistakes in them, again each time you save the file.
    /// It needs no network, and no other computer can reach it. Ctrl-C ends it.
    ///
    /// Without --watch, the exit code is 1 if there is a mistake.
    Diagram {
        /// The Rust file.
        file: PathBuf,
        /// Show the drawings in a browser until Ctrl-C.
        #[arg(short, long)]
        watch: bool,
        /// The port of the page. Without this, it is 7117, or any that is free if something else has that one.
        #[arg(long, requires = "watch")]
        port: Option<u16>,
        /// Only print the address of the page, and don't open the browser.
        #[arg(long, requires = "watch")]
        no_open: bool,
    },
    /// Say how far off the navigation in a flight log would have been without GNSS.
    ///
    /// A filter runs through the log with all fixes. Every few seconds in the air, a copy of it goes on without any, and its
    /// distance from the filter that still has them is how far off it is. It takes the same logs as `doctor`.
    Outage {
        /// The log: .ulg of PX4, .bin of ArduPilot, or .mcap of Brant.
        log: PathBuf,
        /// How long GNSS is lost each time, in whole seconds.
        #[arg(long, value_name = "SECONDS", default_value_t = 60)]
        length_s: u32,
        /// The time from the beginning of one loss to that of the next, in whole seconds. They may overlap.
        #[arg(long, value_name = "SECONDS", default_value_t = 10)]
        every_s: u32,
        /// Also draw the error over the time since the loss.
        #[arg(long, value_name = "FILE.svg")]
        plot: Option<PathBuf>,
        /// Write the errors as JSON to this file, too, for each second since the loss.
        #[arg(long, value_name = "FILE.json")]
        json: Option<PathBuf>,
        /// How many seconds a fix was on its way, instead of what the log says. Only for PX4 and ArduPilot.
        #[arg(long, value_name = "SECONDS")]
        gnss_delay_s: Option<f64>,
    },
    /// Say where pictures were taken, by the AprilTags in them.
    ///
    /// The config file says where the tags hang, and how the camera sits on the vehicle: `brant setup tags` prints one. It names the
    /// calibration file of the camera, from ROS or OpenCV. Only the family tag36h11 is read.
    ///
    /// A picture that doesn't say where it was taken gets a line with the reason.
    Tags {
        /// The TOML config file. Paths in it are relative to the folder in which this command runs.
        config: PathBuf,
        /// The pictures, PNG or JPEG, as the camera has taken them.
        #[arg(required = true, value_name = "PICTURE")]
        pictures: Vec<PathBuf>,
    },
    /// Print the reference of every command and option, as Markdown, for the user guide.
    ///
    /// It is made from the definitions of the options, so it can't differ from `--help`. `just docs-gen` writes it to
    /// docs/reference/cli.md.
    #[command(hide = true)]
    Reference,
    /// Print what has been added to this program, as JSON: the name of the extension, which is that of its table in the config of a
    /// flight, a drive or a trip, and a JSON Schema of that table. It is `null` if there is nothing.
    #[command(hide = true)]
    Extension,
}

/// The config files that `setup` can make.
#[derive(Clone, Copy, Debug, ValueEnum)]
enum SetupKind {
    /// A flight, for `brant fly`.
    Flight,
    /// A goal with what is in the way, for `brant plan`.
    Route,
    /// A mission file, which a flight can name.
    Mission,
    /// A drive through simulated rooms, for `brant drive`.
    Drive,
    /// A trip of a boat, for `brant sail`.
    Sail,
    /// The sensors of a Linux computer, for `brant record`.
    Record,
    /// A camera and where AprilTags hang, for `brant tags`.
    Tags,
}

/// The severity of a finding from which on the command fails.
#[derive(Clone, Copy, Debug, ValueEnum)]
enum FailOn {
    /// Any finding.
    Note,
    /// A warning, or something serious.
    Warning,
    /// Something serious.
    Serious,
}

/// The exit code for a finding that is as bad as `--fail-on` says. Those of errors are 1, and 2 for wrong arguments.
const FOUND: u8 = 3;

/// What a command prints, and its exit code.
struct Results {
    text: String,
    code: ExitCode,
}

impl From<String> for Results {
    fn from(text: String) -> Self {
        Self {
            text,
            code: ExitCode::SUCCESS,
        }
    }
}

/// Reads a place such as `7.5,9.5`.
fn place(text: &str) -> Result<PlaceConfig, String> {
    let numbers = text.split_once(',').and_then(|(north, east)| {
        let number = |text: &str| text.trim().parse::<f64>().ok().filter(|number| number.is_finite());
        Some(PlaceConfig {
            north_m: number(north)?,
            east_m: number(east)?,
        })
    });
    numbers.ok_or_else(|| "it has to be two numbers with a comma between them, such as 7.5,9.5".into())
}

/// Does what `command` says. The `extension` can take part in a flight, a drive or a trip.
fn execute(command: &Command, extension: Option<&dyn Extension>) -> Result<Results, Box<dyn Error>> {
    Ok(match command {
        Command::Setup { kind, guided, output } => set_up(*kind, *guided, output.as_deref())?.into(),
        Command::Fly {
            config,
            planar,
            geodetic,
            seed,
            output,
            json,
            pace_from_stdin,
        } => {
            let (mut config, table) = flight_file(config, asked_frame(*planar, *geodetic), extension)?;
            replace(&mut config.source.seed, *seed);
            replace(&mut config.output.folder, output.clone());
            obey_stdin(*pace_from_stdin, config.mavlink.as_ref())?;
            fly_as(&config, extension.zip(table), json.as_deref())?.into()
        }
        Command::Extension => format!("{:#}\n", describe_extension(extension)).into(),
        Command::Reference => reference::markdown(&Arguments::command()).into(),
        Command::Budget { config, runs } => budget::run(&FlightConfig::read(config)?, *runs)?.to_string().into(),
        Command::Plan { route, output } => {
            let mission = plan_mission(&RouteConfig::read(route)?)?;
            write_mission(&mission, output)?;
            format!("{}: {}\n", output.display(), describe(&mission)).into()
        }
        Command::Drive {
            config,
            to,
            planar,
            geodetic,
            rooms,
            seed,
            output,
            pace_from_stdin,
        } => {
            let (mut config, table) = drive_file(config.as_deref(), asked_frame(*planar, *geodetic), extension)?;
            replace(&mut config.goal, (!to.is_empty()).then(|| to.clone()));
            replace(&mut config.source.seed, *seed);
            replace(&mut config.output.folder, output.clone());
            config.source.rooms = rooms.clone().or(config.source.rooms);
            obey_stdin(*pace_from_stdin, config.mavlink.as_ref())?;
            drive_as(&DriveConfig::try_from(&config)?, extension.zip(table))?.into()
        }
        Command::Sail {
            config,
            planar,
            geodetic,
            seed,
            output,
            json,
            pace_from_stdin,
        } => {
            let (mut config, table) = sail_file(config, asked_frame(*planar, *geodetic), extension)?;
            replace(&mut config.source.seed, *seed);
            replace(&mut config.output.folder, output.clone());
            obey_stdin(*pace_from_stdin, config.mavlink.as_ref())?;
            sail_as(&config, extension.zip(table), json.as_deref())?.into()
        }
        Command::Tags { config, pictures } => locate(&TagsConfig::read(config)?, pictures)?.into(),
        Command::Record { config, output } => record_to(&RecordConfig::read(config)?, output)?.into(),
        Command::Doctor {
            log,
            html,
            json,
            fail_on,
        } => examine(log, html.as_deref(), json.as_deref(), *fail_on)?,
        Command::Convert {
            log,
            output,
            gnss_delay_s,
        } => convert(log, output, *gnss_delay_s)?.into(),
        Command::Outage {
            log,
            length_s,
            every_s,
            plot,
            json,
            gnss_delay_s,
        } => {
            let config = OutageConfig {
                length_s: *length_s,
                every_s: *every_s,
            };
            let outages = outage::examine(log, config, *gnss_delay_s)?;
            if let Some(path) = plot {
                outage::write_plot(&outages, log, path)?;
            }
            if let Some(path) = json {
                results::write(&results::outages(&outages), path)?;
            }
            outages.to_string().into()
        }
        Command::Replay { config, json } => replay(&ReplayConfig::read(config)?, json.as_deref())?.into(),
        Command::Diagram { file, watch: false, .. } => check_diagrams(file)?,
        Command::Diagram {
            file, port, no_open, ..
        } => watch_diagrams(file, *port, !no_open)?,
    })
}

/// The frame that somebody asked for with `--planar` or `--geodetic`.
const fn asked_frame(planar: bool, geodetic: bool) -> Option<FrameKind> {
    match (planar, geodetic) {
        (true, _) => Some(FrameKind::Local),
        (false, true) => Some(FrameKind::Geodetic),
        (false, false) => None,
    }
}

/// Reads a config: `with` the name of the `extension` if there is one, and otherwise the `plain` way. Prints what to say about it.
fn read_for<C>(
    extension: Option<&dyn Extension>,
    with: impl FnOnce(&str) -> Result<Extended<C>, ConfigError>,
    plain: impl FnOnce() -> Result<(C, Option<String>), ConfigError>,
) -> Result<(C, Option<Table>), Box<dyn Error>> {
    let (config, unused, table) = if let Some(extension) = extension {
        let Extended { config, unused, table } = with(extension.name())?;
        (config, unused, table)
    } else {
        let (config, unused) = plain()?;
        (config, unused, None)
    };
    warn_of(unused.as_deref())?;
    Ok((config, table))
}

/// What a program can ask about the `extension`.
fn describe_extension(extension: Option<&dyn Extension>) -> Value {
    extension.map_or(
        Value::Null,
        |extension| json!({"name": extension.name(), "schema": extension.schema()}),
    )
}

/// The config of a flight from the file at `path`, in the frame that somebody `asked` for, with the table of the `extension`.
fn flight_file(
    path: &Path,
    asked: Option<FrameKind>,
    extension: Option<&dyn Extension>,
) -> Result<(FlightConfig, Option<Table>), Box<dyn Error>> {
    read_for(
        extension,
        |name| FlightConfig::read_extended(path, asked, name),
        || FlightConfig::read_in(path, asked),
    )
}

/// The same for the trip of a boat.
fn sail_file(
    path: &Path,
    asked: Option<FrameKind>,
    extension: Option<&dyn Extension>,
) -> Result<(SailConfig, Option<Table>), Box<dyn Error>> {
    read_for(
        extension,
        |name| SailConfig::read_extended(path, asked, name),
        || SailConfig::read_in(path, asked),
    )
}

/// The config of a drive from the file at `path`, or the usual one, in the frame that somebody `asked` for, with the table of the
/// `extension`.
fn drive_file(
    path: Option<&Path>,
    asked: Option<FrameKind>,
    extension: Option<&dyn Extension>,
) -> Result<(DriveFile, Option<Table>), Box<dyn Error>> {
    let Some(path) = path else {
        let mut config = DriveFile::new("target/drive".into());
        config.navigation.frame = asked;
        return Ok((config, None));
    };
    read_for(
        extension,
        |name| DriveFile::read_extended(path, asked, name),
        || DriveFile::read_in(path, asked),
    )
}

/// Prints a warning, if there is one.
fn warn_of(warning: Option<&str>) -> Result<(), Box<dyn Error>> {
    if let Some(warning) = warning {
        print_to(io::stderr().lock(), &format!("warning: {warning}\n"))?;
    }
    Ok(())
}

/// Puts what somebody gave on the command line in the place of what a config says.
fn replace<T>(setting: &mut T, given: Option<T>) {
    if let Some(given) = given {
        *setting = given;
    }
}

/// Says what is wrong with the diagrams in `file`.
fn check_diagrams(file: &Path) -> Result<Results, Box<dyn Error>> {
    let sheet = read_diagrams(file)?;
    Ok(Results {
        text: sheet.report(&file.to_string_lossy()),
        code: if sheet.has_mistakes() {
            ExitCode::FAILURE
        } else {
            ExitCode::SUCCESS
        },
    })
}

fn read_diagrams(file: &Path) -> Result<Sheet, Box<dyn Error>> {
    let text = fs::read_to_string(file).map_err(|cause| format!("{}: {cause}", file.display()))?;
    Ok(Sheet::of(&text))
}

/// The usual port of the page, so that one that is still open goes on when the command runs again.
const USUAL_PORT: u16 = 7117;

/// Shows the diagrams in `file` in a browser, and prints what is wrong each time it changes. It ends only with an error.
fn watch_diagrams(file: &Path, port: Option<u16>, open: bool) -> Result<Results, Box<dyn Error>> {
    // A wrong name of the file is an error now, and not a page that waits for it.
    read_diagrams(file)?;
    let viewer = match port {
        Some(port) => Viewer::open(port).map_err(|cause| format!("port {port}: {cause}"))?,
        None => Viewer::open(USUAL_PORT).or_else(|_| Viewer::open(0))?,
    };
    let url = viewer.url();
    print_to(
        io::stdout().lock(),
        &format!("The diagrams are at {url} until you press Ctrl-C.\n"),
    )?;
    let mut to_open = open.then_some(url);
    let ended = viewer.show(file, |sheet| {
        if let Some(url) = to_open.take() {
            open_browser(&url);
        }
        print_to(
            io::stdout().lock(),
            &format!("\n{}", sheet.report(&file.to_string_lossy())),
        )
    });
    match ended? {}
}

/// Lets whoever started this program say how fast the time of the vehicle passes, until the standard input ends. That is, if it
/// `is_asked` for.
fn obey_stdin(is_asked: bool, mavlink: Option<&MavlinkConfig>) -> Result<(), Box<dyn Error>> {
    if !is_asked {
        return Ok(());
    }
    let Some(mavlink) = mavlink else {
        return Err(
            "--pace-from-stdin: there is no [mavlink] in the config, and only then a run takes as long as it says"
                .into(),
        );
    };
    let pace = mavlink.pace.clone();
    let obey = move || {
        for line in io::stdin().lines().map_while(Result::ok) {
            if let Err(error) = pace.obey(&line) {
                // Nobody may be there to read it.
                writeln!(io::stderr(), "{error}").ok();
            }
        }
    };
    thread::Builder::new().name("pace".to_owned()).spawn(obey)?;
    Ok(())
}

/// Opens the page in the browser. If there is none, the address is in the terminal.
fn open_browser(url: &str) {
    let program = if cfg!(target_os = "macos") {
        "open"
    } else if cfg!(windows) {
        "explorer"
    } else {
        "xdg-open"
    };
    let mut command = process::Command::new(program);
    let command = command
        .arg(url)
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null());
    command.spawn().ok();
}

/// Makes a config file. Returns the file itself if there is no `output` to write it to, and otherwise what to do with it.
fn set_up(kind: SetupKind, guided: bool, output: Option<&Path>) -> Result<String, Box<dyn Error>> {
    if guided {
        return match kind {
            SetupKind::Flight => guide(output),
            SetupKind::Route => guide_route(output),
            SetupKind::Mission => {
                let path = setup::guide_mission(io::stdin().lock(), io::stdout().lock(), output.map(Path::to_owned))?;
                Ok(format!("\n{}", mission_is_ready(&path)))
            }
            SetupKind::Drive => Err(no_questions("a drive")),
            SetupKind::Sail => Err(no_questions("a trip of a boat")),
            SetupKind::Record => Err(no_questions("a recording")),
            SetupKind::Tags => Err(no_questions("tags")),
        };
    }
    let file = match kind {
        SetupKind::Flight => FileKind::Flight,
        SetupKind::Route => FileKind::Route,
        SetupKind::Mission => FileKind::Mission,
        SetupKind::Drive => FileKind::Drive,
        SetupKind::Sail => FileKind::Sail,
        SetupKind::Record => FileKind::Record,
        SetupKind::Tags => FileKind::Tags,
    };
    let Some(output) = output else {
        return Ok(file.template().to_owned());
    };
    setup::write_new(output, file.template())?;
    let path = output.display();
    Ok(match kind {
        SetupKind::Flight => format!("{path} is ready. Fly it with: brant fly {path}\n"),
        SetupKind::Route => format!("{path} is ready. Plan it with: brant plan {path} -o mission.toml\n"),
        SetupKind::Mission => mission_is_ready(output),
        SetupKind::Drive => format!("{path} is ready. Drive it with: brant drive {path}\n"),
        SetupKind::Sail => format!(
            "{path} is ready. Make its mission with: brant setup mission -o mission.toml\nThen sail it with: brant sail {path}\n"
        ),
        SetupKind::Record => {
            format!("Say in {path} how your sensors are connected. Then: brant record {path} -o drive.mcap\n")
        }
        SetupKind::Tags => format!("Say in {path} where your tags hang. Then: brant tags {path} picture.png\n"),
    })
}

fn no_questions(about: &str) -> Box<dyn Error> {
    format!("there is no --guided for {about}: leave it out for a file with every option").into()
}

fn mission_is_ready(path: &Path) -> String {
    let path = path.display();
    format!("{path} is ready. Name it under [mission] in the config of a flight.\n")
}

/// Asks for a route, and writes it. Says what to do next, or what is in the way.
fn guide_route(output: Option<&Path>) -> Result<String, Box<dyn Error>> {
    let path = setup::guide_route(io::stdin().lock(), io::stdout().lock(), output.map(Path::to_owned))?;
    let config = RouteConfig::read(&path)?;
    let path = path.display();
    Ok(match plan_mission(&config) {
        Ok(_) => format!("\n{path} is ready. Plan it with: brant plan {path} -o mission.toml\n"),
        Err(error) => format!("\n{path} is written, but there is no way like that: {error}\n"),
    })
}

/// Asks for the settings of a flight, and writes them. Says what to do next, or why the flight can't be flown like that.
fn guide(output: Option<&Path>) -> Result<String, Box<dyn Error>> {
    let made = setup::guide(io::stdin().lock(), io::stdout().lock(), output.map(Path::to_owned))?;
    let path = made.path.display();
    if let Some(mission) = made.mission.filter(|mission| !mission.exists()) {
        let mission = mission.display();
        return Ok(format!(
            "\n{path} is ready, but there is no {mission} yet. Make one with: brant setup mission -o {mission}\n\
             Then fly it with: brant fly {path}\n"
        ));
    }
    Ok(match fly::check(&FlightConfig::read(&made.path)?) {
        Ok(()) => format!("\n{path} is ready. Fly it with: brant fly {path}\n"),
        Err(error) => format!("\n{path} is written, but it isn't ready to fly: {error}\n"),
    })
}

/// Turns the `log` into what the name of the `output` says, and tells what was written.
fn convert(log: &Path, output: &Path, gnss_delay: Option<f64>) -> Result<String, Box<dyn Error>> {
    match output.extension().and_then(OsStr::to_str) {
        Some("mcap") => Ok(brant_logs::convert(log, output, gnss_delay)?.to_string()),
        Some("parquet") if gnss_delay.is_some() => Err("--gnss-delay-s is only for a .mcap file".into()),
        Some("parquet") => Ok(brant_logs::export(log, output)?.to_string()),
        _ => Err(format!("{}: the output has to end in .mcap or .parquet", output.display()).into()),
    }
}

/// Says what is wrong in the `log`, and writes the reports that are asked for.
fn examine(
    log: &Path,
    html: Option<&Path>,
    json: Option<&Path>,
    fail_on: Option<FailOn>,
) -> Result<Results, Box<dyn Error>> {
    let diagnosis = doctor::examine(log)?;
    if let Some(path) = html {
        doctor::write_html(&diagnosis, log, path)?;
    }
    if let Some(path) = json {
        doctor::write_json(&diagnosis, log, path)?;
    }
    let limit = fail_on.map(|severity| match severity {
        FailOn::Note => Severity::Note,
        FailOn::Warning => Severity::Warning,
        FailOn::Serious => Severity::Serious,
    });
    let is_that_bad = limit.zip(diagnosis.worst).is_some_and(|(limit, worst)| worst >= limit);
    Ok(Results {
        text: report::text(&diagnosis),
        code: if is_that_bad {
            ExitCode::from(FOUND)
        } else {
            ExitCode::SUCCESS
        },
    })
}

/// Drives as `config` says. Returns the summary, or prints it if the robot didn't get everywhere without touching a wall.
fn drive_as(config: &DriveConfig, extension: Option<(&dyn Extension, Table)>) -> Result<String, Box<dyn Error>> {
    tell_of(config.mavlink.as_ref())?;
    let summary = match extension {
        Some((extension, table)) => drive::run_extended(config, extension, table),
        None => drive::run(config),
    }?;
    let text = with_folder(&summary, &config.output);
    if summary.is_success() {
        return Ok(text);
    }
    print_to(io::stdout().lock(), &text)?;
    Err(match &summary.stopped {
        Some(why @ Stopped::StillArmed) => format!("the drive has no end: {why}"),
        Some(why) => format!("the robot stopped before its last goal: {why}"),
        None => "the robot gave a goal up or touched a wall".to_owned(),
    }
    .into())
}

/// Says where each picture was taken, one line for each.
fn locate(config: &TagsConfig, pictures: &[PathBuf]) -> Result<String, Box<dyn Error>> {
    let locator = tags::tag_locator(config)?;
    let mut lines = vec![LOCATION_HEADS.to_owned()];
    for picture in pictures {
        let location = tags::locate_picture(&locator, picture)?;
        lines.push(tags::location_line(picture, &location));
    }
    Ok(format!("{}\n", lines.join("\n")))
}

/// Records until Ctrl-C, and says meanwhile how it goes. Returns what is in the log.
fn record_to(config: &RecordConfig, output: &Path) -> Result<String, Box<dyn Error>> {
    let is_over = Arc::new(AtomicBool::new(false));
    for signal in [signal_hook::consts::SIGINT, signal_hook::consts::SIGTERM] {
        signal_hook::flag::register(signal, Arc::clone(&is_over))?;
    }
    print_to(
        io::stderr().lock(),
        "Let the vehicle stand. Ctrl-C ends the recording.\n",
    )?;
    let summary = record::record(
        config,
        output,
        || is_over.load(Ordering::Relaxed),
        // That nobody can read this is no reason to lose the recording.
        |line| print_to(io::stderr().lock(), &format!("{line}\n")).unwrap_or(()),
    )?;
    Ok(format!("{summary}\n"))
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

/// Flies as `config` says. If that takes long, it says so first. Returns the summary, or prints how
/// it went so far if the flight ends badly.
fn fly_as(
    config: &FlightConfig,
    extension: Option<(&dyn Extension, Table)>,
    json: Option<&Path>,
) -> Result<String, Box<dyn Error>> {
    warn_of(fly::warning(config)?.as_deref())?;
    tell_of(config.mavlink.as_ref())?;
    let ended = match extension {
        Some((extension, table)) => fly::run_extended(config, extension, table),
        None => fly::run(config),
    };
    report(ended, json, &config.output)
}

/// Says where a ground station finds the vehicle, if one commands it.
fn tell_of(mavlink: Option<&MavlinkConfig>) -> Result<(), Box<dyn Error>> {
    if let Some(MavlinkConfig { address, listen, .. }) = mavlink {
        let words = format!("The vehicle speaks MAVLink to {address} and listens at {listen}. Ctrl-C ends it.\n");
        print_to(io::stderr().lock(), &words)?;
    }
    Ok(())
}

/// Sails as `config` says, and reports as [`fly_as`] does.
fn sail_as(
    config: &SailConfig,
    extension: Option<(&dyn Extension, Table)>,
    json: Option<&Path>,
) -> Result<String, Box<dyn Error>> {
    warn_of(sail::warning(config)?.as_deref())?;
    tell_of(config.mavlink.as_ref())?;
    let ended = match extension {
        Some((extension, table)) => sail::run_extended(config, extension, table),
        None => sail::run(config),
    };
    report(ended, json, &config.output)
}

/// Says how a flight or a trip went, and writes it to `json` too. If it ended badly, this prints how it went so far.
fn report(
    ended: Result<FlightSummary, FlightError>,
    json: Option<&Path>,
    output: &Output,
) -> Result<String, Box<dyn Error>> {
    if let Err(FlightError::EndedBadly { summary, cause, .. }) = &ended {
        // If this can't be printed, the error still says why the flight ended.
        print_to(io::stdout().lock(), &format!("{summary}\n")).ok();
        if let Some(path) = json {
            results::write(&results::flight(summary, Some(cause)), path)?;
        }
    }
    let summary = ended?;
    if let Some(path) = json {
        results::write(&results::flight(&summary, None), path)?;
    }
    Ok(with_folder(summary, output))
}

/// Runs a log through the filters that `config` names, and says how they did.
fn replay(config: &ReplayConfig, json: Option<&Path>) -> Result<String, Box<dyn Error>> {
    let summaries = replay::run(config)?;
    // These are about recordings, and would say little about errors that were asked for.
    for warning in summaries
        .iter()
        .filter(|_| config.corrupt.is_none())
        .filter_map(Summary::warning)
    {
        print_to(io::stderr().lock(), &format!("warning: {warning}\n"))?;
    }
    if let Some(path) = json {
        results::write(&results::replay(&summaries), path)?;
    }
    Ok(with_folder(replay::summary_table(&summaries), &config.output))
}

/// A `summary`, and where the rest of the results is.
fn with_folder(summary: impl Display, output: &Output) -> String {
    format!("{summary}\nThe log and the plots are in {}.\n", output.folder.display())
}

/// Prints `text` to `stream`. That nobody reads a pipe any more, as after `| head`, is no error.
fn print_to(mut stream: impl Write, text: &str) -> io::Result<()> {
    match write!(stream, "{text}").and_then(|()| stream.flush()) {
        Err(cause) if cause.kind() == io::ErrorKind::BrokenPipe => Ok(()),
        printed => printed,
    }
}

/// Does what the arguments of this program say, and prints the results or the error. An `extension` can take part in what
/// `fly`, `drive` and `sail` simulate.
pub fn run(extension: Option<&dyn Extension>) -> ExitCode {
    let done = execute(&Arguments::parse().command, extension).and_then(|results| {
        print_to(io::stdout().lock(), &results.text)
            .map_err(|cause| format!("the results are in place, but could not be printed: {cause}"))?;
        Ok(results.code)
    });
    let error = match done {
        Ok(code) => return code,
        Err(error) => error,
    };
    // If this can't be printed either, the exit code still says it.
    print_to(io::stderr().lock(), &format!("error: {error}\n")).ok();
    ExitCode::FAILURE
}
