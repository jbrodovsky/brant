//! The whole command line of `brant`.
//!
//! [`run`] does what the arguments of the program say. With an [extension](crate::extension), a program of another name or place is
//! `brant` with something added to its flights, drives and trips.

use std::error::Error;
use std::ffi::OsStr;
use std::fmt::{Display, Write as _};
use std::fs;
use std::io::{self, BufReader, Write};
use std::net::ToSocketAddrs;
use std::path::{Path, PathBuf};
use std::process::{self, ExitCode, Stdio};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread;

use crate::board::{self, Runner};
use crate::budget;
use crate::config::{
    ConfigError, Date, DriveFile, DriveSource, EstimatorConfig, FlightConfig, FlightSource, FrameKind, MavlinkConfig,
    Output, PlaceConfig, RecordConfig, SailConfig, SailSource, SensorsConfig, StartUncertaintyConfig, files_of,
};
use crate::consistency;
use crate::covariance;
use crate::diagram::{Sheet, Viewer};
use crate::doctor;
use crate::drive::{self, DriveConfig, DriveReplayConfig};
use crate::extension::{BlockKind, Extended, Extension, Table};
use crate::fly::{self, FlightError, FlightSummary, Medium};
use crate::imu_noise::{self, ImuNoiseRecord};
use crate::outage::{self, OutageConfig};
use crate::poses::{self, PoseAxes, PoseTiming, PosesConfig};
use crate::record;
use crate::reference;
use crate::results;
use crate::sail;
use crate::settings;
use crate::setup::{self, FileKind};
use crate::signals::{self, LoopRecord};
use crate::states;
use crate::study::Study;
use crate::tags::{self, LOCATION_HEADS};
use crate::timing::{self, Timing};
use brant::doctor::{Severity, report};
use clap::{Args, CommandFactory, Parser, Subcommand, ValueEnum};
use serde::Serialize;
use serde_json::{Value, json};
use strapdown_cli::config::{ReplayConfig, Source};
use strapdown_cli::replay::{self, Summary};

/// Flights with the Brant autopilot in a simulator, routes for them, a robot that maps rooms and drives through them, a boat, and
/// what is wrong in a flight log or a block diagram, and what a flight would have been like without GNSS. On Linux, it also
/// records real sensors. `brant setup` makes a config file to start from.
#[derive(Debug, Parser)]
#[command(
    name = "brant",
    version,
    arg_required_else_help = true,
    disable_help_subcommand = true
)]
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
    /// with your answers in it. It has all other options too. For a mission, it asks where to go and what is in the way.
    /// A file that is there already is never replaced.
    Setup {
        /// What the file is for.
        #[arg(value_enum, default_value_t = SetupKind::Flight)]
        kind: SetupKind,
        /// Ask for the settings one by one, for a flight or a mission.
        #[arg(long)]
        guided: bool,
        /// Write to this new file. Without it, the file is printed, or --guided asks for a name.
        #[arg(short, long, value_name = "FILE.toml")]
        output: Option<PathBuf>,
    },
    /// Fly a multirotor or a fixed-wing in a simulator, or replay a recorded flight log, and print how it went.
    ///
    /// For a simulation, the config names legs to fly in the air, or a mission or planned route to fly from the ground to
    /// the ground, or opens the vehicle to a ground station that speaks MAVLink, such as QGroundControl. Once the flight is
    /// over, the output folder holds flight.mcap, a log with what the estimator was given, its solutions and reports, the
    /// truth and the actuators, and two plots, track.svg and height-airspeed.svg. A flight that ends badly leaves older
    /// ones as they were, and its log is failed-flight.mcap.
    ///
    /// With `--replay <FILE.mcap>` or `[source] kind = "recording"` in the config, the command runs the single estimator
    /// over that recording and writes replay.mcap and track.svg.
    /// With `[source] kind = "hardware"`, it reads Linux devices until Ctrl-C and writes a new MCAP log.
    Fly {
        /// The TOML config file. Paths in it are relative to the folder in which this command runs.
        #[arg(required_unless_present = "replay")]
        config: Option<PathBuf>,
        /// Replay this recorded log instead of simulating, with the config's estimator (or EKF by default).
        #[arg(long, value_name = "FILE.mcap")]
        replay: Option<PathBuf>,
        /// Simulate in a local frame, overriding the config's frame.
        #[arg(long, conflicts_with_all = ["geodetic", "replay"])]
        planar: bool,
        /// Simulate in a geodetic frame, overriding the config's frame.
        #[arg(long, conflicts_with = "replay")]
        geodetic: bool,
        /// Which random numbers the sensors and the gusts get, instead of what the config says.
        #[arg(long)]
        seed: Option<u64>,
        /// The folder for the results, instead of the one in the config. Without a config, it is target/replay.
        #[arg(short, long, value_name = "FOLDER")]
        output: Option<PathBuf>,
        /// Write how it went as JSON to this file, too. Also if the flight ends badly.
        #[arg(long, value_name = "FILE.json")]
        json: Option<PathBuf>,
        /// Obey lines on the standard input while it runs: `pause`, `go on`, `speed 4` for four seconds in one, and `stop`. If the
        /// input ends, the run stops, too. It is for a program that starts this one, and needs `[mavlink]` in the config.
        #[arg(long)]
        pace_from_stdin: bool,
    },
    /// Let a robot map simulated rooms, or give it a map of them, and have it drive where you say by that map.
    ///
    /// It takes a config file with the same sections as that of `fly`, or just --to. The rooms are an office of six, unless
    /// there is a floor plan. With the map of an earlier drive in the [map] section of its config, the robot doesn't map them again, but
    /// finds itself on it. With the map.record of that drive, it also maps on.
    ///
    /// The folder gets drive.mcap, a log with what the sensors measured, the poses that the robot made of it and the truth, and a plot,
    /// track.svg. If the robot has made a map, that is there, too. It is an error if the robot gives a goal up, touches a wall, or stops
    /// before its last goal: because its lidar falls silent, it doesn't find itself on its map, or its autopilot gives up. Nor may it
    /// fail to come to rest in the end.
    /// With `--replay <FILE.mcap>` or `[source] kind = "recording"` in the config, the command replays the recorded drive
    /// log through the planar navigator and mapper, writing replay.mcap, map.yaml, map.pgm and track.svg.
    /// With `[source] kind = "hardware"`, it reads Linux devices until Ctrl-C and writes a new MCAP log.
    Drive {
        /// The TOML config file. Paths in it are relative to the folder in which this command runs.
        #[arg(required_unless_present_any = ["to", "replay"])]
        config: Option<PathBuf>,
        /// Replay this recorded drive log instead of simulating.
        #[arg(long, value_name = "FILE.mcap")]
        replay: Option<PathBuf>,
        /// Where to go, north and east in metres, such as 7.5,9.5. Give it again for the next goal. These take the place of
        /// all goals in the config.
        #[arg(long, value_name = "NORTH,EAST", value_parser = place, allow_hyphen_values = true)]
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
        /// The folder for the results, instead of the one in the config. Without a config, it is target/drive (or
        /// target/replay with --replay).
        #[arg(short, long, value_name = "FOLDER")]
        output: Option<PathBuf>,
        /// Write how it went as JSON to this file, too. Also if the drive ends badly.
        #[arg(long, value_name = "FILE.json")]
        json: Option<PathBuf>,
        /// Obey lines on the standard input while it runs: `pause`, `go on`, `speed 4` for four seconds in one, and `stop`. If the
        /// input ends, the run stops, too. It is for a program that starts this one, and needs `[mavlink]` in the config.
        #[arg(long)]
        pace_from_stdin: bool,
    },
    /// Sail a boat through a mission in a simulator, or replay a recorded log, and print how it went.
    ///
    /// For a simulation, the config has the same sections as that of `fly`, and names a mission file of the same kind. Its
    /// water can have a current and waves. The boat goes to the places of the mission, whatever their heights are, holds
    /// its place against the current, and comes back. If it loses its navigation, it stops its propellers. The output
    /// folder gets sail.mcap, a log that can be replayed, and two plots, track.svg and speed-heading.svg. A trip that ends
    /// badly leaves older ones as they were, and its log is failed-sail.mcap.
    ///
    /// With `--replay <FILE.mcap>` or `[source] kind = "recording"` in the config, the command runs the single estimator
    /// over that recording and writes replay.mcap and track.svg.
    /// With `[source] kind = "hardware"`, it reads Linux devices until Ctrl-C and writes a new MCAP log.
    Sail {
        /// The TOML config file. Paths in it are relative to the folder in which this command runs.
        #[arg(required_unless_present = "replay")]
        config: Option<PathBuf>,
        /// Replay this recorded log instead of simulating, with the config's estimator (or EKF by default).
        #[arg(long, value_name = "FILE.mcap")]
        replay: Option<PathBuf>,
        /// Simulate in a local frame, overriding the config's frame.
        #[arg(long, conflicts_with_all = ["geodetic", "replay"])]
        planar: bool,
        /// Simulate in a geodetic frame, overriding the config's frame.
        #[arg(long, conflicts_with = "replay")]
        geodetic: bool,
        /// Which random numbers the sensors and the waves get, instead of what the config says.
        #[arg(long)]
        seed: Option<u64>,
        /// The folder for the results, instead of the one in the config. Without a config, it is target/replay.
        #[arg(short, long, value_name = "FOLDER")]
        output: Option<PathBuf>,
        /// Write how it went as JSON to this file, too. Also if the trip ends badly.
        #[arg(long, value_name = "FILE.json")]
        json: Option<PathBuf>,
        /// Obey lines on the standard input while it runs: `pause`, `go on`, `speed 4` for four seconds in one, and `stop`. If the
        /// input ends, the run stops, too. It is for a program that starts this one, and needs `[mavlink]` in the config.
        #[arg(long)]
        pace_from_stdin: bool,
    },
    /// Fly a mission in the simulator and again on a microcontroller, or an emulated one, and say where the two first differ.
    ///
    /// The config is one of `fly`, with a mission file or a planned route. This computer flies it first and keeps all that the autopilot was given.
    /// Then the program of the crate `brant-board` flies on the same. After each step, 48 numbers have to have the same bits: what
    /// the autopilot is doing, the actuators, and where the vehicle is and how sure the estimator is of that.
    /// It also says which step took the processor the longest.
    ///
    /// Without a command after `--`, the program runs in QEMU, which `qemu-system-arm` has to be installed for. For a real board, give
    /// the command that runs a program on it and lets it read and write files here, such as
    /// `-- probe-rs run --chip STM32H743VITx --semihosting-file mission.bin --semihosting-file answers.bin`. It runs in the output
    /// folder, and the program's path is added at its end.
    ///
    /// The exit code is 1 if there is a difference.
    Board(BoardOptions),
    /// Diagnose flight logs, GNSS outages, sensor error budgets and filter comparisons.
    ///
    /// Giving a log directly (`brant doctor <LOG>`) is shorthand for `brant doctor check <LOG>`: twelve rules look at a
    /// flight log of PX4, ArduPilot or Brant, and each finding comes with its evidence, likely causes and what to do.
    ///
    /// Subcommands also measure drift without GNSS (`outage`), find which sensor error costs a simulated flight,
    /// drive or trip the most (`budget`), check over many runs that a filter knows how wrong it is (`consistency`, `sensitivity`), say what a flight shows it (`observe`), and
    /// compare navigation filters on a recorded log (`compare`).
    #[command(
        args_conflicts_with_subcommands = true,
        subcommand_negates_reqs = true,
        arg_required_else_help = true
    )]
    Doctor {
        #[command(subcommand)]
        command: Option<DoctorCommand>,
        /// The log: ULog (.ulg), DataFlash (.bin) or MCAP (.mcap). Shorthand for `brant doctor check <LOG>`.
        #[arg(required = true)]
        log: Option<PathBuf>,
        #[command(flatten)]
        check: CheckOptions,
    },
    /// Turn a flight log into one that `brant fly --replay` or `brant doctor compare` can run through filters, or into a
    /// table for analysis.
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
    /// Send the poses of another program, such as visual or lidar odometry, to a vehicle that has `[mavlink.odometry]`.
    ///
    /// It reads lines of `time x y z qx qy qz qw` from a file, or from the standard input while the program writes them, and
    /// sends each one as MAVLink's ODOMETRY. The time is in seconds, of any clock, and the place in metres. The quaternion turns
    /// from the axes of the sensor to those of the program's frame. This is the format of the TUM RGB-D benchmark.
    ///
    /// Where the vehicle starts, where its sensor is and how far off the poses are is in the config of the vehicle. The line
    /// `reset` says that the program has begun anew. A time that is more than a second before the last one says so, too.
    Poses(PosesOptions),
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
    ///
    /// Given the config of a flight, a trip or a drive, it says which control loops the vehicle has and which of them are diagrams.
    /// It reads only the vehicle and its controller, so the rest can be unfinished. A recording or hardware as the source is refused,
    /// since Brant steers neither.
    Diagram(DiagramOptions),
    /// Print the reference of every command and option, as Markdown, for the user guide.
    ///
    /// It is made from the definitions of the options, so it can't differ from `--help`. `just docs-gen` writes it to
    /// docs/reference/cli.md.
    #[command(hide = true)]
    Reference,
    /// Print what has been added to this program, as JSON: the name of the extension, which is that of its table in the config of a
    /// flight, a drive or a trip, a JSON Schema of that table, and the blocks of states that `[estimator.blocks]` can have. It is
    /// `null` if there is nothing.
    #[command(hide = true)]
    Extension,
    /// Print where the source of this program is, as JSON: the repository, the commit, and the `Cargo.lock` that it was built with. A
    /// program of your own can then be built on the same versions. The commit is `null` if nobody knows it.
    #[command(hide = true)]
    Source,
}

/// Options of `brant board`.
#[derive(Debug, Args)]
struct BoardOptions {
    /// The TOML config file of the flight. Paths in it are relative to the folder in which this command runs.
    config: PathBuf,
    /// The program for the chip: the ELF file that cargo makes of `brant-board`.
    #[arg(long, value_name = "FILE")]
    program: PathBuf,
    /// Which random numbers the sensors and the gusts get, instead of what the config says.
    #[arg(long)]
    seed: Option<u64>,
    /// The folder for the results, instead of the one in the config.
    #[arg(short, long, value_name = "FOLDER")]
    output: Option<PathBuf>,
    /// Write the comparison as JSON to this file, too.
    #[arg(long, value_name = "FILE.json")]
    json: Option<PathBuf>,
    /// What runs the program on a board.
    #[arg(last = true, value_name = "COMMAND")]
    runner: Vec<String>,
}

/// Options of `brant poses`.
#[derive(Debug, Args)]
struct PosesOptions {
    /// The file with the poses of a recording, which begins now. Without it, they come from the standard input as they are worked
    /// out.
    file: Option<PathBuf>,
    /// Where the vehicle listens: `listen` in its `[mavlink]`.
    #[arg(long, value_name = "HOST:PORT", default_value = "127.0.0.1:14580")]
    to: String,
    /// Which way the axes of the program's frame point.
    #[arg(long, value_enum, default_value_t = AxesArgument::ZUp)]
    axes: AxesArgument,
    /// How long the quickest pose takes from the measurement until its line is here, in seconds. The later ones are found by
    /// their times.
    #[arg(long, value_name = "SECONDS", default_value_t = 0.0, conflicts_with = "file")]
    delay_s: f64,
    /// The number by which the vehicle tells this source from others: a component id of MAVLink.
    #[arg(long, value_name = "NUMBER", default_value_t = 197, value_parser = clap::value_parser!(u8).range(1..))]
    source: u8,
    /// The system id of the vehicle.
    #[arg(long, value_name = "NUMBER", default_value_t = 1, value_parser = clap::value_parser!(u8).range(1..))]
    system_id: u8,
}

/// Which way the axes of a program's frame point.
#[derive(Clone, Copy, Debug, ValueEnum)]
enum AxesArgument {
    /// z points up, and the program counts from where it was started.
    ZUp,
    /// z points down, and the program counts from where it was started.
    ZDown,
    /// x points north, y east and z down, from the origin in the vehicle's config.
    NorthEastDown,
}

/// Options of `brant diagram`.
#[derive(Debug, Args)]
struct DiagramOptions {
    /// The Rust file, or the config, whose name ends in `.toml`.
    file: PathBuf,
    /// Print what was found as JSON. For a config, that is the record `/extra/loops` of a log.
    #[arg(long, conflicts_with = "watch")]
    json: bool,
    /// Show the drawings in a browser until Ctrl-C.
    #[arg(short, long)]
    watch: bool,
    /// The port of the page. Without this, it is 7117, or any that is free if something else has that one.
    #[arg(long, requires = "watch")]
    port: Option<u16>,
    /// Only print the address of the page, and don't open the browser.
    #[arg(long, requires = "watch")]
    no_open: bool,
}

/// Options shared by `brant doctor <LOG>` and `brant doctor check <LOG>`.
#[derive(Debug, Args)]
struct CheckOptions {
    /// Write the report as one HTML page with plots to this file, too.
    #[arg(long, value_name = "FILE.html")]
    html: Option<PathBuf>,
    /// Write the report as JSON to this file, too.
    #[arg(long, value_name = "FILE.json")]
    json: Option<PathBuf>,
    /// End with the exit code 3 if a finding is this bad, or worse.
    #[arg(long, value_name = "SEVERITY")]
    fail_on: Option<FailOn>,
}

/// Subcommands of `brant doctor`.
#[derive(Debug, Subcommand)]
enum DoctorCommand {
    /// Say what is wrong with the navigation in a flight log of PX4, ArduPilot or Brant, and how it shows.
    ///
    /// Twelve rules look at the log, and each finding comes with its evidence, likely causes and what to do. A rule that
    /// lacks a signal says so. Nothing leaves this computer.
    ///
    /// The exit code is 0 if the log could be read, whatever is in it, and 1 if not. With `--fail-on`, it is 3 if there
    /// is a finding that bad.
    Check {
        /// The log: ULog (.ulg), DataFlash (.bin) or MCAP (.mcap).
        log: PathBuf,
        #[command(flatten)]
        options: CheckOptions,
    },
    /// Say how far off the navigation in a flight log would have been without GNSS.
    ///
    /// A filter runs through the log with all fixes. Every few seconds in the air, a copy of it goes on without any, and its
    /// distance from the filter that still has them is how far off it is. It takes the same logs as `doctor check`.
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
        /// Write the summary as an HTML page.
        #[arg(long, value_name = "FILE.html")]
        html: Option<PathBuf>,
        /// Write the errors as JSON to this file, too, for each second since the loss.
        #[arg(long, value_name = "FILE.json")]
        json: Option<PathBuf>,
        /// How many seconds a fix was on its way, instead of what the log says. Only for PX4 and ArduPilot.
        #[arg(long, value_name = "SECONDS")]
        gnss_delay_s: Option<f64>,
    },
    /// Say which error of a sensor costs a simulated flight, drive or trip the most.
    ///
    /// It runs the config many times: with all errors, with each source of errors alone, and with none. The table has what
    /// each one costs, and how large the whole error would be with half of it, as with a better sensor. With `gnss_outage`
    /// in the config, that is the largest error of the position in the outage, and otherwise the RMS over the run.
    ///
    /// It uses all cores of the computer, and writes reports when `--html` or `--json` is given.
    ///
    /// With `--over-time`, a single run is enough: the filter's own arithmetic says how each error grows and fades. The tables then have the
    /// position, the height, the velocity, the tilt and the heading. That works for an extended Kalman filter on the Earth.
    Budget {
        /// The TOML config file of the flight, drive or trip. Paths in it are relative to the folder in which this command runs.
        config: PathBuf,
        /// Say how large the errors are at each time of the run, how large the filter says that they are, and what they come from.
        #[arg(long, conflicts_with = "runs")]
        over_time: bool,
        /// How many runs to simulate with each set of errors. The first has the seed of the config, and the next one the next.
        #[arg(long, default_value_t = 20)]
        runs: u32,
        /// Write the summary as an HTML page.
        #[arg(long, value_name = "FILE.html")]
        html: Option<PathBuf>,
        /// Write the error budget as JSON to this file, too.
        #[arg(long, value_name = "FILE.json")]
        json: Option<PathBuf>,
    },
    /// Say what a flight or a trip shows its navigation filter: which states, how well, and what the vehicle does that shows them.
    ///
    /// A filter can only know what its measurements show. The heading, say, shows when a vehicle without a magnetometer speeds up or turns. The config runs once,
    /// without any errors, and the output folder of the config is left alone. The table has how well each state is known at the start and at the end, and below it is what the
    /// measurements can't tell apart. It works for an extended Kalman filter on the Earth.
    Observe {
        /// The TOML config file of the flight or trip. Paths in it are relative to the folder in which this command runs.
        config: PathBuf,
        /// Write the summary as an HTML page.
        #[arg(long, value_name = "FILE.html")]
        html: Option<PathBuf>,
        /// Write the same as JSON to this file, too, with how well each state is known over time.
        #[arg(long, value_name = "FILE.json")]
        json: Option<PathBuf>,
    },
    /// Say whether the navigation filter of a flight, a drive or a trip knows how wrong it is.
    ///
    /// It runs the config many times with other random numbers and compares the errors with what the filter says of them. A filter that is
    /// too sure of itself looks good in a single run and refuses good measurements in another one. The tables have the errors over time, how many
    /// times as large as stated they are, and the same for the measurements of each sensor, with what chance explains.
    ///
    /// It uses all cores of the computer, and leaves the output folder of the config alone.
    Consistency {
        /// The TOML config file of the flight, drive or trip. Paths in it are relative to the folder in which this command runs.
        config: PathBuf,
        /// How many runs to simulate. The first has the seed of the config, and the next one the next.
        #[arg(long, default_value_t = 20)]
        runs: u32,
        /// Write the summary as an HTML page.
        #[arg(long, value_name = "FILE.html")]
        html: Option<PathBuf>,
        /// Write the same as JSON to this file, too, with percentiles over the runs.
        #[arg(long, value_name = "FILE.json")]
        json: Option<PathBuf>,
    },
    /// Say what it costs to tell the navigation filter a wrong number, and with which one it knows how wrong it is.
    ///
    /// It does what `doctor consistency` does for several values of one number in the config, with the same seeds for each. The table has
    /// the errors beside what the filter says of them. A key in `[estimator]` changes only what the filter is told, and one in `[sensors]` changes the
    /// sensor.
    Sensitivity {
        /// The TOML config file of the flight, drive or trip. Paths in it are relative to the folder in which this command runs.
        config: PathBuf,
        /// The number, and the values that it gets one after the other, such as `estimator.imu_noise_scale=1,2,5,10`.
        #[arg(long, value_name = "SECTION.KEY=NUMBER,...", value_parser = values_of_a_key)]
        sweep: (String, Vec<f64>),
        /// How many runs to simulate for each value.
        #[arg(long, default_value_t = 20)]
        runs: u32,
        /// Write the summary as an HTML page.
        #[arg(long, value_name = "FILE.html")]
        html: Option<PathBuf>,
        /// Write the same as JSON to this file, too, with the errors over time.
        #[arg(long, value_name = "FILE.json")]
        json: Option<PathBuf>,
    },
    /// Say what the navigation filter of a flight, a drive or a trip estimates, and which measurement shows what of it.
    ///
    /// It runs nothing: it makes the filter that the config asks for, one for each IMU, and lists its states with their units,
    /// and its measurements with the sensors that give them. So it shows what `baro`, `mag`, `airspeed` or `imu_calibration`
    /// in `[estimator]` adds, and what no measurement shows directly.
    States {
        /// The TOML config file of the flight, drive or trip. Paths in it are relative to the folder in which this command runs.
        config: PathBuf,
        /// Write the filters as JSON to this file, too.
        #[arg(long, value_name = "FILE.json")]
        json: Option<PathBuf>,
    },
    /// Say every number that the navigation filter of a flight, a drive or a trip works with, for a filter of your own that does the same.
    ///
    /// Most of them aren't in the config: they are defaults, or come from the data sheets of the sensors. It runs nothing. As JSON, the numbers
    /// have all their digits, and `lock_file` is the `Cargo.lock` that this program was built with: a filter that is made of these numbers
    /// with the same versions of all crates gives the same solutions, to the last bit.
    ///
    /// For the log of a flight or a trip, it says the noise of each IMU that the filter worked with. That is more than the config states if the
    /// vehicle measured more before its start.
    Settings {
        /// The TOML config file of the flight, drive or trip, or the .mcap log of a flight or a trip. Paths in a config are relative to the
        /// folder in which this command runs.
        config: PathBuf,
        /// Write the same as JSON to this file, too.
        #[arg(long, value_name = "FILE.json")]
        json: Option<PathBuf>,
    },
    /// Say how often and how late each sensor of a flight, a drive or a trip measures, and what its filter does with that.
    ///
    /// It lets the vehicle stand for ten simulated seconds, with the sensors and the filter of the config. So it shows how many
    /// measurements the filter gets in a second, and which ones it leaves out, for example because they are later than
    /// `late_measurements` in `[estimator]` allows. What a flight would refuse about the sensors is refused here, too.
    Timing {
        /// The TOML config file of the flight, drive or trip. Paths in it are relative to the folder in which this command runs.
        config: PathBuf,
        /// Write the same as JSON to this file, too.
        #[arg(long, value_name = "FILE.json")]
        json: Option<PathBuf>,
    },
    /// Run a recorded log through the navigation filters that a config file names, and compare how they did.
    ///
    /// The config has `[[estimator]]` sections and names a log of `fly`, `sail` or `convert`, and an output
    /// folder. Once the replay is complete, the folder holds replay.mcap, a log with the solutions of each filter, and
    /// track.svg.
    Compare {
        /// The TOML config file. Paths in it are relative to the folder in which this command runs.
        config: PathBuf,
        /// Write the summary as an HTML page.
        #[arg(long, value_name = "FILE.html")]
        html: Option<PathBuf>,
        /// Write how the filters did as JSON to this file, too.
        #[arg(long, value_name = "FILE.json")]
        json: Option<PathBuf>,
    },
}

/// The config files that `setup` can make.
#[derive(Clone, Copy, Debug, ValueEnum)]
enum SetupKind {
    /// A flight, for `brant fly`.
    Flight,
    /// A mission file, which a flight can name.
    Mission,
    /// A drive through simulated rooms, for `brant drive`.
    Drive,
    /// A trip of a boat, for `brant sail`.
    Sail,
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

/// Does what `command` says. The `extension` can take part in a simulated flight, drive or trip.
fn execute(command: &Command, extension: Option<&dyn Extension>) -> Result<Results, Box<dyn Error>> {
    Ok(match command {
        Command::Setup { kind, guided, output } => set_up(*kind, *guided, output.as_deref())?.into(),
        Command::Fly {
            config,
            planar,
            geodetic,
            replay,
            seed,
            output,
            json,
            pace_from_stdin,
        } => execute_fly(
            config.as_deref(),
            replay.as_deref(),
            &Simulated {
                frame: asked_frame(*planar, *geodetic),
                seed: *seed,
                is_paced_from_stdin: *pace_from_stdin,
                extension,
            },
            output.as_deref(),
            json.as_deref(),
        )?
        .into(),
        Command::Extension => format!("{:#}\n", describe_extension(extension)).into(),
        Command::Source => format!("{:#}\n", settings::source()).into(),
        Command::Reference => reference::markdown(&Arguments::command()).into(),
        Command::Drive {
            config,
            replay,
            to,
            planar,
            geodetic,
            rooms,
            seed,
            output,
            json,
            pace_from_stdin,
        } => execute_drive(
            config.as_deref(),
            replay.as_deref(),
            &Simulated {
                frame: asked_frame(*planar, *geodetic),
                seed: *seed,
                is_paced_from_stdin: *pace_from_stdin,
                extension,
            },
            to,
            rooms.as_deref(),
            output.as_deref(),
            json.as_deref(),
        )?
        .into(),
        Command::Sail {
            config,
            planar,
            geodetic,
            replay,
            seed,
            output,
            json,
            pace_from_stdin,
        } => execute_sail(
            config.as_deref(),
            replay.as_deref(),
            &Simulated {
                frame: asked_frame(*planar, *geodetic),
                seed: *seed,
                is_paced_from_stdin: *pace_from_stdin,
                extension,
            },
            output.as_deref(),
            json.as_deref(),
        )?
        .into(),
        Command::Doctor {
            command: Some(subcommand),
            ..
        } => execute_doctor(subcommand, extension)?,
        Command::Doctor {
            command: None,
            log: Some(log),
            check,
        } => examine(log, check.html.as_deref(), check.json.as_deref(), check.fail_on)?,
        Command::Doctor {
            command: None,
            log: None,
            ..
        } => return Err("give a log file or a subcommand: run `brant doctor --help`".into()),
        Command::Convert {
            log,
            output,
            gnss_delay_s,
        } => convert(log, output, *gnss_delay_s)?.into(),
        Command::Board(options) => fly_on_board(options, extension)?,
        Command::Poses(options) => send_poses(options)?.into(),
        Command::Diagram(options) => show_diagrams(options)?,
    })
}

/// Runs `brant poses`.
fn send_poses(options: &PosesOptions) -> Result<String, Box<dyn Error>> {
    let mut addresses = options.to.to_socket_addrs().map_err(|error| format!("--to: {error}"))?;
    let config = PosesConfig {
        vehicle: addresses.next().ok_or("--to: there is no such address")?,
        axes: match options.axes {
            AxesArgument::ZUp => PoseAxes::ZUp,
            AxesArgument::ZDown => PoseAxes::ZDown,
            AxesArgument::NorthEastDown => PoseAxes::NorthEastDown,
        },
        source: options.source,
        system_id: options.system_id,
        timing: match options.file {
            Some(_) => PoseTiming::Recording,
            None => PoseTiming::Live {
                delay_s: options.delay_s,
            },
        },
    };
    let tell = |line: &str| drop(print_to(io::stderr().lock(), &format!("{line}\n")));
    let summary = match &options.file {
        Some(path) => {
            let file = fs::File::open(path).map_err(|error| format!("{}: {error}", path.display()))?;
            poses::send(&config, BufReader::new(file), tell)?
        }
        None => poses::send(&config, BufReader::new(io::stdin()), tell)?,
    };
    Ok(summary.to_string())
}

/// The frame that somebody asked for with `--planar` or `--geodetic`.
const fn asked_frame(planar: bool, geodetic: bool) -> Option<FrameKind> {
    match (planar, geodetic) {
        (true, _) => Some(FrameKind::Local),
        (false, true) => Some(FrameKind::Geodetic),
        (false, false) => None,
    }
}

/// Flies a mission here and on a board, and compares the two.
fn fly_on_board(options: &BoardOptions, extension: Option<&dyn Extension>) -> Result<Results, Box<dyn Error>> {
    let (mut config, table) = flight_file(&options.config, None, extension)?;
    if let Some((extension, _)) = extension.zip(table) {
        return Err(format!("[{}]: the program for a board doesn't have this", extension.name()).into());
    }
    let FlightSource::Simulator { seed, .. } = &mut config.source else {
        return Err("[source] kind: only a simulated flight can be flown on a board, too".into());
    };
    replace(seed, options.seed);
    replace(&mut config.output.folder, options.output.clone());
    check_board_paths(options, &config)?;
    let runner = Runner {
        program: &options.program,
        command: &options.runner,
    };
    let comparison = board::compare(&config, &runner)?;
    if let Some(json) = &options.json {
        results::write(&results::board(&comparison), json)?;
    }
    Ok(Results {
        text: comparison.to_string(),
        code: if comparison.is_same() {
            ExitCode::SUCCESS
        } else {
            ExitCode::FAILURE
        },
    })
}

/// The files of the mission, the route, the fences and the surroundings that `config` names.
fn files_named_in(config: &FlightConfig) -> impl Iterator<Item = &Path> {
    let route = match &config.route {
        Some(crate::config::RoutePlanConfig::File(path)) => Some(path.as_path()),
        _ => None,
    };
    let mission = config.mission.as_ref().map(|mission| mission.file.as_path());
    let fences = config.mavlink.as_ref().and_then(|mavlink| mavlink.fences.as_deref());
    let surroundings = match &config.source {
        FlightSource::Simulator { surroundings, .. } => surroundings.as_deref(),
        _ => None,
    };
    [route, mission, fences, surroundings].into_iter().flatten()
}

/// Checks that a comparison with a board writes each of its files to a place of its own, and none over the program, its config or a
/// file that the config names.
fn check_board_paths(options: &BoardOptions, config: &FlightConfig) -> Result<(), Box<dyn Error>> {
    let mission = config.route.is_some().then_some("mission.toml");
    let names = fly::outputs(Medium::Air).into_iter().chain(board::FILES).chain(mission);
    let written = names.map(|name| config.output.folder.join(name));
    let mut taken = files_of(&options.config);
    taken.extend(files_named_in(config).map(Path::to_owned));
    taken.push(options.program.clone());
    for file in written.chain(options.json.clone()) {
        check_report_paths([Some(&file)], &taken.iter().map(PathBuf::as_path).collect::<Vec<_>>())?;
        taken.push(file);
    }
    Ok(())
}

/// Reads a config: `with` the `extension` if there is one, and otherwise the `plain` way. Prints what to say about it.
fn read_for<C>(
    extension: Option<&dyn Extension>,
    with: impl FnOnce(&dyn Extension) -> Result<Extended<C>, ConfigError>,
    plain: impl FnOnce() -> Result<(C, Option<String>), ConfigError>,
) -> Result<(C, Option<Table>), Box<dyn Error>> {
    let (config, unused, table) = if let Some(extension) = extension {
        let Extended { config, unused, table } = with(extension)?;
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
    extension.map_or(Value::Null, |extension| {
        let blocks: Vec<_> = extension.blocks().iter().map(BlockKind::describe).collect();
        json!({"name": extension.name(), "schema": extension.schema(), "blocks": blocks})
    })
}

/// The config of a flight from the file at `path`, in the frame that somebody `asked` for, with the table of the `extension`.
fn flight_file(
    path: &Path,
    asked: Option<FrameKind>,
    extension: Option<&dyn Extension>,
) -> Result<(FlightConfig, Option<Table>), Box<dyn Error>> {
    read_for(
        extension,
        |extension| FlightConfig::read_extended(path, asked, extension),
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
        |extension| SailConfig::read_extended(path, asked, extension),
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
        |extension| DriveFile::read_extended(path, asked, extension),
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

/// What the command line says about a simulation. It means nothing for a recording, nor for real sensors.
struct Simulated<'a> {
    frame: Option<FrameKind>,
    seed: Option<u64>,
    is_paced_from_stdin: bool,
    /// What takes part in it.
    extension: Option<&'a dyn Extension>,
}

/// Runs `brant fly` for either a simulated flight or a single-estimator recording replay.
fn execute_fly(
    config: Option<&Path>,
    replay: Option<&Path>,
    simulated: &Simulated<'_>,
    output: Option<&Path>,
    json: Option<&Path>,
) -> Result<String, Box<dyn Error>> {
    if simulated.frame.is_some() && replay.is_some() {
        return Err("choose a navigation frame only for a simulation".into());
    }
    let (mut loaded, table) = match (config, replay) {
        (Some(path), _) => flight_file(path, simulated.frame, simulated.extension)?,
        (None, Some(path)) => (
            FlightConfig::recording(path.to_owned(), PathBuf::from("target/replay")),
            None,
        ),
        (None, None) => return Err("give a config file or `--replay <FILE.mcap>`".into()),
    };
    if let Some(path) = replay {
        let (date, align) = match loaded.source {
            FlightSource::Simulator { date, .. } => (date, false),
            FlightSource::Recording { date, align, .. } => (date, align),
            FlightSource::Hardware { .. } => (None, false),
        };
        loaded.source = FlightSource::Recording {
            path: path.to_owned(),
            date,
            align,
        };
    }
    if !matches!(loaded.source, FlightSource::Simulator { .. }) {
        refuse_start_uncertainty(&loaded.start_uncertainty)?;
    }
    replace(&mut loaded.output.folder, output.map(Path::to_owned));
    let recording = match &loaded.source {
        FlightSource::Recording { path, .. } => Some(path.as_path()),
        _ => None,
    };
    let own = config.map_or_else(Vec::new, files_of);
    let files = own.iter().map(PathBuf::as_path);
    let protected: Vec<_> = files.chain(files_named_in(&loaded)).chain(recording).collect();
    check_report_paths([json], &protected)?;
    let tag_report = prepare_tags(loaded.sensors.as_ref(), &loaded.output, &protected, json)?;
    obey_stdin(simulated.is_paced_from_stdin, loaded.mavlink.as_ref())?;
    let result = match &mut loaded.source {
        FlightSource::Simulator { seed: config_seed, .. } => {
            replace(config_seed, simulated.seed);
            check_mission_path(loaded.route.is_some(), &loaded.output, &own, json)?;
            check_outputs(json, &loaded.output, &fly::outputs(Medium::Air))?;
            if loaded.sensors.as_ref().is_some_and(|sensors| sensors.camera.is_some()) {
                check_picture_folders(json, &loaded.output)?;
            }
            fly_as(&loaded, simulated.extension.zip(table), json)
        }
        FlightSource::Recording { path, date, align } => {
            if simulated.seed.is_some() {
                return Err("--seed is only for a simulated flight".into());
            }
            replay_one(path, *date, *align, loaded.estimator, loaded.output, config, json)
        }
        FlightSource::Hardware {
            gnss,
            imu,
            start,
            mocap,
        } => {
            if simulated.seed.is_some() {
                return Err("--seed is only for a simulated flight".into());
            }
            let devices = RecordConfig {
                gnss: gnss.clone(),
                imu: imu.clone(),
                start: *start,
                mocap: *mocap,
                estimator: loaded.estimator,
            };
            record_vehicle(&devices, &loaded.output, "flight.mcap", config, json)
        }
    };
    finish_vehicle(result, tag_report)
}

/// Runs `brant drive` for either simulated rooms or a recorded drive log replay.
fn execute_drive(
    config: Option<&Path>,
    replay: Option<&Path>,
    simulated: &Simulated<'_>,
    to: &[PlaceConfig],
    rooms: Option<&Path>,
    output: Option<&Path>,
    json: Option<&Path>,
) -> Result<String, Box<dyn Error>> {
    if simulated.frame.is_some() && replay.is_some() {
        return Err("choose a navigation frame only for a simulation".into());
    }
    let (mut loaded, table) = match (config, replay) {
        (Some(path), _) => drive_file(Some(path), simulated.frame, simulated.extension)?,
        (None, Some(path)) => (
            DriveFile::recording(path.to_owned(), PathBuf::from("target/replay")),
            None,
        ),
        (None, None) => drive_file(None, simulated.frame, simulated.extension)?,
    };
    if let Some(path) = replay {
        loaded.source = DriveSource::Recording { path: path.to_owned() };
    }
    replace(&mut loaded.output.folder, output.map(Path::to_owned));
    let source_file = match &loaded.source {
        DriveSource::Recording { path } => Some(path.as_path()),
        DriveSource::Simulator { rooms: configured, .. } => rooms.or(configured.as_deref()),
        DriveSource::Hardware { .. } => None,
    };
    let own = config.map_or_else(Vec::new, files_of);
    let map = loaded.map.as_ref().map(|map| map.file.as_path());
    let files = own.iter().map(PathBuf::as_path);
    let protected: Vec<_> = files.chain(source_file).chain(map).collect();
    check_report_paths([json], &protected)?;
    let tag_report = prepare_tags(loaded.sensors.as_ref(), &loaded.output, &protected, json)?;
    obey_stdin(simulated.is_paced_from_stdin, loaded.mavlink.as_ref())?;
    let result = match &mut loaded.source {
        DriveSource::Simulator {
            seed: config_seed,
            rooms: config_rooms,
            ..
        } => {
            replace(&mut loaded.goal, (!to.is_empty()).then(|| to.to_vec()));
            replace(config_seed, simulated.seed);
            *config_rooms = rooms.map(Path::to_owned).or_else(|| config_rooms.take());
            check_outputs(json, &loaded.output, &drive::OUTPUTS)?;
            drive_as(&DriveConfig::try_from(&loaded)?, simulated.extension.zip(table), json)
        }
        DriveSource::Recording { .. } => {
            if !to.is_empty() {
                return Err("--to is only for a simulated drive".into());
            }
            if rooms.is_some() {
                return Err("--rooms is only for a simulated drive".into());
            }
            if simulated.seed.is_some() {
                return Err("--seed is only for a simulated drive".into());
            }
            let replay_config = DriveReplayConfig::try_from(&loaded)?;
            let protected: Vec<_> = own.iter().map(PathBuf::as_path).collect();
            for name in drive::replay::OUTPUTS {
                check_report_paths([Some(&replay_config.output.folder.join(name))], &protected)?;
            }
            check_outputs(json, &replay_config.output, &drive::replay::OUTPUTS)?;
            let summary = drive::replay::run(&replay_config)?;
            if let Some(path) = json {
                results::write(&results::drive_replay(&summary), path)?;
            }
            Ok(with_folder(summary, &replay_config.output))
        }
        DriveSource::Hardware {
            gnss,
            imu,
            start,
            mocap,
        } => {
            if !to.is_empty() || rooms.is_some() || simulated.seed.is_some() {
                return Err("--to, --rooms and --seed are only for a simulated drive".into());
            }
            let devices = RecordConfig {
                gnss: gnss.clone(),
                imu: imu.clone(),
                start: *start,
                mocap: *mocap,
                estimator: loaded.estimator.ok_or("hardware drive needs an estimator")?,
            };
            record_vehicle(&devices, &loaded.output, "drive.mcap", config, json)
        }
    };
    finish_vehicle(result, tag_report)
}

/// Runs `brant sail` for either a simulated boat trip or a single-estimator recording replay.
fn execute_sail(
    config: Option<&Path>,
    replay: Option<&Path>,
    simulated: &Simulated<'_>,
    output: Option<&Path>,
    json: Option<&Path>,
) -> Result<String, Box<dyn Error>> {
    if simulated.frame.is_some() && replay.is_some() {
        return Err("choose a navigation frame only for a simulation".into());
    }
    let (mut loaded, table) = match (config, replay) {
        (Some(path), _) => sail_file(path, simulated.frame, simulated.extension)?,
        (None, Some(path)) => (
            SailConfig::recording(path.to_owned(), PathBuf::from("target/replay")),
            None,
        ),
        (None, None) => return Err("give a config file or `--replay <FILE.mcap>`".into()),
    };
    if let Some(path) = replay {
        let (date, align) = match loaded.source {
            SailSource::Simulator { date, .. } => (date, false),
            SailSource::Recording { date, align, .. } => (date, align),
            SailSource::Hardware { .. } => (None, false),
        };
        loaded.source = SailSource::Recording {
            path: path.to_owned(),
            date,
            align,
        };
    }
    if !matches!(loaded.source, SailSource::Simulator { .. }) {
        refuse_start_uncertainty(&loaded.start_uncertainty)?;
    }
    replace(&mut loaded.output.folder, output.map(Path::to_owned));
    let mission = loaded.mission.as_ref().map(|mission| mission.file.as_path());
    let recording = match &loaded.source {
        SailSource::Recording { path, .. } => Some(path.as_path()),
        _ => None,
    };
    let own = config.map_or_else(Vec::new, files_of);
    let files = own.iter().map(PathBuf::as_path);
    let protected: Vec<_> = files.chain([mission, recording].into_iter().flatten()).collect();
    check_report_paths([json], &protected)?;
    let tag_report = prepare_tags(loaded.sensors.as_ref(), &loaded.output, &protected, json)?;
    obey_stdin(simulated.is_paced_from_stdin, loaded.mavlink.as_ref())?;
    let result = match &mut loaded.source {
        SailSource::Simulator { seed: config_seed, .. } => {
            replace(config_seed, simulated.seed);
            check_mission_path(loaded.route.is_some(), &loaded.output, &own, json)?;
            check_outputs(json, &loaded.output, &fly::outputs(Medium::Water))?;
            sail_as(&loaded, simulated.extension.zip(table), json)
        }
        SailSource::Recording { path, date, align } => {
            if simulated.seed.is_some() {
                return Err("--seed is only for a simulated trip".into());
            }
            replay_one(path, *date, *align, loaded.estimator, loaded.output, config, json)
        }
        SailSource::Hardware {
            gnss,
            imu,
            start,
            mocap,
        } => {
            if simulated.seed.is_some() {
                return Err("--seed is only for a simulated trip".into());
            }
            let devices = RecordConfig {
                gnss: gnss.clone(),
                imu: imu.clone(),
                start: *start,
                mocap: *mocap,
                estimator: loaded.estimator,
            };
            record_vehicle(&devices, &loaded.output, "sail.mcap", config, json)
        }
    };
    finish_vehicle(result, tag_report)
}

/// Runs one of the `brant doctor` subcommands.
fn execute_doctor(command: &DoctorCommand, extension: Option<&dyn Extension>) -> Result<Results, Box<dyn Error>> {
    Ok(match command {
        DoctorCommand::Check { log, options } => {
            examine(log, options.html.as_deref(), options.json.as_deref(), options.fail_on)?
        }
        DoctorCommand::Outage {
            log,
            length_s,
            every_s,
            plot,
            html,
            json,
            gnss_delay_s,
        } => {
            let config = OutageConfig {
                length_s: *length_s,
                every_s: *every_s,
            };
            let reports = [plot.as_deref(), html.as_deref(), json.as_deref()];
            lose_gnss(log, config, *gnss_delay_s, reports)?
        }
        DoctorCommand::Budget {
            config,
            over_time: true,
            html,
            json,
            ..
        } => {
            let loaded = Study::read(config, extension)?;
            let reports = Reports::new(config, &loaded, html.as_deref(), json.as_deref())?;
            let budget = covariance::error_budget(&loaded)?;
            let text = covariance::text_of(&budget);
            reports.write("Error budget over time", text, &results::budget_over_time(&budget))?
        }
        DoctorCommand::Observe { config, html, json } => {
            let loaded = Study::read(config, extension)?;
            let reports = Reports::new(config, &loaded, html.as_deref(), json.as_deref())?;
            let observed = covariance::observe(&loaded)?;
            reports.write(
                "What the measurements show",
                observed.report.to_string(),
                &results::observability(&observed),
            )?
        }
        DoctorCommand::Budget {
            config,
            over_time: false,
            runs,
            html,
            json,
        } => budget_by_runs(config, *runs, html.as_deref(), json.as_deref(), extension)?,
        DoctorCommand::Consistency {
            config,
            runs,
            html,
            json,
        } => {
            let loaded = Study::read(config, extension)?;
            let reports = Reports::new(config, &loaded, html.as_deref(), json.as_deref())?;
            let study = consistency::consistency(&loaded, *runs)?;
            reports.write(
                "Consistency over many runs",
                study.to_string(),
                &results::consistency(&study),
            )?
        }
        DoctorCommand::Sensitivity {
            config,
            sweep: (key, numbers),
            runs,
            html,
            json,
        } => {
            let loaded = Study::read(config, extension)?;
            let reports = Reports::new(config, &loaded, html.as_deref(), json.as_deref())?;
            let study = consistency::sensitivity(config, key, numbers, *runs, extension)?;
            reports.write(
                "Sensitivity to a number",
                study.to_string(),
                &results::sensitivity(&study),
            )?
        }
        DoctorCommand::States { config, json } => {
            let read = states::read(config, extension);
            describe(config, json.as_deref(), &*read?, results::states, states::text_of)?
        }
        DoctorCommand::Settings { config: log, json } if is_log(log) => {
            let read = imu_noise::in_log(log);
            describe(log, json.as_deref(), &read?, results::imu_noise, ImuNoiseRecord::table)?
        }
        DoctorCommand::Settings { config, json } => {
            let read = settings::read(config, extension);
            describe(config, json.as_deref(), &*read?, results::settings, settings::text_of)?
        }
        DoctorCommand::Timing { config, json } => {
            let read = timing::read(config, extension);
            describe(config, json.as_deref(), &read?, results::timing, Timing::to_string)?
        }
        DoctorCommand::Compare { config, html, json } => replay(config, html.as_deref(), json.as_deref())?.into(),
    })
}

/// Whether the file at `path` is a log by its name, and not a config.
fn is_log(path: &Path) -> bool {
    path.extension()
        .is_some_and(|extension| extension.eq_ignore_ascii_case("mcap"))
}

/// What was `found` in `config`, as text, and as JSON in the file at `json`.
fn describe<T: ?Sized>(
    config: &Path,
    json: Option<&Path>,
    found: &T,
    as_json: impl FnOnce(&T) -> Value,
    as_text: impl FnOnce(&T) -> String,
) -> Result<Results, Box<dyn Error>> {
    // A log names no other files, and may be far too large to read for that.
    if is_log(config) {
        check_report_paths([json], &[config])?;
    } else {
        check_config_reports([json], config)?;
    }
    if let Some(path) = json {
        results::write_without_replacing(&as_json(found), config, path)?;
    }
    Ok(as_text(found).into())
}

/// Replays `log` without GNSS for a while, again and again. The `reports` are the plot, the HTML page and the JSON file.
fn lose_gnss(
    log: &Path,
    config: OutageConfig,
    gnss_delay_s: Option<f64>,
    reports: [Option<&Path>; 3],
) -> Result<Results, Box<dyn Error>> {
    check_report_paths(reports, &[log])?;
    let [plot, html, json] = reports;
    let outages = outage::examine(log, config, gnss_delay_s)?;
    let text = outages.to_string();
    if let Some(path) = plot {
        outage::write_plot(&outages, log, path)?;
    }
    if let Some(path) = html {
        doctor::write_summary_html("GNSS outage drift", &text, log, path)?;
    }
    if let Some(path) = json {
        results::write_without_replacing(&results::outages(&outages), log, path)?;
    }
    Ok(text.into())
}

/// Runs `config` many times with all the errors of its sensors, with each of them alone, and with none.
fn budget_by_runs(
    config: &Path,
    runs: u32,
    html: Option<&Path>,
    json: Option<&Path>,
    extension: Option<&dyn Extension>,
) -> Result<Results, Box<dyn Error>> {
    check_config_reports([html, json], config)?;
    let (loaded, table) = match extension {
        Some(extension) => {
            let read = budget::BudgetConfig::read_extended(config, extension)?;
            (read.config, read.table)
        }
        None => (budget::BudgetConfig::read(config)?, None),
    };
    check_report_paths([html, json], &loaded.files())?;
    let summary = match extension.zip(table) {
        Some((extension, table)) => loaded.run_extended(runs, extension, table)?,
        None => loaded.run(runs)?,
    };
    let text = summary.to_string();
    if let Some(path) = html {
        doctor::write_summary_html("Sensor error budget", &text, config, path)?;
    }
    if let Some(path) = json {
        results::write_without_replacing(&results::budget(&summary), config, path)?;
    }
    Ok(text.into())
}

/// Where the results of a study go beside the terminal.
struct Reports<'a> {
    config: &'a Path,
    html: Option<&'a Path>,
    json: Option<&'a Path>,
}

impl<'a> Reports<'a> {
    /// Checks that no report would overwrite the `config`, a file that it names, or the other report.
    fn new(
        config: &'a Path,
        loaded: &Study<'_>,
        html: Option<&'a Path>,
        json: Option<&'a Path>,
    ) -> Result<Self, Box<dyn Error>> {
        check_config_reports([html, json], config)?;
        check_report_paths([html, json], &loaded.config().files())?;
        Ok(Self { config, html, json })
    }

    /// Writes the `text` as a page and the `results` as JSON, if they are wanted, and gives the text back to print it.
    fn write(&self, title: &str, text: String, results: &Value) -> Result<Results, Box<dyn Error>> {
        if let Some(path) = self.html {
            doctor::write_summary_html(title, &text, self.config, path)?;
        }
        if let Some(path) = self.json {
            results::write_without_replacing(results, self.config, path)?;
        }
        Ok(text.into())
    }
}

/// The key and the numbers in a text such as `estimator.imu_noise_scale=1,2,5`.
fn values_of_a_key(text: &str) -> Result<(String, Vec<f64>), String> {
    let (key, numbers) = text
        .split_once('=')
        .ok_or("it needs a key and numbers, as in estimator.imu_noise_scale=1,2,5")?;
    let number = |text: &str| match text.trim().parse::<f64>() {
        Ok(number) if number.is_finite() => Ok(number),
        _ => Err(format!("`{}` is no number", text.trim())),
    };
    let numbers = numbers.split(',').map(number).collect::<Result<_, _>>()?;
    Ok((key.trim().to_owned(), numbers))
}

/// A replay begins with the start in its log, and real sensors with the first fix. Neither is told of another one, so nobody should
/// think that it was.
fn refuse_start_uncertainty(stated: &StartUncertaintyConfig) -> Result<(), Box<dyn Error>> {
    if *stated == StartUncertaintyConfig::default() {
        return Ok(());
    }
    Err("[start_uncertainty]: only a simulation takes it. A replay begins as its log does, and real sensors with the first fix".into())
}

/// Checks that reports are separate files and cannot overwrite inputs or automatic outputs.
fn check_report_paths<const COUNT: usize>(
    reports: [Option<&Path>; COUNT],
    protected: &[&Path],
) -> Result<(), Box<dyn Error>> {
    for (index, report) in reports.iter().enumerate() {
        let Some(report) = report else { continue };
        if protected
            .iter()
            .copied()
            .chain(reports[..index].iter().copied().flatten())
            .any(|path| results::is_same_file(report, path))
        {
            return Err(taken(report));
        }
    }
    Ok(())
}

fn taken(report: &Path) -> Box<dyn Error> {
    format!(
        "{}: choose a separate path for each report, input and output file",
        report.display()
    )
    .into()
}

/// The same for reports about a `config`, which must not replace the files that it names either.
fn check_config_reports<const COUNT: usize>(
    reports: [Option<&Path>; COUNT],
    config: &Path,
) -> Result<(), Box<dyn Error>> {
    let files = files_of(config);
    check_report_paths(reports, &files.iter().map(PathBuf::as_path).collect::<Vec<_>>())
}

/// Checks that the `report` replaces none of the files with these `names` that the run itself writes.
fn check_outputs(report: Option<&Path>, output: &Output, names: &[&str]) -> Result<(), Box<dyn Error>> {
    let files: Vec<_> = names.iter().map(|name| output.folder.join(name)).collect();
    check_report_paths([report], &files.iter().map(PathBuf::as_path).collect::<Vec<_>>())
}

/// Checks that the `report` isn't in a folder that the camera of a flight fills with its pictures and their list.
fn check_picture_folders(report: Option<&Path>, output: &Output) -> Result<(), Box<dyn Error>> {
    let mut folders = fly::PICTURE_FOLDERS.iter().map(|name| output.folder.join(name));
    match report {
        Some(report) if folders.any(|folder| results::is_within(report, &folder)) => Err(taken(report)),
        _ => Ok(()),
    }
}

/// Keeps a generated mission file separate from the `inputs` of the run and the JSON summary.
fn check_mission_path(
    planned: bool,
    output: &Output,
    inputs: &[PathBuf],
    json: Option<&Path>,
) -> Result<(), Box<dyn Error>> {
    if planned {
        let mission = output.folder.join("mission.toml");
        let inputs: Vec<_> = inputs.iter().map(PathBuf::as_path).collect();
        check_report_paths([Some(&mission), json], &inputs)?;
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
fn show_diagrams(options: &DiagramOptions) -> Result<Results, Box<dyn Error>> {
    let DiagramOptions {
        file,
        json,
        watch,
        port,
        no_open,
    } = options;
    match (is_config(file), watch) {
        (true, true) => Err(format!(
            "{}: --watch shows the diagrams of a Rust file, and not a config",
            file.display()
        )
        .into()),
        (true, false) => show_loops(file, *json),
        (false, true) => watch_diagrams(file, *port, !no_open),
        (false, false) => check_diagrams(file, *json),
    }
}

/// Whether `file` is a config and not Rust.
fn is_config(file: &Path) -> bool {
    file.extension().is_some_and(|extension| extension == "toml")
}

fn show_loops(file: &Path, json: bool) -> Result<Results, Box<dyn Error>> {
    let loops = signals::loops_of(file)?;
    let text = if json {
        as_json(&signals::loops_fields(&loops))?
    } else {
        let lines: Vec<_> = loops.iter().map(LoopRecord::summary).collect();
        lines.join("\n") + "\n"
    };
    Ok(text.into())
}

fn as_json(shown: &impl Serialize) -> Result<String, serde_json::Error> {
    Ok(serde_json::to_string_pretty(shown)? + "\n")
}

fn check_diagrams(file: &Path, json: bool) -> Result<Results, Box<dyn Error>> {
    let sheet = read_diagrams(file)?;
    Ok(Results {
        text: if json {
            as_json(&sheet)?
        } else {
            sheet.report(&file.to_string_lossy())
        },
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

/// Lets whoever started this program say how fast the time of the vehicle passes. The run stops with the standard input. That is,
/// if it `is_asked` for.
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
    let obey = move || pace.obey_all(io::stdin().lock(), |error| drop(writeln!(io::stderr(), "{error}")));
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
            SetupKind::Mission => {
                let path = setup::guide_mission(io::stdin().lock(), io::stdout().lock(), output.map(Path::to_owned))?;
                Ok(format!("\n{}", mission_is_ready(&path)))
            }
            SetupKind::Drive => Err(no_questions("a drive")),
            SetupKind::Sail => Err(no_questions("a trip of a boat")),
        };
    }
    let file = match kind {
        SetupKind::Flight => FileKind::Flight,
        SetupKind::Mission => FileKind::Mission,
        SetupKind::Drive => FileKind::Drive,
        SetupKind::Sail => FileKind::Sail,
    };
    let Some(output) = output else {
        return Ok(file.template().to_owned());
    };
    setup::write_new(output, file.template())?;
    let path = output.display();
    Ok(match kind {
        SetupKind::Flight => format!("{path} is ready. Fly it with: brant fly {path}\n"),
        SetupKind::Mission => mission_is_ready(output),
        SetupKind::Drive => format!("{path} is ready. Drive it with: brant drive {path}\n"),
        SetupKind::Sail => format!(
            "{path} is ready. Make its mission with: brant setup mission -o mission.toml\nThen sail it with: brant sail {path}\n"
        ),
    })
}

fn no_questions(about: &str) -> Box<dyn Error> {
    format!("there is no --guided for {about}: leave it out for a file with every option").into()
}

fn mission_is_ready(path: &Path) -> String {
    let path = path.display();
    format!("{path} is ready. Name it under [mission] in the config of a flight.\n")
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
        Some("mcap") => Ok(brant::logs::convert(log, output, gnss_delay)?.to_string()),
        Some("parquet") if gnss_delay.is_some() => Err("--gnss-delay-s is only for a .mcap file".into()),
        Some("parquet") => Ok(brant::logs::export(log, output)?.to_string()),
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
    check_report_paths([html, json], &[log])?;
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

/// Drives as `config` says. Returns the summary, or prints it if the robot didn't get everywhere without touching something.
fn drive_as(
    config: &DriveConfig,
    extension: Option<(&dyn Extension, Table)>,
    json: Option<&Path>,
) -> Result<String, Box<dyn Error>> {
    tell_of(config.mavlink.as_ref())?;
    let summary = match extension {
        Some((extension, table)) => drive::run_extended(config, extension, table),
        None => drive::run(config),
    }?;
    if let Some(path) = json {
        results::write(&results::drive(&summary), path)?;
    }
    let text = with_folder(&summary, &config.output);
    let Some(bad_end) = summary.bad_end() else {
        return Ok(text);
    };
    print_to(io::stdout().lock(), &text)?;
    Err(bad_end.into())
}

/// Locates the vehicle in each configured picture before running the vehicle command.
fn prepare_tags(
    sensors: Option<&SensorsConfig>,
    output: &Output,
    inputs: &[&Path],
    json: Option<&Path>,
) -> Result<Option<(String, PathBuf)>, Box<dyn Error>> {
    let Some(config) = sensors.and_then(|sensors| sensors.tags.as_ref()) else {
        return Ok(None);
    };
    if config.pictures.is_empty() {
        tags::tag_locator(config)?;
        return Ok(None);
    }
    let mut lines = vec![LOCATION_HEADS.to_owned()];
    let path = output.folder.join("tags.txt");
    let mut protected: Vec<&Path> = config.pictures.iter().map(PathBuf::as_path).collect();
    protected.extend_from_slice(inputs);
    protected.push(&config.calibration);
    check_report_paths([Some(&path), json], &protected)?;
    let locator = tags::tag_locator(config)?;
    for picture in &config.pictures {
        let location = tags::locate_picture(&locator, picture)?;
        lines.push(tags::location_line(picture, &location));
    }
    Ok(Some((format!("{}\n", lines.join("\n")), path)))
}

/// Publishes the optional AprilTag report with a successful vehicle result.
fn finish_vehicle(
    result: Result<String, Box<dyn Error>>,
    tags: Option<(String, PathBuf)>,
) -> Result<String, Box<dyn Error>> {
    let mut text = result?;
    if let Some((report, path)) = tags {
        use strapdown_cli::files::Unfinished;
        let (unfinished, mut file) = Unfinished::create(&path)?;
        file.write_all(report.as_bytes())?;
        drop(file);
        unfinished.put_in_place()?;
        writeln!(text, "AprilTag locations are in {}.", path.display())?;
    }
    Ok(text)
}

/// Records live measurements until Ctrl-C, and says meanwhile how it goes.
fn record_vehicle(
    config: &RecordConfig,
    output: &Output,
    log_name: &str,
    config_path: Option<&Path>,
    json: Option<&Path>,
) -> Result<String, Box<dyn Error>> {
    let path = output.folder.join(log_name);
    let protected: Vec<_> = config_path.into_iter().chain([path.as_path()]).collect();
    check_report_paths([json], &protected)?;
    let is_over = Arc::new(AtomicBool::new(false));
    for signal in [signal_hook::consts::SIGINT, signal_hook::consts::SIGTERM] {
        signal_hook::flag::register(signal, Arc::clone(&is_over))?;
    }
    let summary = record::record(
        config,
        &path,
        || is_over.load(Ordering::Relaxed),
        // That nobody can read this is no reason to lose the recording.
        |line| print_to(io::stderr().lock(), &format!("{line}\n")).unwrap_or(()),
    )?;
    if let Some(json) = json {
        results::write_without_replacing(&results::recording(&summary), &path, json)?;
    }
    Ok(format!("{summary}\n"))
}

/// Flies as `config` says. If that takes long, it says so first. Returns the summary, or prints how
/// it went so far if the flight ends badly.
fn fly_as(
    config: &FlightConfig,
    extension: Option<(&dyn Extension, Table)>,
    json: Option<&Path>,
) -> Result<String, Box<dyn Error>> {
    tell_of(config.mavlink.as_ref())?;
    let ended = match extension {
        Some((extension, table)) => {
            warn_of(fly::warning(config)?.as_deref())?;
            fly::run_extended(config, extension, table)
        }
        None => fly::run_with_warning(config, print_warning),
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
    tell_of(config.mavlink.as_ref())?;
    let ended = match extension {
        Some((extension, table)) => {
            warn_of(sail::warning(config)?.as_deref())?;
            sail::run_extended(config, extension, table)
        }
        None => sail::run_with_warning(config, print_warning),
    };
    report(ended, json, &config.output)
}

fn print_warning(warning: &str) {
    let _ = writeln!(io::stderr().lock(), "warning: {warning}");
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

/// Runs a single estimator over a recorded log, as `fly` and `sail` do with a recording source.
fn replay_one(
    path: &Path,
    date: Option<Date>,
    align: bool,
    estimator: EstimatorConfig,
    output: Output,
    config_path: Option<&Path>,
    json: Option<&Path>,
) -> Result<String, Box<dyn Error>> {
    let mut config = ReplayConfig {
        source: Source::Recording {
            path: path.to_owned(),
            date,
            align,
        },
        parts: None,
        withhold: None,
        corrupt: None,
        estimator: vec![estimator],
        output,
    };
    check_replay_paths(path, config_path, &config.output, [json])?;
    tell_noise(path, &mut config.estimator)?;
    let summaries = replay::run(&config)?;
    for warning in summaries.iter().filter_map(Summary::warning) {
        print_to(io::stderr().lock(), &format!("warning: {warning}\n"))?;
    }
    if let Some(json_path) = json {
        results::write_without_replacing(&results::replay(&summaries), path, json_path)?;
    }
    Ok(with_folder(replay::summary_table(&summaries), &config.output))
}

/// Tells these `filters` the noise of the IMU that the vehicle measured before the start of this `log`, and says so.
fn tell_noise(log: &Path, filters: &mut [EstimatorConfig]) -> Result<(), Box<dyn Error>> {
    let Some(noise) = imu_noise::told(log, filters)? else {
        return Ok(());
    };
    let note = format!(
        "note: the IMU was noisier before the start than stated. As on the vehicle, a filter that states less is told {} m/s²/√Hz for its \
         accelerometer and {} rad/s/√Hz for its gyroscope.\n",
        noise.accel_noise_m_s2_per_sqrt_hz, noise.gyro_noise_rad_s_per_sqrt_hz
    );
    Ok(print_to(io::stderr().lock(), &note)?)
}

/// Runs a log through the filters that `config_path` names, and says how they did.
fn replay(config_path: &Path, html: Option<&Path>, json: Option<&Path>) -> Result<String, Box<dyn Error>> {
    let mut config = ReplayConfig::read(config_path)?;
    let Source::Recording { path: input, .. } = &config.source;
    check_replay_paths(input, Some(config_path), &config.output, [html, json])?;
    tell_noise(input, &mut config.estimator)?;
    let summaries = replay::run(&config)?;
    // These are about recordings, and would say little about errors that were asked for.
    for warning in summaries
        .iter()
        .filter(|_| config.corrupt.is_none())
        .filter_map(Summary::warning)
    {
        print_to(io::stderr().lock(), &format!("warning: {warning}\n"))?;
    }
    let text = replay::summary_table(&summaries);
    if let Some(path) = html {
        doctor::write_summary_html("Navigation filter comparison", &text, input, path)?;
    }
    if let Some(path) = json {
        results::write_without_replacing(&results::replay(&summaries), input, path)?;
    }
    Ok(with_folder(text, &config.output))
}

fn check_replay_paths<const COUNT: usize>(
    input: &Path,
    config: Option<&Path>,
    output: &Output,
    reports: [Option<&Path>; COUNT],
) -> Result<(), Box<dyn Error>> {
    let log = output.folder.join("replay.mcap");
    let plot = output.folder.join("track.svg");
    let inputs: Vec<_> = config.into_iter().chain([input]).collect();
    check_report_paths([Some(log.as_path()), Some(plot.as_path())], &inputs)?;
    let protected: Vec<_> = inputs.into_iter().chain([log.as_path(), plot.as_path()]).collect();
    check_report_paths(reports, &protected)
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
