//! What the studies of a design have in common: a config, and many runs of it.
//!
//! A study runs a simulation again and again, each time with other random numbers, and says something about all of the runs. Each run has a
//! seed, so it can be made again.

use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU32, AtomicUsize, Ordering};
use std::{env, fs, process, thread};

use strapdown::Micros;
use strapdown_cli::simulation::SimulationError;

use crate::config::{
    ConfigError, DriveFile, DriveSource, FlightConfig, FlightSource, RoutePlanConfig, SailConfig, SailSource,
    looks_like_drive, looks_like_sail, table_of,
};
use crate::drive::{DriveConfig, DriveError, DriveSummary};
use crate::extension::{Extended, Extension};
use crate::fly::{
    FlightError, FlightSummary, Medium, Orders, Sources, boat, check_with, file_names, orders_of, run_with,
};
use crate::participation::Guest;
use crate::score::Score;

/// Why a config can't be studied.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum StudyError {
    /// The config can't be read.
    #[error(transparent)]
    Config(#[from] ConfigError),
    /// There is nothing to say anything about.
    #[error("a study needs at least one run")]
    NoRuns,
    /// The config is for a recorded log or for hardware.
    #[error("a study needs a simulated flight, drive or trip, not a recording or hardware source")]
    NotSimulated,
    /// A ground station commands the vehicle, so no two runs are the same.
    #[error("a study needs a run that is the same each time: take `[mavlink]` out, and name a mission, legs or goals")]
    GroundStation,
    /// No run of the flight or trip can begin.
    #[error(transparent)]
    Flight(#[from] FlightError),
    /// The filter isn't one that can be analysed from a single run.
    #[error(
        "this analysis is for the filter of a vehicle on the Earth. In a local frame, as a robot has in its rooms, the vehicle has another \
         one: `brant doctor consistency` and, for a drive, `brant doctor budget` study that"
    )]
    OtherFilter,
    /// The filter or the log of the run can't be analysed.
    #[error(transparent)]
    Analysis(#[from] SimulationError),
    /// No run of the drive can begin.
    #[error(transparent)]
    Drive(#[from] DriveError),
    /// Every run went wrong.
    #[error("no run came to its end. The first, with seed {seed}: {cause}")]
    NoneFinished {
        /// The seed of the first run.
        seed: u64,
        /// What went wrong in it.
        cause: String,
    },
}

/// A simulation that can be run many times.
#[derive(Clone, Debug)]
#[non_exhaustive]
pub enum StudyConfig {
    /// A flight.
    Flight(Box<FlightConfig>),
    /// The trip of a boat.
    Sail(Box<SailConfig>),
    /// The drive of a robot.
    Drive(Box<DriveFile>),
}

/// A config to study, with the [extension](crate::extension) of the program, which takes part in each run if the config has its table.
#[derive(Clone, Debug)]
pub struct Study<'a> {
    config: StudyConfig,
    guest: Option<Guest<'a>>,
}

impl<'a> Study<'a> {
    /// Reads the config file at `path`, in which the `extension` can have a table and a [block](crate::extension::BlockKind) of states.
    ///
    /// # Errors
    ///
    /// Returns a [`StudyError`] if the config can't be read or isn't that of a simulation.
    pub fn read(path: &Path, extension: Option<&'a dyn Extension>) -> Result<Self, StudyError> {
        Self::read_as(path, None, extension)
    }

    /// Reads the config file at `path` with `number` in place of what it has under `key`, such as `estimator.imu_noise_scale`. It can also be a key
    /// of the `extension`.
    ///
    /// # Errors
    ///
    /// As [`read`](Self::read), and if the config has no section for the key, or can't use the number there.
    pub fn read_with(
        path: &Path,
        key: &str,
        number: f64,
        extension: Option<&'a dyn Extension>,
    ) -> Result<Self, StudyError> {
        Self::read_as(path, Some((key, number)), extension)
    }

    fn read_as(
        path: &Path,
        number: Option<(&str, f64)>,
        extension: Option<&'a dyn Extension>,
    ) -> Result<Self, StudyError> {
        let (config, table) = match StudyKind::of(path)? {
            StudyKind::Flight => {
                let Extended { config, table, .. } = FlightConfig::read_as(path, number, None, extension)?;
                (StudyConfig::Flight(Box::new(config)), table)
            }
            StudyKind::Sail => {
                let Extended { config, table, .. } = SailConfig::read_as(path, number, None, extension)?;
                (StudyConfig::Sail(Box::new(config)), table)
            }
            StudyKind::Drive => {
                let Extended { config, table, .. } = DriveFile::read_as(path, number, None, extension)?;
                (StudyConfig::Drive(Box::new(config)), table)
            }
        };
        Ok(Self {
            config: config.check_source()?,
            guest: extension
                .zip(table)
                .map(|(extension, table)| Guest { extension, table }),
        })
    }

    /// What is simulated.
    pub const fn config(&self) -> &StudyConfig {
        &self.config
    }
}

impl StudyConfig {
    /// The config, if its source is a simulator and nobody commands the vehicle.
    fn check_source(self) -> Result<Self, StudyError> {
        let (is_simulated, is_commanded) = match &self {
            Self::Flight(config) => (
                matches!(config.source, FlightSource::Simulator { .. }),
                config.mavlink.is_some(),
            ),
            Self::Sail(config) => (
                matches!(config.source, SailSource::Simulator { .. }),
                config.mavlink.is_some(),
            ),
            Self::Drive(config) => (
                matches!(config.source, DriveSource::Simulator { .. }),
                config.mavlink.is_some(),
            ),
        };
        if !is_simulated {
            return Err(StudyError::NotSimulated);
        }
        if is_commanded {
            return Err(StudyError::GroundStation);
        }
        Ok(self)
    }

    /// The other files that the config names, which no report may overwrite.
    pub fn files(&self) -> Vec<&Path> {
        let (mission, route) = match self {
            Self::Flight(config) => {
                let route = match &config.route {
                    Some(RoutePlanConfig::File(path)) => Some(path.as_path()),
                    _ => None,
                };
                (config.mission.as_ref(), route)
            }
            Self::Sail(config) => (config.mission.as_ref(), None),
            Self::Drive(config) => return config.files(),
        };
        let mission = mission.map(|mission| mission.file.as_path());
        mission.into_iter().chain(route).collect()
    }

    /// What the config calls the navigation filter.
    pub(crate) fn estimator_name(&self) -> &str {
        match self {
            Self::Flight(config) if config.local_frame.is_none() => config.estimator.name(),
            Self::Sail(config) if config.local_frame.is_none() => config.estimator.name(),
            _ => "navigation",
        }
    }

    /// The seed of the first run.
    pub(crate) const fn first_seed(&self) -> u64 {
        match self {
            Self::Flight(config) => match config.source {
                FlightSource::Simulator { seed, .. } => seed,
                _ => 0,
            },
            Self::Sail(config) => match config.source {
                SailSource::Simulator { seed, .. } => seed,
                _ => 0,
            },
            Self::Drive(config) => match config.source {
                DriveSource::Simulator { seed, .. } => seed,
                DriveSource::Recording { .. } | DriveSource::Hardware { .. } => 0,
            },
        }
    }
}

/// Which command a config is for.
#[derive(Clone, Copy, Debug)]
enum StudyKind {
    Flight,
    Sail,
    Drive,
}

impl StudyKind {
    fn of(path: &Path) -> Result<Self, ConfigError> {
        let file = table_of(path)?;
        Ok(if looks_like_sail(&file) {
            Self::Sail
        } else if looks_like_drive(&file) {
            Self::Drive
        } else {
            Self::Flight
        })
    }
}

/// How a run went.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct StudyRun {
    /// Its seed.
    pub(crate) seed: u64,
    /// How its estimator did, or what ended the run too early.
    pub(crate) result: Result<Score, String>,
}

/// A run in which nothing was wrong.
pub(crate) struct RunWithoutErrors {
    /// Where its log is.
    pub(crate) log: PathBuf,
    /// How long it took.
    pub(crate) duration: Micros,
}

/// Runs `config` once with sensors that have no errors, and its results in `folder`.
pub(crate) fn without_errors(study: &Study<'_>, folder: &Path) -> Result<RunWithoutErrors, StudyError> {
    let ready = Ready::new(&study.config)?;
    let seed = study.config.first_seed();
    let guest = study.guest.as_ref();
    let (summary, medium) = match &ready {
        Ready::Flight(config, orders) => {
            let config = with_seed(config, seed, folder);
            (run_with(&config, Sources::None, orders.clone(), guest)?, Medium::Air)
        }
        Ready::Sail(config, orders) => {
            let config = trip_with_seed(config, seed, folder);
            (
                boat::run_with(&config, Sources::None, orders.clone(), guest)?,
                Medium::Water,
            )
        }
        Ready::Drive(_) => return Err(StudyError::OtherFilter),
    };
    let [log, ..] = file_names(medium);
    Ok(RunWithoutErrors {
        log: folder.join(log),
        duration: summary.duration,
    })
}

/// A config that has been checked, with all that its runs share.
enum Ready<'a> {
    Flight(&'a FlightConfig, Option<Orders<'a>>),
    Sail(&'a SailConfig, Orders<'a>),
    Drive(Box<DriveConfig>),
}

impl<'a> Ready<'a> {
    fn new(config: &'a StudyConfig) -> Result<Self, StudyError> {
        Ok(match config {
            StudyConfig::Flight(config) => {
                let orders = orders_of(config)?;
                check_with(config, orders.clone())?;
                Self::Flight(config, orders)
            }
            StudyConfig::Sail(config) => {
                let orders = boat::orders_of(config)?;
                boat::check_with(config, orders.clone())?;
                Self::Sail(config, orders)
            }
            StudyConfig::Drive(file) => {
                let config = DriveConfig::try_from(file.as_ref())?;
                crate::drive::check(&config)?;
                Self::Drive(Box::new(config))
            }
        })
    }

    /// The run with this `seed`, in which the `guest` takes part, with its results in `folder`. That it ends too early is a result, and that
    /// it can't begin is an error.
    fn run(&self, seed: u64, folder: &Path, guest: Option<&Guest<'_>>) -> Result<Result<Score, String>, StudyError> {
        match self {
            Self::Flight(config, orders) => {
                let config = with_seed(config, seed, folder);
                score_of(run_with(&config, Sources::All, orders.clone(), guest))
            }
            Self::Sail(config, orders) => {
                let config = trip_with_seed(config, seed, folder);
                score_of(boat::run_with(&config, Sources::All, orders.clone(), guest))
            }
            Self::Drive(config) => {
                let mut config = config.as_ref().clone();
                config.seed = seed;
                folder.clone_into(&mut config.output.folder);
                score_of_drive(crate::drive::run_from(&config, Sources::All, guest))
            }
        }
    }
}

/// How a flight or a trip went, or the error if a setting can't be used. Only an extension still refuses one of its own by now.
fn score_of(run: Result<FlightSummary, FlightError>) -> Result<Result<Score, String>, StudyError> {
    match run {
        Ok(summary) => Ok(Ok(summary.score)),
        Err(refusal @ (FlightError::Config(_) | FlightError::Setting { .. })) => Err(refusal.into()),
        Err(error) => Ok(Err(error.to_string())),
    }
}

/// [`score_of`] for a drive.
fn score_of_drive(run: Result<DriveSummary, DriveError>) -> Result<Result<Score, String>, StudyError> {
    match run {
        Ok(summary) => Ok(match summary.stopped {
            Some(why) => Err(format!("the drive was over early: {why}")),
            None => Ok(summary.score),
        }),
        Err(refusal @ DriveError::ExtensionSetting { .. }) => Err(refusal.into()),
        Err(error) => Ok(Err(error.to_string())),
    }
}

/// The flight of `config` with another `seed` and its results in `folder`.
pub(crate) fn with_seed(config: &FlightConfig, next_seed: u64, folder: &Path) -> FlightConfig {
    let mut copy = config.clone();
    if let FlightSource::Simulator { seed, .. } = &mut copy.source {
        *seed = next_seed;
    }
    folder.clone_into(&mut copy.output.folder);
    // Its pictures take time, and nothing here looks at them.
    if let Some(sensors) = &mut copy.sensors {
        sensors.camera = None;
    }
    copy
}

/// The trip of `config` with another `seed` and its results in `folder`.
pub(crate) fn trip_with_seed(config: &SailConfig, next_seed: u64, folder: &Path) -> SailConfig {
    let mut copy = config.clone();
    if let SailSource::Simulator { seed, .. } = &mut copy.source {
        *seed = next_seed;
    }
    folder.clone_into(&mut copy.output.folder);
    copy
}

/// Runs the config of `study` with so many seeds, from its own on, on all cores of the computer. The result is the same with any number of these. The output folder
/// of the config is left alone.
pub(crate) fn run_many(study: &Study<'_>, runs: u32) -> Result<Vec<StudyRun>, StudyError> {
    if runs == 0 {
        return Err(StudyError::NoRuns);
    }
    let ready = Ready::new(&study.config)?;
    let first = study.config.first_seed();
    let seeds: Vec<_> = (0..runs).map(|run| first.wrapping_add(u64::from(run))).collect();
    in_parallel(&seeds, |seed| {
        let folder = OwnFolder::new();
        Ok(StudyRun {
            seed: *seed,
            result: ready.run(*seed, folder.path(), study.guest.as_ref())?,
        })
    })
}

/// Does all `jobs` on all cores. The results are in the order of the jobs. If some fail, the error is that of the first of them.
pub(crate) fn in_parallel<J: Sync, T: Send, E: Send>(
    jobs: &[J],
    work: impl Fn(&J) -> Result<T, E> + Sync,
) -> Result<Vec<T>, E> {
    let next = AtomicUsize::new(0);
    let work = || {
        let mut done = Vec::new();
        loop {
            let index = next.fetch_add(1, Ordering::Relaxed);
            let Some(job) = jobs.get(index) else {
                return done;
            };
            let result = work(job);
            if result.is_err() {
                // Those before this one are under way already, and no later one matters.
                next.store(jobs.len(), Ordering::Relaxed);
            }
            done.push((index, result));
        }
    };
    let workers = thread::available_parallelism().map_or(1, usize::from);
    let mut done: Vec<_> = thread::scope(|scope| {
        let mut others = Vec::new();
        for _ in 1..workers {
            others.push(scope.spawn(work));
        }
        let mut done = work();
        done.extend(others.into_iter().filter_map(|other| other.join().ok()).flatten());
        done
    });
    done.sort_by_key(|(index, _)| *index);
    done.into_iter().map(|(_, result)| result).collect()
}

/// A folder for the results of one run, which nobody looks at. It goes away with this.
pub(crate) struct OwnFolder(PathBuf);

impl OwnFolder {
    pub(crate) fn new() -> Self {
        static COUNT: AtomicU32 = AtomicU32::new(0);
        let number = COUNT.fetch_add(1, Ordering::Relaxed);
        Self(env::temp_dir().join(format!("brant-study-{}-{number}", process::id())))
    }

    pub(crate) fn path(&self) -> &Path {
        &self.0
    }
}

impl Drop for OwnFolder {
    fn drop(&mut self) {
        // What can't be removed is in the folder for temporary files.
        fs::remove_dir_all(&self.0).ok();
    }
}
