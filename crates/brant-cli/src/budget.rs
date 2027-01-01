//! Which error of a sensor costs a flight, a trip or a drive the most: an error budget.
//!
//! [`run`] flies the same flight many times, with other random numbers each time. It does so with all errors, with each
//! [`ErrorSource`] alone, and with none. The autopilot and its estimator are the same in every flight, so an estimator that
//! expects noise expects it also where there is none.
//!
//! As long as the errors are small, they add up like the sides of a right-angled triangle: the squares of the parts
//! together are the square of the whole. How far that is from true is in the budget as [`left_over`](Budget::left_over).

use std::fmt;
use std::path::Path;

use strapdown::uom::si::f64::Length;
use strapdown::uom::si::length::meter;
use strapdown_cli::table::table;

use crate::config::{
    ConfigError, DriveFile, DriveSource, FlightConfig, FlightSource, SailConfig, SailSource, SensorsConfig, from_toml,
    looks_like_drive, looks_like_sail, text_of,
};
use crate::drive::{self, DriveConfig, DriveError};
use crate::extension::{Extended, Extension, Table};
use crate::fly::{ErrorSource, FlightError, FlightSummary, Sources, boat, run_with};
use crate::participation::Guest;
use crate::study::{OwnFolder, in_parallel, trip_with_seed, with_seed};

/// Why there is no budget.
#[derive(Debug, thiserror::Error)]
pub enum BudgetError {
    /// The budget config could not be read.
    #[error(transparent)]
    Config(#[from] ConfigError),
    /// There are no flights to compare.
    #[error("a budget needs at least one run")]
    NoRuns,
    /// The config is for a recorded log or hardware source rather than a simulation.
    #[error("an error budget needs a simulated flight, drive or trip, not a recording or hardware source")]
    NotSimulated,
    /// The budget needs a simulation on the Earth.
    #[error("[navigation]: an error budget needs a geodetic simulation")]
    LocalFrame,
    /// A ground station commands the vehicle, so no two flights are the same.
    #[error(
        "a budget needs a flight that is the same each time: take `[mavlink]` out, and name a mission, legs or goals"
    )]
    GroundStation,
    /// Not even the flight with all errors can be flown.
    #[error(transparent)]
    Unusable(FlightError),
    /// Not even the drive with all errors can begin.
    #[error(transparent)]
    UnusableDrive(DriveError),
    /// A flight was over before the GNSS outage of its config began, so it has no error without GNSS.
    #[error(
        "with {which} and seed {seed}: the flight was over before the `gnss_outage` in `[source]` began: let it begin earlier, or \
         take it out"
    )]
    OutageNotReached {
        /// Which errors there were.
        which: String,
        /// The seed of its random numbers.
        seed: u64,
    },
    /// A flight didn't come to its end.
    #[error("with {which} and seed {seed}: {cause}")]
    Flight {
        /// Which errors there were.
        which: String,
        /// The seed of its random numbers.
        seed: u64,
        /// What happened.
        cause: FlightError,
    },
    /// A drive didn't come to its end.
    #[error("with {which} and seed {seed}: {cause}")]
    Drive {
        /// Which errors there were.
        which: String,
        /// The seed of its random numbers.
        seed: u64,
        /// What happened.
        cause: String,
    },
}

/// How far off the position was in one run.
#[derive(Clone, Copy, Debug)]
struct PositionErrors {
    over_run: Length,
    /// The largest without GNSS, if there was such a time.
    in_outage: Option<Length>,
}

impl From<FlightSummary> for PositionErrors {
    fn from(summary: FlightSummary) -> Self {
        Self {
            over_run: summary.position_error.size.rms,
            in_outage: summary.outage.map(|outage| outage.position_error),
        }
    }
}

/// Why one run has no errors.
enum Failure {
    Flight(FlightError),
    Drive(String),
}

impl Failure {
    fn with(self, which: String, seed: u64) -> BudgetError {
        match self {
            Self::Flight(cause) => BudgetError::Flight { which, seed, cause },
            Self::Drive(cause) => BudgetError::Drive { which, seed, cause },
        }
    }
}

/// A config file that an error budget can run on: a flight, a boat trip or a drive.
#[derive(Clone, Debug, PartialEq)]
pub enum BudgetConfig {
    /// A multirotor or fixed-wing flight.
    Flight(FlightConfig),
    /// A boat trip on simulated water.
    Sail(SailConfig),
    /// The drive of a robot in simulated rooms.
    Drive(DriveFile),
}

impl BudgetConfig {
    /// Reads the config file of a flight, a trip or a drive at `path`.
    ///
    /// # Errors
    ///
    /// Returns [`BudgetError::Config`] for an unreadable or invalid config, or [`BudgetError::NotSimulated`] for a recording or hardware source.
    pub fn read(path: &Path) -> Result<Self, BudgetError> {
        Self::read_as(path, None).map(|read| read.config)
    }

    /// The same for a config in which the `extension` can have a table and a [block](crate::extension::BlockKind) of states. Also returns the
    /// table, if the file has it.
    ///
    /// # Errors
    ///
    /// As [`read`](Self::read), and if the extension or a block has a name that is taken.
    pub fn read_extended(path: &Path, extension: &dyn Extension) -> Result<Extended<Self>, BudgetError> {
        Self::read_as(path, Some(extension))
    }

    fn read_as(path: &Path, extension: Option<&dyn Extension>) -> Result<Extended<Self>, BudgetError> {
        let text = text_of(path)?;
        let file: toml::Table = from_toml(path, &text)?;
        let kind = file
            .get("source")
            .and_then(|source| source.get("kind"))
            .and_then(toml::Value::as_str);
        if matches!(kind, Some("recording" | "hardware")) {
            return Err(BudgetError::NotSimulated);
        }
        Ok(if looks_like_sail(&file) {
            SailConfig::read_as(path, None, None, extension)?.map(Self::Sail)
        } else if looks_like_drive(&file) {
            DriveFile::read_as(path, None, None, extension)?.map(Self::Drive)
        } else {
            FlightConfig::read_as(path, None, None, extension)?.map(Self::Flight)
        })
    }

    /// The other files that the config names, which no report may overwrite.
    pub fn files(&self) -> Vec<&Path> {
        let (mission, route) = match self {
            Self::Flight(config) => {
                let route = match &config.route {
                    Some(crate::config::RoutePlanConfig::File(path)) => Some(path.as_path()),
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

    /// Runs the error budget for this config with `runs` seeds.
    ///
    /// # Errors
    ///
    /// Returns a [`BudgetError`] if there are no runs, if a ground station is to command the vehicle, if a run cannot
    /// finish, or if one is over before its GNSS outage begins.
    pub fn run(&self, runs: u32) -> Result<Budget, BudgetError> {
        self.run_as(runs, None)
    }

    /// The same with an `extension` that takes part in each run with its `table`. It is a [source of errors](ErrorSource::Extension), too.
    ///
    /// # Errors
    ///
    /// As [`run`](Self::run), and if the extension can't use its table or can't go on.
    pub fn run_extended(&self, runs: u32, extension: &dyn Extension, table: Table) -> Result<Budget, BudgetError> {
        self.run_as(runs, Some(&Guest { extension, table }))
    }

    fn run_as(&self, runs: u32, guest: Option<&Guest<'_>>) -> Result<Budget, BudgetError> {
        match self {
            Self::Flight(config) => fly(config, runs, guest),
            Self::Sail(config) => sail(config, runs, guest),
            Self::Drive(config) => drive(config, runs, guest),
        }
    }
}

/// Which source of errors costs a flight, a trip or a drive how much. Its `Display` is what `brant doctor budget` prints.
#[derive(Clone, Debug, PartialEq)]
pub struct Budget {
    /// The seed of the first run. The next one has the next.
    pub first_seed: u64,
    /// How many runs there were with each set of errors.
    pub runs: u32,
    /// What was measured in each run.
    pub measure: Measure,
    /// The error with all sources, as the RMS over the runs.
    pub whole: Length,
    /// The error with none of them. It is from the flight itself, such as the steps in which the estimator calculates.
    pub without_any: Length,
    /// What each source costs, the most expensive first. A sensor that isn't on board isn't here.
    pub parts: Vec<Part>,
}

/// Which error of a run a budget is about.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Measure {
    /// The largest error of the position while there was no GNSS.
    LargestInOutage,
    /// The RMS of the error of the position over the run, for one without an outage of GNSS.
    OverFlight,
}

impl Measure {
    const fn for_outage(has_outage: bool) -> Self {
        if has_outage {
            Self::LargestInOutage
        } else {
            Self::OverFlight
        }
    }

    /// This error of a run, or `None` if the run was over before its outage.
    const fn error_of(self, errors: &PositionErrors) -> Option<Length> {
        match self {
            Self::LargestInOutage => errors.in_outage,
            Self::OverFlight => Some(errors.over_run),
        }
    }
}

/// What one source costs.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Part {
    /// The source.
    pub source: ErrorSource,
    /// The error that it adds by itself, as the RMS over the runs.
    pub alone: Length,
}

impl Budget {
    /// Which share of the square of the whole error `part` has. With all other shares, it makes about 1.
    pub fn share(&self, part: &Part) -> f64 {
        self.share_of(square(part.alone))
    }

    /// The share that the parts and the flight itself don't explain. It is negative if they are more than the whole.
    pub fn left_over(&self) -> f64 {
        let parts: f64 = self.parts.iter().map(|part| square(part.alone)).sum();
        1.0 - self.share_of(parts + square(self.without_any))
    }

    /// The whole error if the errors of the source of `part` were only this `factor` as large, as with a better sensor.
    pub fn whole_with(&self, part: &Part, factor: f64) -> Length {
        let gained = square(part.alone) * (1.0 - factor * factor);
        root(square(self.whole) - gained)
    }

    /// A length in metres, in as many digits as the errors of this budget need. A robot in rooms is off by a few millimetres.
    fn meters(&self, length: Length) -> String {
        let decimals = if self.whole.get::<meter>() < 0.1 { 4 } else { 2 };
        format!("{:.decimals$}", length.get::<meter>())
    }

    fn share_of(&self, square_meters: f64) -> f64 {
        square_meters / square(self.whole)
    }
}

impl fmt::Display for Budget {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let measure = match self.measure {
            Measure::LargestInOutage => "The largest error of the position without GNSS",
            Measure::OverFlight => "The error of the position over the run",
        };
        let last_seed = self.first_seed.saturating_add(u64::from(self.runs).saturating_sub(1));
        writeln!(
            f,
            "{measure} is {} m, the RMS of the runs with seeds {} to {last_seed}.\n",
            self.meters(self.whole),
            self.first_seed
        )?;
        let percent = |share: f64| format!("{:.0}", 100.0 * share);
        let mut rows: Vec<_> = self
            .parts
            .iter()
            .map(|part| {
                [
                    part.source.name().to_owned(),
                    self.meters(part.alone),
                    percent(self.share(part)),
                    self.meters(self.whole_with(part, 0.5)),
                ]
            })
            .collect();
        rows.push([
            "none of these".to_owned(),
            self.meters(self.without_any),
            percent(self.share_of(square(self.without_any))),
            String::new(),
        ]);
        rows.push([
            "left over".to_owned(),
            String::new(),
            percent(self.left_over()),
            String::new(),
        ]);
        f.write_str(&table(
            ["source", "alone (m)", "share (%)", "all, with half of it (m)"],
            &rows,
        ))
    }
}

/// Flies the flight of `config` with `runs` seeds, from that of the config on, and says what each source of errors costs.
///
/// It uses all cores of the computer, and the result is the same with any number of them. It leaves the output folder of
/// the config alone.
///
/// # Errors
///
/// Returns a [`BudgetError`] if there are no runs, if a ground station is to command the vehicle, if a flight can't be
/// flown to its end, or if one is over before its GNSS outage begins.
///
/// # Examples
///
/// ```no_run
/// use std::path::Path;
///
/// use brant_cli::budget;
/// use brant_cli::config::FlightConfig;
///
/// let config = FlightConfig::read(Path::new("examples/fixed-wing.toml"))?;
/// let budget = budget::run(&config, 20)?;
/// println!("The most expensive one: {}", budget.parts[0].source.name());
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
pub fn run(config: &FlightConfig, runs: u32) -> Result<Budget, BudgetError> {
    fly(config, runs, None)
}

fn fly(config: &FlightConfig, runs: u32, guest: Option<&Guest<'_>>) -> Result<Budget, BudgetError> {
    if runs == 0 {
        return Err(BudgetError::NoRuns);
    }
    let FlightSource::Simulator {
        seed: first_seed,
        gnss_outage,
        ..
    } = config.source
    else {
        return Err(BudgetError::NotSimulated);
    };
    if config.local_frame.is_some() {
        return Err(BudgetError::LocalFrame);
    }
    if config.mavlink.is_some() {
        return Err(BudgetError::GroundStation);
    }
    crate::fly::check_start_on_the_earth(config).map_err(BudgetError::Unusable)?;
    let orders = crate::fly::orders_of(config).map_err(BudgetError::Unusable)?;
    crate::fly::check_with(config, orders.clone()).map_err(BudgetError::Unusable)?;
    let sources = sources_of(
        &config.sensors_on_board(),
        config.mission.is_some() || config.route.is_some(),
        guest.is_some(),
    );
    let measure = Measure::for_outage(gnss_outage.is_some());
    compute(first_seed, runs, measure, sources, |sources, next_seed, folder| {
        let copy = with_seed(config, next_seed, folder);
        let summary = run_with(&copy, sources, orders.clone(), guest).map_err(Failure::Flight);
        summary.map(PositionErrors::from)
    })
}

/// Sails the trip of `config` with `runs` seeds, from that of the config on, and says what each source of errors costs.
///
/// It uses all cores of the computer, and the result is the same with any number of them. It leaves the output folder of
/// the config alone.
///
/// # Errors
///
/// Returns a [`BudgetError`] if there are no runs, if the config is not simulated, if a trip can't be sailed to its end,
/// or if one is over before its GNSS outage begins.
pub fn run_sail(config: &SailConfig, runs: u32) -> Result<Budget, BudgetError> {
    sail(config, runs, None)
}

fn sail(config: &SailConfig, runs: u32, guest: Option<&Guest<'_>>) -> Result<Budget, BudgetError> {
    if runs == 0 {
        return Err(BudgetError::NoRuns);
    }
    let SailSource::Simulator {
        seed: first_seed,
        gnss_outage,
        ..
    } = config.source
    else {
        return Err(BudgetError::NotSimulated);
    };
    if config.local_frame.is_some() {
        return Err(BudgetError::LocalFrame);
    }
    let orders = boat::orders_of(config).map_err(BudgetError::Unusable)?;
    boat::check_with(config, orders.clone()).map_err(BudgetError::Unusable)?;
    let sources = sources_of(&config.sensors_on_board(), true, guest.is_some());
    let measure = Measure::for_outage(gnss_outage.is_some());
    compute(first_seed, runs, measure, sources, |sources, next_seed, folder| {
        let copy = trip_with_seed(config, next_seed, folder);
        let summary = boat::run_with(&copy, sources, orders.clone(), guest).map_err(Failure::Flight);
        summary.map(PositionErrors::from)
    })
}

/// Drives the robot of `config` with `runs` seeds, from that of the config on, and says what each source of errors costs its navigation.
///
/// It uses all cores of the computer, and the result is the same with any number of them. It leaves the output folder of the config alone. For a robot
/// that has a map from the start, how far off it was told to be isn't a source: that is the same in each drive, and in "none of these".
///
/// # Errors
///
/// Returns a [`BudgetError`] if there are no runs, if the config is not simulated, if a ground station is to command the robot, or if a drive doesn't come to
/// its end.
pub fn run_drive(config: &DriveFile, runs: u32) -> Result<Budget, BudgetError> {
    drive(config, runs, None)
}

fn drive(config: &DriveFile, runs: u32, guest: Option<&Guest<'_>>) -> Result<Budget, BudgetError> {
    if runs == 0 {
        return Err(BudgetError::NoRuns);
    }
    let DriveSource::Simulator { seed: first_seed, .. } = config.source else {
        return Err(BudgetError::NotSimulated);
    };
    if config.mavlink.is_some() {
        return Err(BudgetError::GroundStation);
    }
    let on_board = config.sensors_on_board();
    let config = DriveConfig::try_from(config).map_err(BudgetError::UnusableDrive)?;
    drive::check(&config).map_err(BudgetError::UnusableDrive)?;
    let sources = sources_of(&on_board, true, guest.is_some());
    compute(
        first_seed,
        runs,
        Measure::OverFlight,
        sources,
        |sources, seed, folder| {
            let mut copy = config.clone();
            copy.seed = seed;
            folder.clone_into(&mut copy.output.folder);
            let summary = drive::run_from(&copy, sources, guest).map_err(|cause| Failure::Drive(cause.to_string()))?;
            match summary.stopped {
                Some(why) => Err(Failure::Drive(why.to_string())),
                None => Ok(PositionErrors {
                    over_run: summary.navigation_position_error.rms,
                    in_outage: None,
                }),
            }
        },
    )
}

fn compute(
    first_seed: u64,
    runs: u32,
    measure: Measure,
    sources: Vec<ErrorSource>,
    simulate: impl Fn(Sources, u64, &Path) -> Result<PositionErrors, Failure> + Sync,
) -> Result<Budget, BudgetError> {
    let sets: Vec<_> = [Sources::All, Sources::None]
        .into_iter()
        .chain(sources.iter().copied().map(Sources::Only))
        .collect();
    let means = mean_squares(first_seed, &sets, runs, measure, &simulate)?;
    let (whole, rest) = means
        .split_first()
        .map_or((0.0, &[][..]), |(whole, rest)| (*whole, rest));
    let (none, alone) = rest
        .split_first()
        .map_or((0.0, &[][..]), |(none, alone)| (*none, alone));
    let mut parts: Vec<_> = sources
        .into_iter()
        .zip(alone)
        .map(|(source, square)| Part {
            source,
            alone: root(square - none),
        })
        .collect();
    parts.sort_by(|one, other| other.alone.value.total_cmp(&one.alone.value));
    Ok(Budget {
        first_seed,
        runs,
        measure,
        whole: root(whole),
        without_any: root(none),
        parts,
    })
}

/// The sources of errors that the estimator of a vehicle can suffer from.
fn sources_of(on_board: &SensorsConfig, starts_on_the_ground: bool, has_guest: bool) -> Vec<ErrorSource> {
    ErrorSource::ALL
        .into_iter()
        .filter(|source| match source {
            ErrorSource::Gnss => on_board.gnss.is_some(),
            ErrorSource::Baro => on_board.baro.is_some(),
            ErrorSource::Mag => on_board.mag.is_some(),
            ErrorSource::AccelBias | ErrorSource::AccelNoise | ErrorSource::GyroBias | ErrorSource::GyroNoise => {
                !on_board.imu.is_empty()
            }
            ErrorSource::Odometry => !on_board.odometry.is_empty(),
            ErrorSource::SecondOdometry => on_board.odometry.len() > 1,
            ErrorSource::Lidar => on_board.lidar.is_some(),
            ErrorSource::Start => !starts_on_the_ground,
            ErrorSource::Extension => has_guest,
        })
        .collect()
}

/// The mean over the runs of the squared error with each of the `sets` of sources, in square metres.
fn mean_squares(
    first_seed: u64,
    sets: &[Sources],
    runs: u32,
    measure: Measure,
    simulate: &(impl Fn(Sources, u64, &Path) -> Result<PositionErrors, Failure> + Sync),
) -> Result<Vec<f64>, BudgetError> {
    let flights: Vec<_> = sets
        .iter()
        .flat_map(|sources| (0..runs).map(|run| (*sources, first_seed.wrapping_add(u64::from(run)))))
        .collect();
    let squares = in_parallel(&flights, |(sources, seed)| {
        squared_error(*sources, *seed, measure, simulate)
    })?;
    let per_set = usize::try_from(runs).unwrap_or(usize::MAX);
    Ok(squares
        .chunks(per_set)
        .map(|squares| squares.iter().sum::<f64>() / f64::from(runs))
        .collect())
}

/// The square of the error of one run, in square metres.
fn squared_error(
    sources: Sources,
    seed: u64,
    measure: Measure,
    simulate: &(impl Fn(Sources, u64, &Path) -> Result<PositionErrors, Failure> + Sync),
) -> Result<f64, BudgetError> {
    let folder = OwnFolder::new();
    let which = || match sources {
        Sources::All => "all errors".to_owned(),
        Sources::Only(source) => format!("only the errors of one source ({})", source.name()),
        Sources::None => "no errors".to_owned(),
    };
    let errors = simulate(sources, seed, folder.path()).map_err(|failure| failure.with(which(), seed))?;
    measure
        .error_of(&errors)
        .map(square)
        .ok_or_else(|| BudgetError::OutageNotReached { which: which(), seed })
}

fn square(length: Length) -> f64 {
    length.get::<meter>() * length.get::<meter>()
}

/// Nothing is less than zero, but for the chance in a few runs.
fn root(square_meters: f64) -> Length {
    Length::new::<meter>(square_meters.max(0.0).sqrt())
}
