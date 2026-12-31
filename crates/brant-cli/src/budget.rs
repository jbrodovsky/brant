//! Which error of a sensor costs a flight the most: an error budget.
//!
//! [`run`] flies the same flight many times, with other random numbers each time. It does so with all errors, with each
//! [`ErrorSource`] alone, and with none. The autopilot and its estimator are the same in every flight, so an estimator that
//! expects noise expects it also where there is none.
//!
//! As long as the errors are small, they add up like the sides of a right-angled triangle: the squares of the parts
//! together are the square of the whole. How far that is from true is in the budget as [`left_over`](Budget::left_over).

use std::fmt;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU32, AtomicUsize, Ordering};
use std::{env, fs, process, thread};

use strapdown::uom::si::f64::Length;
use strapdown::uom::si::length::meter;
use strapdown_cli::table::table;

use crate::config::{
    ConfigError, FlightConfig, FlightSource, SailConfig, SailSource, SensorsConfig, from_toml, looks_like_sail, text_of,
};
use crate::fly::{ErrorSource, FlightError, FlightSummary, Sources, boat, run_with};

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
    #[error("an error budget needs a simulated flight or boat trip, not a recording or hardware source")]
    NotSimulated,
    /// The budget needs a simulation on the Earth.
    #[error("[navigation]: an error budget needs a geodetic simulation")]
    LocalFrame,
    /// A ground station commands the vehicle, so no two flights are the same.
    #[error("a budget needs a flight that is the same each time: take `[mavlink]` out, and name a mission or legs")]
    GroundStation,
    /// Not even the flight with all errors can be flown.
    #[error(transparent)]
    Unusable(FlightError),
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
}

/// A config file that an error budget can run on: a flight or a boat trip.
#[derive(Clone, Debug, PartialEq)]
pub enum BudgetConfig {
    /// A multirotor or fixed-wing flight.
    Flight(FlightConfig),
    /// A boat trip on simulated water.
    Sail(SailConfig),
}

impl BudgetConfig {
    /// Reads a flight or sail config file at `path`.
    ///
    /// # Errors
    ///
    /// Returns [`BudgetError::Config`] for an unreadable or invalid config, or [`BudgetError::NotSimulated`] for a recording or hardware source.
    pub fn read(path: &Path) -> Result<Self, BudgetError> {
        let text = text_of(path)?;
        let file: toml::Table = from_toml(path, &text)?;
        let kind = file
            .get("source")
            .and_then(|source| source.get("kind"))
            .and_then(toml::Value::as_str);
        if matches!(kind, Some("recording" | "hardware")) {
            return Err(BudgetError::NotSimulated);
        }
        if looks_like_sail(&file) {
            Ok(Self::Sail(SailConfig::read(path)?))
        } else {
            Ok(Self::Flight(FlightConfig::read(path)?))
        }
    }

    /// The separate mission file, if the vehicle uses one.
    pub fn mission_file(&self) -> Option<&Path> {
        match self {
            Self::Flight(config) => config.mission.as_ref().map(|mission| mission.file.as_path()),
            Self::Sail(config) => config.mission.as_ref().map(|mission| mission.file.as_path()),
        }
    }

    /// The separate route file, if the vehicle plans from one.
    pub fn route_file(&self) -> Option<&Path> {
        match self {
            Self::Flight(config) => match &config.route {
                Some(crate::config::RoutePlanConfig::File(path)) => Some(path),
                _ => None,
            },
            Self::Sail(_) => None,
        }
    }

    /// Runs the error budget for this config with `runs` seeds.
    ///
    /// # Errors
    ///
    /// Returns a [`BudgetError`] if there are no runs, if a ground station is to command the vehicle, if a run cannot
    /// finish, or if one is over before its GNSS outage begins.
    pub fn run(&self, runs: u32) -> Result<Budget, BudgetError> {
        match self {
            Self::Flight(config) => run(config, runs),
            Self::Sail(config) => run_sail(config, runs),
        }
    }
}

/// Which source of errors costs a flight or boat trip how much. Its `Display` is what `brant doctor budget` prints.
#[derive(Clone, Debug, PartialEq)]
pub struct Budget {
    /// The seed of the first run. The next one has the next.
    pub first_seed: u64,
    /// How many flights there were with each set of errors.
    pub runs: u32,
    /// What was measured in each flight.
    pub measure: Measure,
    /// The error with all sources, as the RMS over the runs.
    pub whole: Length,
    /// The error with none of them. It is from the flight itself, such as the steps in which the estimator calculates.
    pub without_any: Length,
    /// What each source costs, the most expensive first. A sensor that isn't on board isn't here.
    pub parts: Vec<Part>,
}

/// Which error of a flight a budget is about.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Measure {
    /// The largest error of the position while there was no GNSS.
    LargestInOutage,
    /// The RMS of the error of the position over the flight, for one that has GNSS all the time.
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

    /// This error of a flight, or `None` if the flight was over before its outage.
    fn error_of(self, summary: &FlightSummary) -> Option<Length> {
        match self {
            Self::LargestInOutage => summary.outage.map(|outage| outage.position_error),
            Self::OverFlight => Some(summary.position_error.size.rms),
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

    fn share_of(&self, square_meters: f64) -> f64 {
        square_meters / square(self.whole)
    }
}

impl fmt::Display for Budget {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let measure = match self.measure {
            Measure::LargestInOutage => "The largest error of the position without GNSS",
            Measure::OverFlight => "The error of the position over the flight",
        };
        let last_seed = self.first_seed.saturating_add(u64::from(self.runs).saturating_sub(1));
        writeln!(
            f,
            "{measure} is {:.2} m, the RMS of the flights with seeds {} to {last_seed}.\n",
            self.whole.get::<meter>(),
            self.first_seed
        )?;
        let percent = |share: f64| format!("{:.0}", 100.0 * share);
        let mut rows: Vec<_> = self
            .parts
            .iter()
            .map(|part| {
                [
                    part.source.name().to_owned(),
                    format!("{:.2}", part.alone.get::<meter>()),
                    percent(self.share(part)),
                    format!("{:.2}", self.whole_with(part, 0.5).get::<meter>()),
                ]
            })
            .collect();
        rows.push([
            "none of these".to_owned(),
            format!("{:.2}", self.without_any.get::<meter>()),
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
    );
    let measure = Measure::for_outage(gnss_outage.is_some());
    compute(first_seed, runs, measure, sources, |sources, next_seed, folder| {
        let mut copy = config.clone();
        if let FlightSource::Simulator { seed, .. } = &mut copy.source {
            *seed = next_seed;
        }
        folder.clone_into(&mut copy.output.folder);
        // Its pictures take time, and nothing here looks at them.
        if let Some(sensors) = &mut copy.sensors {
            sensors.camera = None;
        }
        run_with(&copy, sources, orders.clone())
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
    let sources = sources_of(&config.sensors_on_board(), true);
    let measure = Measure::for_outage(gnss_outage.is_some());
    compute(first_seed, runs, measure, sources, |sources, next_seed, folder| {
        let mut copy = config.clone();
        if let SailSource::Simulator { seed, .. } = &mut copy.source {
            *seed = next_seed;
        }
        folder.clone_into(&mut copy.output.folder);
        boat::run_with(&copy, sources, orders.clone())
    })
}

fn compute(
    first_seed: u64,
    runs: u32,
    measure: Measure,
    sources: Vec<ErrorSource>,
    simulate: impl Fn(Sources, u64, &Path) -> Result<FlightSummary, FlightError> + Sync,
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
fn sources_of(on_board: &SensorsConfig, starts_on_the_ground: bool) -> Vec<ErrorSource> {
    ErrorSource::ALL
        .into_iter()
        .filter(|source| match source {
            ErrorSource::Gnss => on_board.gnss.is_some(),
            ErrorSource::Baro => on_board.baro.is_some(),
            ErrorSource::Mag => on_board.mag.is_some(),
            ErrorSource::Start => !starts_on_the_ground,
            _ => true,
        })
        .collect()
}

/// The mean over the runs of the squared error with each of the `sets` of sources, in square metres.
fn mean_squares(
    first_seed: u64,
    sets: &[Sources],
    runs: u32,
    measure: Measure,
    simulate: &(impl Fn(Sources, u64, &Path) -> Result<FlightSummary, FlightError> + Sync),
) -> Result<Vec<f64>, BudgetError> {
    let flights: Vec<_> = sets
        .iter()
        .flat_map(|sources| (0..runs).map(|run| (*sources, first_seed.wrapping_add(u64::from(run)))))
        .collect();
    let squares = run_all(&flights, measure, simulate)?;
    let per_set = usize::try_from(runs).unwrap_or(usize::MAX);
    Ok(squares
        .chunks(per_set)
        .map(|squares| squares.iter().sum::<f64>() / f64::from(runs))
        .collect())
}

/// Runs all `flights` on all cores. The squared errors are in the order of the runs. If some fail, the error is that of
/// the first of them.
fn run_all(
    flights: &[(Sources, u64)],
    measure: Measure,
    simulate: &(impl Fn(Sources, u64, &Path) -> Result<FlightSummary, FlightError> + Sync),
) -> Result<Vec<f64>, BudgetError> {
    let next = AtomicUsize::new(0);
    let work = || {
        let mut done = Vec::new();
        loop {
            let index = next.fetch_add(1, Ordering::Relaxed);
            let Some((sources, seed)) = flights.get(index) else {
                return done;
            };
            let flown = squared_error(*sources, *seed, measure, simulate);
            if flown.is_err() {
                // The runs before this one are under way already, and no later one matters.
                next.store(flights.len(), Ordering::Relaxed);
            }
            done.push((index, flown));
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
    done.into_iter().map(|(_, flown)| flown).collect()
}

/// The square of the error of one run, in square metres.
fn squared_error(
    sources: Sources,
    seed: u64,
    measure: Measure,
    simulate: &(impl Fn(Sources, u64, &Path) -> Result<FlightSummary, FlightError> + Sync),
) -> Result<f64, BudgetError> {
    let folder = OwnFolder::new();
    let which = || match sources {
        Sources::All => "all errors".to_owned(),
        Sources::Only(source) => format!("only the errors of one source ({})", source.name()),
        Sources::None => "no errors".to_owned(),
    };
    let summary = simulate(sources, seed, &folder.0).map_err(|cause| BudgetError::Flight {
        which: which(),
        seed,
        cause,
    })?;
    measure
        .error_of(&summary)
        .map(square)
        .ok_or_else(|| BudgetError::OutageNotReached { which: which(), seed })
}

/// A folder for the results of one flight, which nobody looks at. It goes away with this.
struct OwnFolder(PathBuf);

impl OwnFolder {
    fn new() -> Self {
        static COUNT: AtomicU32 = AtomicU32::new(0);
        let number = COUNT.fetch_add(1, Ordering::Relaxed);
        Self(env::temp_dir().join(format!("brant-budget-{}-{number}", process::id())))
    }
}

impl Drop for OwnFolder {
    fn drop(&mut self) {
        // What can't be removed is in the folder for temporary files.
        fs::remove_dir_all(&self.0).ok();
    }
}

fn square(length: Length) -> f64 {
    length.get::<meter>() * length.get::<meter>()
}

/// Nothing is less than zero, but for the chance in a few runs.
fn root(square_meters: f64) -> Length {
    Length::new::<meter>(square_meters.max(0.0).sqrt())
}
