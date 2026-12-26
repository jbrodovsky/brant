//! What a flight leaves behind on the desktop: a log and a plot.

use std::cell::Cell;
use std::error::Error;
use std::fs;
use std::path::Path;
use std::rc::Rc;

use strapdown::{Micros, SensorSample, StartState};
use strapdown_cli::log::{FlightTruth, LogItem, LogWriter};
use strapdown_cli::plot::GroundTrack;
use strapdown_physics::VehicleId;
use vehicle::autopilot::MeasuredStart;
use vehicle::flight::{Moment, Summary, fly};
use vehicle::{autopilot, numbers};

const VEHICLE: VehicleId = VehicleId(0);
/// What the log and the plot call the navigation.
const NAME: &str = "navigation";
/// The least time between two solutions in the log, and between two points of the plot.
const SPACING: Micros = Micros(100_000);

/// Flies once with the numbers of the vehicle, and writes `flight.mcap` and `track.svg` to `folder`.
///
/// The log is one of `strapdown`, so its tools can read it, and `strapdown replay` can run it through other filters.
///
/// # Errors
///
/// Returns an error if the vehicle doesn't land, or if a file can't be written.
pub fn fly_and_record(seed: u64, folder: &Path) -> Result<Summary, Box<dyn Error>> {
    fs::create_dir_all(folder)?;
    let mut recorder = Recorder::create(&folder.join("flight.mcap"))?;
    let start = Rc::clone(&recorder.start);
    let make_navigation = |measured: &MeasuredStart| {
        start.set(Some(measured.state));
        autopilot::navigation(measured)
    };
    let mut recorded = Ok(());
    let flown = fly(seed, numbers::VELOCITY_TIME_S, make_navigation, |moment| {
        if recorded.is_ok() {
            recorded = recorder.add(moment);
        }
    });
    recorded?;
    // The log of a flight that failed is the one that is needed most.
    recorder.log.finish()?;
    fs::write(folder.join("track.svg"), recorder.track.svg())?;
    Ok(flown?)
}

struct Recorder {
    log: LogWriter,
    track: GroundTrack,
    /// Where the navigation started. It is made when the vehicle is armed, and the log begins with that.
    start: Rc<Cell<Option<StartState>>>,
    has_begun: bool,
    next_solution: Micros,
}

impl Recorder {
    fn create(log: &Path) -> Result<Self, Box<dyn Error>> {
        Ok(Self {
            log: LogWriter::create(log)?,
            track: GroundTrack::new(["truth", NAME].into_iter(), SPACING),
            start: Rc::default(),
            has_begun: false,
            next_solution: Micros(0),
        })
    }

    fn add(&mut self, moment: &Moment<'_>) -> Result<(), Box<dyn Error>> {
        let (Some(start), Some(solution)) = (self.start.get(), moment.solution) else {
            return Ok(());
        };
        if !self.has_begun {
            self.has_begun = true;
            self.track.start_run(&moment.truth.position);
            self.log.write(VEHICLE, &LogItem::Start(start))?;
        }
        for event in moment.events {
            if let SensorSample::Gnss(fix) = &event.sample {
                self.track.add_fix(event.measured_at, &fix.position);
            }
            self.log.write(VEHICLE, &LogItem::Event(*event))?;
        }
        self.track.add_solution(0, moment.time, &moment.truth.position);
        self.track.add_solution(1, moment.time, &solution.position);
        if moment.time >= self.next_solution {
            self.next_solution = Micros(moment.time.0 + SPACING.0);
            let name = NAME.to_owned();
            self.log.write(VEHICLE, &LogItem::Solution { name, solution })?;
            let truth = FlightTruth {
                time: moment.time,
                state: *moment.truth,
                airspeed: moment.airspeed,
            };
            self.log.write(VEHICLE, &LogItem::Truth(truth))?;
        }
        Ok(())
    }
}
