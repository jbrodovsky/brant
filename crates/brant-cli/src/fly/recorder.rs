//! What a flight leaves behind: its log and its two plots.

use std::fs::{self, File};
use std::io::Write as _;
use std::path::PathBuf;

use brant_flight::{NavigationFrame, PathSetpoint};
use brant_msgs::message::{OutsideStatus, Status};
use strapdown::uom::si::f64::{Angle, Length, Velocity};
use strapdown::uom::si::{angle, length, velocity};
use strapdown::{
    Ecef, MeasurementReport, Micros, NavSolution, Position, SensorEvent, SensorSample, StartState, TangentPlane, Vec3,
};
use strapdown_physics::VehicleId;

use super::error::{FlightError, Section};
use super::flight_record::{ActuatorSettings, FlightRecord};
use super::legs::PlannedLeg;
use super::mission_total::Medium;
use crate::config::Output;
use crate::imu_noise::ImuNoiseRecord;
use crate::scene::SceneRecord;
use strapdown_cli::files::{FileError, Unfinished, io_error};
use strapdown_cli::log::{FlightTruth, LogError, LogItem, LogWriter, SolutionInterval};
use strapdown_cli::plot::{GroundTrack, TimePlot};

/// The least time between two points of a line in the plots. A multirotor flies 1 m in it, and an aircraft 5 m.
const PLOT_SPACING: Micros = Micros(200_000);

/// The path goes on elsewhere if its closest point is this much further away after one step, in metres.
const JUMP: f64 = 5.0;

// The lines from above, and those of the panel for the height. The last one is on top. The airspeed has only the first,
// so that the truth has the same colour everywhere.
const TRUTH: usize = 0;
const PATH: usize = 1;
const ESTIMATE: usize = 2;

/// The names of the lines under the estimator's.
pub(super) const OTHER_LINES: [&str; 2] = ["truth", "path"];

// The panels of the plot over time: of a flight, and of a trip on the water.
const HEIGHT: usize = 0;
const AIRSPEED: usize = 1;
const SPEED: usize = 0;
const HEADING: usize = 1;

/// The names of the log, of a log that is kept after a bad end, and of the plot over time.
pub(crate) const fn file_names(medium: Medium) -> [&'static str; 3] {
    match medium {
        Medium::Air => ["flight.mcap", "failed-flight.mcap", "height-airspeed.svg"],
        Medium::Water => ["sail.mcap", "failed-sail.mcap", "speed-heading.svg"],
    }
}

/// The names of all files of a flight or a trip that ends well or badly.
pub(crate) const fn outputs(medium: Medium) -> [&'static str; 4] {
    let [log, failed_log, plot] = file_names(medium);
    [log, failed_log, plot, "track.svg"]
}

/// What is true after one step of the autopilot, and what the autopilot made of it.
#[derive(Clone, Copy, Debug)]
pub(super) struct Moment {
    pub(super) truth: FlightTruth,
    /// The true height above the ellipsoid, or in a local frame, above its origin.
    pub(super) height: Length,
    pub(super) solution: NavSolution,
    pub(super) actuators: ActuatorSettings,
    /// Which leg the vehicle is on, counted from 1.
    pub(super) leg: usize,
    pub(super) setpoint: Option<PathSetpoint>,
    /// Where the vehicle has its position from.
    pub(super) sources: OutsideStatus,
    /// In a mission, what the vehicle is doing.
    pub(super) status: Option<Status>,
    /// In a mission, the point below or above the closest one of the path. The legs of other flights are drawn whole when
    /// they begin.
    pub(super) on_the_path: Option<Vec3<Ecef, Position>>,
}

/// The only vehicle of a flight.
const VEHICLE: VehicleId = VehicleId(0);

/// Collects the log and the plots of a flight, in files with temporary names.
///
/// The log holds the events that the estimator was given, in their order, so a replay of it gives the same solutions and
/// reports, bit for bit. **That holds only as long as the estimator was given nothing else.** The autopilot tells it of
/// a hole in the IMU data as a gap, which the log doesn't have. The simulator loses no sample, and a flight ends with
/// an error if the autopilot says that one was missing. An [extension](crate::extension) can also give the autopilot an order
/// of its sources of positions. From then on, the log has fixes that the estimator never got, and a record that says so.
pub(super) struct Recorder {
    log: LogWriter,
    // The open files come before the unfinished ones, so that they are closed before those are removed.
    plot_files: [File; 2],
    unfinished_log: Unfinished,
    unfinished_plots: [Unfinished; 2],
    /// Where the log goes if the flight ends badly.
    failed_log: PathBuf,
    track: GroundTrack,
    over_time: TimePlot,
    medium: Medium,
    frame: NavigationFrame,
    /// The last heading of each line, so that it goes on beyond a half turn.
    headings: [Option<f64>; 3],
    /// What the log calls the estimator.
    name: String,
    solution_interval: SolutionInterval,
    last_moment: Option<Moment>,
    /// What the log said last that the vehicle was doing.
    last_status: Option<Status>,
    /// Where the path was last closest to the vehicle.
    last_on_the_path: Option<Vec3<Ecef, Position>>,
}

impl Recorder {
    /// Makes the files in the folder of `output`, and the folder if there is none. `name` is what the output calls the
    /// estimator, and `medium` says what is plotted over time. All positions are in this `frame`.
    pub(super) fn create(
        output: &Output,
        name: &str,
        medium: Medium,
        frame: NavigationFrame,
    ) -> Result<Self, FlightError> {
        let solution_interval = output
            .solution_interval()
            .ok_or_else(|| Section::new("[output]").refuse("solution_interval_s: it must be zero or more seconds"))?;
        let folder = &output.folder;
        fs::create_dir_all(folder).map_err(io_error(folder))?;
        let [log_name, failed_name, plot_name] = file_names(medium);
        let failed_log = folder.join(failed_name);
        if failed_log.is_dir() {
            return Err(FileError::NotAFile { path: failed_log }.into());
        }
        let (unfinished_log, log_file) = Unfinished::create(&folder.join(log_name))?;
        let (track, track_file) = Unfinished::create(&folder.join("track.svg"))?;
        let (over_time, over_time_file) = Unfinished::create(&folder.join(plot_name))?;
        let [truth, legs] = OTHER_LINES;
        let names = [truth, legs, name];
        let track_plot = GroundTrack::new(names.into_iter(), PLOT_SPACING);
        let (log, track_plot, heights) = match frame {
            NavigationFrame::Geodetic => (
                LogWriter::start(unfinished_log.path(), log_file)?,
                track_plot,
                "Height above the ellipsoid (m)",
            ),
            NavigationFrame::Local => (
                LogWriter::start_local(unfinished_log.path(), log_file)?,
                track_plot.on_local_plane(),
                "Height above the origin (m)",
            ),
        };
        Ok(Self {
            log,
            plot_files: [track_file, over_time_file],
            unfinished_log,
            unfinished_plots: [track, over_time],
            failed_log,
            track: track_plot,
            medium,
            frame,
            over_time: match medium {
                Medium::Air => TimePlot::new("Height and airspeed")
                    .with_panel(heights, &names, PLOT_SPACING)
                    .with_panel("Airspeed (m/s)", &[truth], PLOT_SPACING),
                Medium::Water => TimePlot::new("Speed and heading")
                    .with_panel("Speed over the ground (m/s)", &names, PLOT_SPACING)
                    .with_panel("Heading from north (degrees)", &names, PLOT_SPACING),
            },
            headings: [None; 3],
            name: name.to_owned(),
            solution_interval: SolutionInterval::new(solution_interval),
            last_moment: None,
            last_status: None,
            last_on_the_path: None,
        })
    }

    /// Records the `start` of the estimator, the true one, and the way that the legs take from there.
    pub(super) fn start(
        &mut self,
        start: &StartState,
        truth: &Vec3<Ecef, Position>,
        legs: &[PlannedLeg],
    ) -> Result<(), LogError> {
        self.track.start_run(truth);
        for leg in legs {
            self.track.add_line(PATH, &leg.outline);
        }
        self.log.write(VEHICLE, &LogItem::Start(*start))
    }

    /// Records the noise of the IMUs that the estimator was told.
    pub(super) fn add_noise(&mut self, noise: &ImuNoiseRecord) -> Result<(), LogError> {
        let item = noise.to_item().map_err(|cause| LogError::Encode {
            path: self.unfinished_log.path().to_owned(),
            channel: "/extra/imu_noise".to_owned(),
            cause,
        })?;
        self.log.write(VEHICLE, &item)
    }

    /// Records something to draw, whose places are on this `plane`.
    pub(super) fn add_scene(
        &mut self,
        time: Micros,
        plane: &TangentPlane,
        record: &SceneRecord,
    ) -> Result<(), LogError> {
        let item = record.to_item(time, plane.into()).map_err(|cause| LogError::Encode {
            path: self.unfinished_log.path().to_owned(),
            channel: format!("/extra/{}", record.name()),
            cause,
        })?;
        self.log.write(VEHICLE, &item)
    }

    /// Records what an extension wants in the log.
    pub(super) fn add_items(&mut self, items: &[LogItem]) -> Result<(), LogError> {
        items.iter().try_for_each(|item| self.log.write(VEHICLE, item))
    }

    /// Records what the estimator was given, and what it said to it.
    pub(super) fn add_events(&mut self, events: &[SensorEvent], reports: &[MeasurementReport]) -> Result<(), LogError> {
        for event in events {
            if let SensorSample::Gnss(fix) = &event.sample {
                self.track.add_fix(event.measured_at, &fix.position);
            }
            self.log.write(VEHICLE, &LogItem::Event(*event))?;
        }
        for report in reports {
            let (name, report) = (self.name.clone(), *report);
            self.log.write(VEHICLE, &LogItem::Report { name, report })?;
        }
        Ok(())
    }

    /// Records `moment` in the plots, and in the log if it is time for another solution, as in a replay. In between, the
    /// log gets only what the vehicle is doing, if that has changed: a failsafe can be over before the next solution.
    pub(super) fn add_moment(&mut self, moment: &Moment) -> Result<(), LogError> {
        self.plot(moment);
        self.last_moment = Some(*moment);
        if self.solution_interval.is_due(&moment.solution) {
            return self.write(moment);
        }
        match &moment.status {
            Some(status) if self.last_status.map(|last| last.commander) != Some(status.commander) => {
                self.write_status(status)
            }
            _ => Ok(()),
        }
    }

    /// Writes the last moment, if the log doesn't have it.
    fn write_last(&mut self) -> Result<(), LogError> {
        match self.last_moment {
            Some(moment) if self.solution_interval.lacks(&moment.solution) => self.write(&moment),
            _ => Ok(()),
        }
    }

    fn plot(&mut self, moment: &Moment) {
        let Moment { truth, solution, .. } = moment;
        let time = truth.time;
        self.track.add_solution(TRUTH, time, &truth.state.position);
        self.track.add_solution(ESTIMATE, time, &solution.position);
        if let Some(point) = &moment.on_the_path {
            // Within a leg, the closest point moves as fast as the vehicle. From one leg to the next, it can jump.
            let jump = Length::new::<length::meter>(JUMP);
            if self.last_on_the_path.is_some_and(|last| (*point - last).norm() > jump) {
                self.track.break_line(PATH);
            }
            self.track.add_solution(PATH, time, point);
            self.last_on_the_path = Some(*point);
        }

        match self.medium {
            Medium::Air => self.plot_height(moment),
            Medium::Water => self.plot_heading(moment),
        }
    }

    fn plot_height(&mut self, moment: &Moment) {
        let time = moment.truth.time;
        let meters = |height: Length| height.get::<length::meter>();
        if let Some(setpoint) = &moment.setpoint {
            self.over_time.add(HEIGHT, PATH, time, meters(setpoint.closest.height));
        }
        self.over_time.add(HEIGHT, TRUTH, time, meters(moment.height));
        if let Ok(height) = self.frame.height_of(&moment.solution.position) {
            self.over_time.add(HEIGHT, ESTIMATE, time, meters(height));
        }
        let airspeed = moment.truth.airspeed.get::<velocity::meter_per_second>();
        self.over_time.add(AIRSPEED, TRUTH, time, airspeed);
    }

    fn plot_heading(&mut self, moment: &Moment) {
        let (time, state, solution) = (moment.truth.time, &moment.truth.state, &moment.solution);
        let Ok(from_ned) = self.frame.ned_to_ecef(&state.position) else {
            return;
        };
        let to_ned = from_ned.inverse();
        for (line, velocity, attitude) in [
            (TRUTH, state.velocity, state.attitude),
            (ESTIMATE, solution.velocity, solution.attitude),
        ] {
            let level = (to_ned * velocity).get::<velocity::meter_per_second>().xy().norm();
            self.over_time.add(SPEED, line, time, level);
            self.add_heading(line, time, (to_ned * attitude).roll_pitch_heading().heading);
        }
        // Where it holds its place, there is no path: it should stand there, and may point anywhere.
        let asked = moment
            .setpoint
            .map_or_else(Velocity::default, |setpoint| setpoint.speed);
        let asked = asked.get::<velocity::meter_per_second>();
        self.over_time.add(SPEED, PATH, time, asked);
        if let Some(setpoint) = &moment.setpoint {
            self.add_heading(PATH, time, setpoint.course);
        } else if let Some(last) = self.headings[PATH] {
            self.over_time.add(HEADING, PATH, time, last);
        }
    }

    /// Adds a heading within half a turn of the last one of its line, or of the true one for the first.
    fn add_heading(&mut self, line: usize, time: Micros, heading: Angle) {
        let heading = heading.get::<angle::degree>();
        let last_of = |line: usize| self.headings.get(line).copied().flatten();
        let near = last_of(line).or_else(|| last_of(TRUTH)).unwrap_or(0.0);
        let heading = near + (heading - near + 180.0).rem_euclid(360.0) - 180.0;
        if let Some(last) = self.headings.get_mut(line) {
            *last = Some(heading);
        }
        self.over_time.add(HEADING, line, time, heading);
    }

    /// Writes `moment` to the log: the solution, and beside it the truth and all that the autopilot says.
    fn write(&mut self, moment: &Moment) -> Result<(), LogError> {
        let time = moment.truth.time;
        let (name, solution) = (self.name.clone(), moment.solution);
        self.log.write(VEHICLE, &LogItem::Solution { name, solution })?;
        self.log.write(VEHICLE, &LogItem::Truth(moment.truth))?;
        self.write_record(&FlightRecord::Actuators {
            time,
            settings: moment.actuators,
        })?;
        if let Some(setpoint) = moment.setpoint {
            let leg = moment.leg;
            self.write_record(&FlightRecord::Path { time, leg, setpoint })?;
        }
        self.write_record(&FlightRecord::Sources(moment.sources))?;
        match &moment.status {
            // The log has it already if it was a change, and this is the last moment of the flight.
            Some(status) if self.last_status != Some(*status) => self.write_status(status),
            _ => Ok(()),
        }
    }

    fn write_status(&mut self, status: &Status) -> Result<(), LogError> {
        self.last_status = Some(*status);
        self.write_record(&FlightRecord::Status(*status))
    }

    fn write_record(&mut self, record: &FlightRecord) -> Result<(), LogError> {
        let item = record.to_item().map_err(|cause| LogError::Encode {
            path: self.unfinished_log.path().to_owned(),
            channel: record.channel().to_owned(),
            cause,
        })?;
        self.log.write(VEHICLE, &item)
    }

    /// Writes the last moment and the plots, and gives all three files their names.
    pub(super) fn finish(mut self) -> Result<(), FlightError> {
        self.write_last()?;
        self.log.finish()?;
        let plots = [self.track.svg(), self.over_time.svg()];
        for ((plot, mut file), unfinished) in plots.iter().zip(self.plot_files).zip(&self.unfinished_plots) {
            file.write_all(plot.as_bytes()).map_err(io_error(unfinished.path()))?;
        }
        // None has the name of a folder, so the second and the third are as good as sure to follow the first.
        self.unfinished_log.put_in_place()?;
        for plot in self.unfinished_plots {
            plot.put_in_place()?;
        }
        Ok(())
    }

    /// Writes the last moment, and keeps the log under a name that says that the flight failed. Files of older flights that
    /// came to their end stay as they are. Returns where the log is.
    pub(super) fn keep_failed_log(mut self) -> Result<PathBuf, FlightError> {
        // The log may refuse it, and that is why the flight ended.
        self.write_last().ok();
        self.log.finish()?;
        self.unfinished_log.put_at(&self.failed_log)?;
        Ok(self.failed_log)
    }
}

#[cfg(test)]
mod tests {
    use brant_flight::{FixedWingActuators, PathPoint};
    use brant_msgs::message::{Armed, CommanderStatus, Doubts, Failures, Manoeuvre, Mode, Stage};
    use strapdown::uom::si::angular_velocity;
    use strapdown::uom::si::f64::AngularVelocity;
    use strapdown::{Covariance, FixVelocity, GnssFix, RollPitchHeading, Rot, StartBiases};

    use super::super::legs;
    use super::super::made_up::{moment, plane, scratch};
    use super::super::world::start_sigmas;
    use super::*;
    use crate::config::LegConfig;
    use strapdown_cli::log::LogReader;

    fn meters(number: f64) -> Length {
        Length::new::<length::meter>(number)
    }

    /// A place in metres to the north and to the east of the start, and above it.
    fn place(north: f64, east: f64, above: f64) -> Vec3<Ecef, Position> {
        plane().to_ecef(&Vec3::north_east_down::<length::meter>(north, east, -above))
    }

    fn start_state() -> StartState {
        StartState {
            time: Micros(0),
            position: place(1.0, 2.0, 3.0),
            velocity: Vec3::zeros(),
            attitude: moment(0).truth.state.attitude,
            sigmas: start_sigmas(),
            biases: StartBiases::default(),
        }
    }

    /// `number` seconds into a flight to the north that climbs and gets slower over the ground, but faster through the
    /// air. The estimate is 200 m further east, and sinks. The leg stays at one height.
    fn distinct_moment(number: u32) -> Moment {
        let seconds = f64::from(number);
        let radians = Angle::new::<angle::radian>;
        let speed = Velocity::new::<velocity::meter_per_second>;
        let mut moment = moment(number.into());
        moment.truth.state.position = place(10.0 * seconds, 0.0, 10.0 * seconds);
        let ground_speed = 30.0 - seconds;
        moment.truth.state.velocity =
            plane().axes() * Vec3::north_east_down::<velocity::meter_per_second>(ground_speed, 0.0, 0.0);
        moment.truth.airspeed = speed(20.0 + seconds);
        moment.height = meters(250.0 + 10.0 * seconds);
        moment.solution.position = place(10.0 * seconds, 200.0, -10.0 * seconds);
        moment.actuators = ActuatorSettings::FixedWing(FixedWingActuators {
            elevator: radians(0.1 + seconds),
            aileron: radians(0.2 + seconds),
            rudder: radians(0.3 + seconds),
            throttle: 0.4 + seconds,
        });
        moment.leg = 3;
        moment.setpoint = Some(PathSetpoint {
            closest: PathPoint {
                north: meters(10.0 * seconds),
                east: meters(100.0),
                height: meters(250.0),
            },
            cross_track: meters(-100.0),
            remaining: Some(meters(50.0 - 10.0 * seconds)),
            leg_course: radians(0.01),
            course: radians(0.02),
            course_rate: AngularVelocity::new::<angular_velocity::radian_per_second>(0.03),
            speed: speed(25.5),
            climb_rate: speed(0.5),
        });
        moment
    }

    /// The pixels of the line at `index` of a plot, to the right and down.
    fn line(svg: &str, index: usize) -> Vec<(f64, f64)> {
        let path = svg.split("<path d=\"").skip(1).nth(index).unwrap();
        let points = path.split('"').next().unwrap().split(' ');
        let pixels = |point: &str| {
            let (right, down) = point.trim_start_matches('M').split_once(',').unwrap();
            (right.parse().unwrap(), down.parse().unwrap())
        };
        points.map(pixels).collect()
    }

    /// The path to the north is followed by one that begins 100 m to the east.
    #[test]
    fn the_paths_of_a_mission_are_lines_of_their_own() {
        let folder = scratch("mission_paths");
        let mut recorder = Recorder::create(
            &Output::new(folder.clone()),
            "ekf",
            Medium::Air,
            NavigationFrame::Geodetic,
        )
        .unwrap();
        recorder.start(&start_state(), &place(0.0, 0.0, 0.0), &[]).unwrap();
        for number in 0..7_u32 {
            let mut moment = distinct_moment(number);
            let east = if number < 3 { 0.0 } else { 100.0 };
            // Between two paths, a vehicle can follow none for a moment.
            moment.on_the_path = (number != 3).then(|| place(f64::from(number), east, 0.0));
            recorder.add_moment(&moment).unwrap();
        }
        recorder.finish().unwrap();
        let svg = fs::read_to_string(folder.join("track.svg")).unwrap();
        let legs = svg.split("<path d=\"").nth(2).unwrap().split('"').next().unwrap();
        // Each line begins with an `M`.
        assert_eq!(legs.matches('M').count(), 2, "{legs}");
        assert_eq!(legs.split(' ').count(), 6, "{legs}");
        fs::remove_dir_all(&folder).unwrap();
    }

    /// What a vehicle in this `mode` says after `seconds`.
    fn said(seconds: u32, mode: Mode) -> Status {
        Status {
            time_us: distinct_moment(seconds).truth.time.0,
            commander: CommanderStatus::Armed(Armed {
                stage: Stage {
                    mode,
                    item: 1,
                    manoeuvre: Manoeuvre::Line,
                },
                held: None,
                failsafe: None,
                is_on_the_ground: false,
                is_committed: false,
                doubts: Doubts::default(),
                refused_leg: None,
                failures: Failures::default(),
            }),
        }
    }

    /// What the log says that a vehicle was doing that was in each of these `modes` for a second. The solutions are 4 s
    /// apart.
    fn logged_statuses(name: &str, modes: &[Mode]) -> Vec<Status> {
        let folder = scratch(name);
        let output = Output {
            solution_interval_s: 4.0,
            ..Output::new(folder.clone())
        };
        let mut recorder = Recorder::create(&output, "ekf", Medium::Air, NavigationFrame::Geodetic).unwrap();
        recorder.start(&start_state(), &place(0.0, 0.0, 0.0), &[]).unwrap();
        for (seconds, mode) in (0..).zip(modes) {
            let mut moment = distinct_moment(seconds);
            moment.status = Some(said(seconds, *mode));
            recorder.add_moment(&moment).unwrap();
        }
        recorder.finish().unwrap();
        let log = LogReader::open(&folder.join("flight.mcap")).unwrap();
        let logged = log
            .filter_map(|record| match FlightRecord::from_item(&record.unwrap().item).unwrap() {
                Some(FlightRecord::Status(status)) => Some(status),
                _ => None,
            })
            .collect();
        fs::remove_dir_all(&folder).unwrap();
        logged
    }

    /// The vehicle holds for one second between two solutions.
    #[test]
    fn a_short_change_of_mode_is_logged_between_two_solutions() {
        let modes = [Mode::Mission, Mode::Mission, Mode::Hold, Mode::Mission, Mode::Mission];
        let expected = [
            (0, Mode::Mission),
            (2, Mode::Hold),
            (3, Mode::Mission),
            (4, Mode::Mission),
        ];
        let expected = expected.map(|(seconds, mode)| said(seconds, mode));
        assert_eq!(logged_statuses("short_change", &modes), expected);
    }

    /// The solutions are 4 s apart. The flight ends after 2 s, just when the vehicle changes its mode.
    #[test]
    fn a_change_of_mode_at_the_end_is_logged_once() {
        let modes = [Mode::Mission, Mode::Mission, Mode::Hold];
        let expected = [said(0, Mode::Mission), said(2, Mode::Hold)];
        assert_eq!(logged_statuses("change_at_the_end", &modes), expected);
    }

    /// The boat turns to the right from north over a whole turn. Its path ends after 2 s.
    #[test]
    fn a_trip_has_its_speed_and_heading_drawn() {
        let folder = scratch("trip");
        let mut recorder = Recorder::create(
            &Output::new(folder.clone()),
            "ekf",
            Medium::Water,
            NavigationFrame::Geodetic,
        )
        .unwrap();
        recorder.start(&start_state(), &place(0.0, 0.0, 0.0), &[]).unwrap();
        for number in 0..=5_u32 {
            let mut moment = distinct_moment(number);
            let heading = Angle::new::<angle::degree>(80.0 * f64::from(number));
            let level = Rot::from_roll_pitch_heading(RollPitchHeading {
                roll: Angle::default(),
                pitch: Angle::default(),
                heading,
            });
            moment.truth.state.attitude = plane().axes() * level;
            moment.setpoint = moment.setpoint.filter(|_| number <= 2);
            recorder.add_moment(&moment).unwrap();
        }
        recorder.finish().unwrap();
        for name in ["sail.mcap", "track.svg"] {
            assert!(folder.join(name).exists(), "{name}");
        }
        let svg = fs::read_to_string(folder.join("speed-heading.svg")).unwrap();
        // Of each panel: the truth, the path and the estimate. Upwards is less in an SVG.
        let [speed, asked, _, heading, course] = [0, 1, 2, 3, 4].map(|index| line(&svg, index));
        assert!(speed[5].1 > speed[0].1 + 10.0, "it gets slower: {speed:?}");
        assert!(asked[3].1 > asked[2].1 + 100.0, "it should stand: {asked:?}");
        assert!(heading.windows(2).all(|two| two[1].1 < two[0].1), "{heading:?}");
        assert!((course[5].1 - course[2].1).abs() < 0.5, "{course:?}");
        fs::remove_dir_all(&folder).unwrap();
    }

    /// Records a flight of 5 s in which everything that could be taken for something else is different from it.
    #[test]
    fn everything_is_logged_and_drawn_as_what_it_is() {
        let folder = scratch("recorder");
        let output = Output {
            solution_interval_s: 2.0,
            ..Output::new(folder.clone())
        };
        let start = start_state();
        let fix = SensorEvent {
            measured_at: Micros(1_002_000),
            available_at: Micros(1_002_000),
            sample: SensorSample::Gnss(GnssFix {
                position: place(10.0, 300.0, 0.0),
                position_covariance: Covariance::from_standard_deviations::<length::meter>([1.0; 3]),
                has_height: true,
                velocity: FixVelocity::None,
            }),
        };
        let leg = LegConfig::Line {
            north_m: 50.0,
            east_m: 100.0,
            height_m: 250.0,
            speed_m_s: 25.0,
        };
        let begin = PathPoint {
            north: meters(0.0),
            east: meters(100.0),
            height: meters(250.0),
        };

        let mut recorder = Recorder::create(&output, "mine", Medium::Air, NavigationFrame::Geodetic).unwrap();
        let legs = legs::plan(&[leg], begin).unwrap();
        recorder.start(&start, &place(0.0, 0.0, 0.0), &legs).unwrap();
        recorder.add_events(&[fix], &[]).unwrap();
        for number in 0..=5 {
            recorder.add_moment(&distinct_moment(number)).unwrap();
        }
        recorder.finish().unwrap();

        // The solutions are 2 s apart, and the last one is always there.
        let mut expected = vec![LogItem::Start(start), LogItem::Event(fix)];
        for moment in [0, 2, 4, 5].map(distinct_moment) {
            let (time, setpoint) = (moment.truth.time, moment.setpoint.unwrap());
            expected.extend([
                LogItem::Solution {
                    name: "mine".to_owned(),
                    solution: moment.solution,
                },
                LogItem::Truth(moment.truth),
                FlightRecord::Actuators {
                    time,
                    settings: moment.actuators,
                }
                .to_item()
                .unwrap(),
                FlightRecord::Path { time, leg: 3, setpoint }.to_item().unwrap(),
                FlightRecord::Sources(moment.sources).to_item().unwrap(),
            ]);
        }
        let log = LogReader::open(&folder.join("flight.mcap")).unwrap();
        let items = log.map(|record| record.unwrap().item);
        assert_eq!(items.collect::<Vec<_>>(), expected);

        // From above, from west to east: the truth, the leg, the estimate and the fix, 100 m from each to the next.
        let track = fs::read_to_string(folder.join("track.svg")).unwrap();
        let [truth, leg, estimate] = [0, 1, 2].map(|index| line(&track, index));
        assert_eq!([truth.len(), leg.len(), estimate.len()], [6, 2, 6]);
        let fix = track.split("<circle cx=\"").nth(2).unwrap().split('"').next().unwrap();
        let hundred_meters = leg[0].0 - truth[0].0;
        assert!(hundred_meters > 100.0, "{track}");
        for (right, hundreds) in [
            (truth[5].0, 0.0),
            (leg[1].0, 1.0),
            (estimate[0].0, 2.0),
            (estimate[5].0, 2.0),
            (fix.parse().unwrap(), 3.0),
        ] {
            assert!((right - truth[0].0 - hundreds * hundred_meters).abs() < 0.5, "{track}");
        }

        // Over time: the true height rises, that of the leg stays and the estimated one sinks. The airspeed rises.
        let over_time = fs::read_to_string(folder.join("height-airspeed.svg")).unwrap();
        let rises = [0, 1, 2, 3].map(|index| {
            let line = line(&over_time, index);
            assert_eq!(line.len(), 6);
            // Downwards is more in an SVG.
            line[0].1 - line[5].1
        });
        let [truth, leg, estimate, airspeed] = rises;
        assert!(truth > 100.0 && leg.abs() < 0.5 && estimate < -100.0, "{rises:?}");
        assert!(airspeed > 100.0, "{rises:?}");

        // The names have the order of the lines.
        for (plot, names) in [
            (&track, vec!["GNSS fixes", "truth", "path", "mine"]),
            (&over_time, vec!["truth", "path", "mine", "truth"]),
        ] {
            let parts = plot.split("dy=\"4\">").skip(1);
            let written = parts.map(|part| part.split('<').next().unwrap());
            let written: Vec<_> = written.filter(|name| name.parse::<f64>().is_err()).collect();
            assert_eq!(written, names);
        }
        fs::remove_dir_all(&folder).unwrap();
    }
}
