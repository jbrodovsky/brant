//! What a drive leaves behind, but for the map: its log and its plot.

use std::fs::{self, File};
use std::io::Write as _;

use brant::world::MotionSensors;
use strapdown::uom::si::angle::radian;
use strapdown::uom::si::f64::{Acceleration, Angle, AngularVelocity, Length, MagneticFluxDensity, Velocity};
use strapdown::uom::si::length::meter;
use strapdown::uom::si::velocity::meter_per_second;
use strapdown::{
    MeasurementReport, Micros, NavSolution, SensorEvent, StartBiases, StartSigmas, StartState, TangentPlane, Vec3,
};
use strapdown_cli::files::{Unfinished, io_error};
use strapdown_cli::log::{FlightTruth, LogError, LogItem, LogWriter, SolutionInterval};
use strapdown_physics::{BodyState, VehicleId};

use super::{DriveError, ScanRecord};
use crate::config::Output;
use crate::scene::SceneRecord;

/// The only robot of a drive.
const ROBOT: VehicleId = VehicleId(0);
/// What the log calls the estimator that has only the wheels.
const WHEELS: &str = "wheels";
/// What it calls one that has other sensors for the motion.
const MOTION: &str = "motion";

/// What it calls the navigation of the autopilot, which has all of the sensors.
const AUTOPILOT: &str = "autopilot";

/// Collects the log, and writes it and the plot to files with temporary names.
///
/// The log says whether the rooms are nowhere on the Earth or at a place there. It has all that the robot was given, in its
/// order, so the same estimator and the same mapper make the same of it, bit for bit.
pub(super) struct Recorder {
    log: LogWriter,
    /// What the log calls the estimator.
    name: &'static str,
    // The open file comes before the unfinished ones, so that it is closed before those are removed.
    plot_file: File,
    unfinished_log: Unfinished,
    unfinished_plot: Unfinished,
    solution_interval: SolutionInterval,
    last: Option<(NavSolution, FlightTruth)>,
    autopilot_interval: SolutionInterval,
    last_of_autopilot: Option<NavSolution>,
}

impl Recorder {
    /// Makes the files in the folder of `output`, and the folder if there is none. The estimator has these `sensors`, is
    /// on this `plane`, and starts with this solution.
    pub(super) fn create(
        output: &Output,
        sensors: &MotionSensors,
        plane: &TangentPlane,
        start: &NavSolution,
    ) -> Result<Self, DriveError> {
        let solution_interval = output.solution_interval().ok_or(DriveError::Output(
            "solution_interval_s: it must be zero or more seconds",
        ))?;
        let folder = &output.folder;
        fs::create_dir_all(folder).map_err(io_error(folder))?;
        let (unfinished_log, log_file) = Unfinished::create(&folder.join("drive.mcap"))?;
        let (unfinished_plot, plot_file) = Unfinished::create(&folder.join("track.svg"))?;
        let mut log = if plane.is_local() {
            LogWriter::start_local(unfinished_log.path(), log_file)?
        } else {
            LogWriter::start(unfinished_log.path(), log_file)?
        };
        log.write(ROBOT, &LogItem::Start(start_state(start)))?;
        if !plane.is_local() {
            let item = map_frame_item(start.time, plane).map_err(|cause| LogError::Encode {
                path: unfinished_log.path().to_owned(),
                channel: "/extra/map_frame".to_owned(),
                cause,
            })?;
            log.write(ROBOT, &item)?;
        }
        Ok(Self {
            log,
            name: if *sensors == MotionSensors::wheels() {
                WHEELS
            } else {
                MOTION
            },
            plot_file,
            unfinished_log,
            unfinished_plot,
            solution_interval: SolutionInterval::new(solution_interval),
            last: None,
            autopilot_interval: SolutionInterval::new(solution_interval),
            last_of_autopilot: None,
        })
    }

    /// Records what a sensor measured, and what the estimator of the motion said to it.
    pub(super) fn add_event(&mut self, event: &SensorEvent, reports: &[MeasurementReport]) -> Result<(), LogError> {
        self.log.write(ROBOT, &LogItem::Event(*event))?;
        for report in reports {
            let (name, report) = (self.name.to_owned(), *report);
            self.log.write(ROBOT, &LogItem::Report { name, report })?;
        }
        Ok(())
    }

    /// Records where the robot is by these sensors alone, and beside it the true `state` at the time of that, if it is time for
    /// another solution.
    pub(super) fn add_solution(&mut self, solution: &NavSolution, state: &BodyState) -> Result<(), LogError> {
        let truth = FlightTruth {
            time: solution.time,
            state: *state,
            // There is no wind in a building.
            airspeed: state.velocity.norm(),
        };
        self.last = Some((*solution, truth));
        if self.solution_interval.is_due(solution) {
            self.write_solution(solution, &truth)?;
        }
        Ok(())
    }

    /// Records what the navigation of the autopilot said to its measurements, and where it has the robot if it is time for that. The
    /// truth is beside the other solutions.
    pub(super) fn add_autopilot(
        &mut self,
        solution: &NavSolution,
        reports: &[MeasurementReport],
    ) -> Result<(), LogError> {
        for report in reports {
            let (name, report) = (AUTOPILOT.to_owned(), *report);
            self.log.write(ROBOT, &LogItem::Report { name, report })?;
        }
        self.last_of_autopilot = Some(*solution);
        if self.autopilot_interval.is_due(solution) {
            self.write_autopilot(solution)?;
        }
        Ok(())
    }

    fn write_autopilot(&mut self, solution: &NavSolution) -> Result<(), LogError> {
        let (name, solution) = (AUTOPILOT.to_owned(), *solution);
        self.log.write(ROBOT, &LogItem::Solution { name, solution })
    }

    fn write_solution(&mut self, solution: &NavSolution, truth: &FlightTruth) -> Result<(), LogError> {
        let (name, solution) = (self.name.to_owned(), *solution);
        self.log.write(ROBOT, &LogItem::Solution { name, solution })?;
        self.log.write(ROBOT, &LogItem::Truth(*truth))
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
        self.log.write(ROBOT, &item)
    }

    /// Records what an extension wants in the log.
    pub(super) fn add_items(&mut self, items: &[LogItem]) -> Result<(), LogError> {
        items.iter().try_for_each(|item| self.log.write(ROBOT, item))
    }

    /// Records a scan, and where it puts the robot on its map.
    pub(super) fn add_scan(&mut self, scan: &ScanRecord) -> Result<(), LogError> {
        let item = scan.to_item().map_err(|cause| LogError::Encode {
            path: self.unfinished_log.path().to_owned(),
            channel: "/extra/scan".to_owned(),
            cause,
        })?;
        self.log.write(ROBOT, &item)
    }

    /// Writes the last solution and the `plot`, and gives both files their names.
    pub(super) fn finish(mut self, plot: &str) -> Result<(), DriveError> {
        if let Some((solution, truth)) = self.last.filter(|(last, _)| self.solution_interval.lacks(last)) {
            self.write_solution(&solution, &truth)?;
        }
        let last = self.last_of_autopilot;
        if let Some(solution) = last.filter(|last| self.autopilot_interval.lacks(last)) {
            self.write_autopilot(&solution)?;
        }
        self.log.finish()?;
        self.plot_file
            .write_all(plot.as_bytes())
            .map_err(io_error(self.unfinished_plot.path()))?;
        // Neither has the name of a folder, so the second is as good as sure to follow the first.
        self.unfinished_log.put_in_place()?;
        Ok(self.unfinished_plot.put_in_place()?)
    }
}

/// The frame of the floor plan on the Earth, so the viewer can project scans in its axes even near a pole.
fn map_frame_item(time: Micros, plane: &TangentPlane) -> Result<LogItem, serde_json::Error> {
    let origin = plane.to_ecef(&Vec3::zeros()).get::<meter>();
    let rotation = plane.axes();
    let axes = rotation.raw().quaternion();
    let value = serde_json::json!({
        "origin_ecef_m": [origin.x, origin.y, origin.z],
        "axes_map_to_ecef_wxyz": [axes.w, axes.i, axes.j, axes.k],
    });
    let fields = serde_json::from_value(value)?;
    Ok(LogItem::Extra {
        name: "map_frame".to_owned(),
        time,
        fields,
    })
}

/// The start of an estimator whose first solution is `start`. It takes what isn't on the floor for known.
fn start_state(start: &NavSolution) -> StartState {
    let [north, east, _] = start.position_covariance.standard_deviations::<meter>();
    let [speed_north, speed_east, _] = start.velocity_covariance.standard_deviations::<meter_per_second>();
    let [_, _, heading] = start.attitude_covariance.standard_deviations::<radian>();
    StartState {
        time: start.time,
        position: start.position,
        velocity: start.velocity,
        attitude: start.attitude,
        biases: StartBiases::default(),
        sigmas: StartSigmas {
            position: Length::new::<meter>(north.max(east)),
            velocity: Velocity::new::<meter_per_second>(speed_north.max(speed_east)),
            tilt: Angle::default(),
            heading: Angle::new::<radian>(heading),
            accel_bias: Acceleration::default(),
            gyro_bias: AngularVelocity::default(),
            baro_bias: Length::default(),
            mag_bias: MagneticFluxDensity::default(),
        },
    }
}
