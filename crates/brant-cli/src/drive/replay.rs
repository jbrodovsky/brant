//! Replays a recorded planar drive log (`drive.mcap`) through [`PlanarNavigator`] and [`Mapper`].
//!
//! Unlike 3D flight logs, a drive log carries lidar scans on `/extra/scan` alongside wheel or visual odometry (and
//! optionally an IMU). [`run`] reads every record of the log in order, feeds sensor events to a fresh planar navigator,
//! builds the occupancy grid from the scans, and writes:
//!
//! - `replay.mcap`: the start state, sensor events, truth (if present), updated solutions and reports, and updated scan
//!   poses.
//! - `map.yaml` and `map.pgm`: the occupancy grid built by the mapper.
//! - `track.svg`: the map from above with the replayed path (and truth if present).
//!
//! The entire input log is drained to EOF before outputs are put in place so that truncation or CRC errors at the end
//! of the log leave older outputs untouched.

use std::fmt::{self, Display, Formatter};
use std::fs::{self, File};
use std::io::Write as _;
use std::path::PathBuf;

use brant::map::{Mapper, MapperConfig, PoseHistory};
use brant::world::position;
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::angle::{self, radian};
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length::meter;
use strapdown::{
    Body, Ecef, Estimator, Geodetic, Micros, NavSolution, PlanarConfig, PlanarNavigator, PlanarPose, PlanarStart,
    Position, Rot, SensorSample, StartState, TangentPlane, Vec3,
};
use strapdown_cli::files::{Unfinished, io_error};
use strapdown_cli::log::{LogError, LogItem, LogReader, LogWriter, SolutionInterval};
use strapdown_cli::table::table;
use strapdown_physics::{ImuErrors, VehicleId};

use super::summary::ErrorTotal;
use super::{DriveError, HISTORY, ScanRecord, picture, sensors, tuning};
use crate::config::{DriveFile, DriveSource, MappingConfig, Output};
use crate::results::is_same_file;
use crate::size::Size;

/// What the replayed log calls its planar navigator.
const ESTIMATOR_NAME: &str = "planar";

/// What a drive replay reads, and where its results go.
#[derive(Debug, Clone)]
pub struct DriveReplayConfig {
    /// The recorded `.mcap` log to replay, such as `drive.mcap`.
    pub path: PathBuf,
    /// Optional IMU noise settings (from `[sensors]`), used when the log contains IMU events.
    pub imu: Option<ImuErrors>,
    /// How the map is made.
    pub mapping: MappingConfig,
    /// Where `replay.mcap`, `map.yaml`, `map.pgm`, and `track.svg` go.
    pub output: Output,
}

impl TryFrom<&DriveFile> for DriveReplayConfig {
    type Error = DriveError;

    /// Extracts the recording source, optional IMU settings, and output folder from `file`.
    fn try_from(file: &DriveFile) -> Result<Self, DriveError> {
        let DriveSource::Recording { path } = &file.source else {
            return Err(DriveError::NotRecording);
        };
        let imu = file.sensors.as_ref().map(sensors::imu).transpose()?.flatten();
        Ok(Self {
            path: path.clone(),
            imu,
            mapping: file.mapping.unwrap_or_default(),
            output: file.output.clone(),
        })
    }
}

/// How a replayed drive went: duration, scan count, and error against truth if the log contains truth.
///
/// Its [`Display`] is what `brant drive --replay` prints.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct DriveReplaySummary {
    /// Time of the last replayed event or scan.
    pub duration: Micros,
    /// Number of lidar scans mapped.
    pub scans: usize,
    /// Position error on the map at the end of each scan, if the input log had truth.
    pub position_error: Option<Size<Length>>,
    /// Heading error on the map at the end of each scan, if the input log had truth.
    pub heading_error: Option<Size<Angle>>,
}

impl Display for DriveReplaySummary {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        writeln!(
            f,
            "The replay ran {:.1} s ({} scans).",
            self.duration.as_seconds(),
            self.scans
        )?;
        if let (Some(position), Some(heading)) = (self.position_error, self.heading_error) {
            let row =
                |name: &str, [rms, largest]: [f64; 2]| [name.to_owned(), format!("{rms:.3}"), format!("{largest:.3}")];
            let rows = [
                row(
                    "position (m)",
                    [position.rms, position.largest].map(|error| error.get::<meter>()),
                ),
                row(
                    "heading (degrees)",
                    [heading.rms, heading.largest].map(|error| error.get::<angle::degree>()),
                ),
            ];
            writeln!(f)?;
            f.write_str(&table(["error on the map", "RMS", "largest"], &rows))?;
        }
        Ok(())
    }
}

/// Active navigator and mapper initialized from the log's start state.
struct ReplayState {
    plane: TangentPlane,
    motion: PlanarNavigator,
    history: PoseHistory,
    mapper: Mapper,
}

impl ReplayState {
    fn from_start(
        plane: TangentPlane,
        state: &StartState,
        imu: Option<ImuErrors>,
        mapper: MapperConfig,
    ) -> Result<Self, DriveError> {
        let pose = planar_pose(&plane, &state.position, &state.attitude);
        let start = PlanarStart {
            time: state.time,
            pose,
            position_sigma: state.sigmas.position,
            heading_sigma: state.sigmas.heading,
        };
        let config = PlanarConfig::new(plane);
        let config = imu.map_or(config, |imu| PlanarConfig {
            accel_noise: imu.accel_noise,
            gyro_noise: imu.gyro_noise,
            accel_bias_walk: imu.accel_bias_walk,
            gyro_bias_walk: imu.gyro_bias_walk,
            ..config
        });
        Ok(Self {
            plane,
            motion: PlanarNavigator::new(config, start)?,
            history: PoseHistory::new(HISTORY),
            mapper: Mapper::new(&pose, mapper)?,
        })
    }
}

/// Output files and writer for a planar drive replay.
struct ReplayWriter {
    log: LogWriter,
    plot_file: File,
    unfinished_log: Unfinished,
    unfinished_plot: Unfinished,
    solution_interval: SolutionInterval,
    last_solution: Option<(VehicleId, NavSolution)>,
}

impl ReplayWriter {
    fn create(output: &Output, interval: Micros, is_local: bool) -> Result<Self, DriveError> {
        let folder = &output.folder;
        fs::create_dir_all(folder).map_err(io_error(folder))?;
        let (unfinished_log, log_file) = Unfinished::create(&folder.join("replay.mcap"))?;
        let (unfinished_plot, plot_file) = Unfinished::create(&folder.join("track.svg"))?;
        let log = if is_local {
            LogWriter::start_local(unfinished_log.path(), log_file)?
        } else {
            LogWriter::start(unfinished_log.path(), log_file)?
        };
        Ok(Self {
            log,
            plot_file,
            unfinished_log,
            unfinished_plot,
            solution_interval: SolutionInterval::new(interval),
            last_solution: None,
        })
    }

    fn write_solution(&mut self, vehicle: VehicleId, solution: &NavSolution) -> Result<(), LogError> {
        self.last_solution = Some((vehicle, *solution));
        if self.solution_interval.is_due(solution) {
            self.log.write(
                vehicle,
                &LogItem::Solution {
                    name: ESTIMATOR_NAME.to_owned(),
                    solution: *solution,
                },
            )?;
        }
        Ok(())
    }

    fn write_scan(&mut self, vehicle: VehicleId, scan: &ScanRecord) -> Result<(), LogError> {
        let item = scan.to_item().map_err(|cause| LogError::Encode {
            path: self.unfinished_log.path().to_owned(),
            channel: "/extra/scan".to_owned(),
            cause,
        })?;
        self.log.write(vehicle, &item)
    }

    fn finish(
        mut self,
        plot: &str,
        map: &brant::map::OccupancyGrid,
        folder: &std::path::Path,
    ) -> Result<(), DriveError> {
        if let Some((vehicle, solution)) = self
            .last_solution
            .filter(|(_, last)| self.solution_interval.lacks(last))
        {
            self.log.write(
                vehicle,
                &LogItem::Solution {
                    name: ESTIMATOR_NAME.to_owned(),
                    solution,
                },
            )?;
        }
        self.log.finish()?;
        self.plot_file
            .write_all(plot.as_bytes())
            .map_err(io_error(self.unfinished_plot.path()))?;
        map.save(folder.join("map.yaml"))?;
        self.unfinished_log.put_in_place()?;
        Ok(self.unfinished_plot.put_in_place()?)
    }
}

/// The names of all files that the replay of a drive writes.
pub(crate) const OUTPUTS: [&str; 4] = ["replay.mcap", "track.svg", "map.yaml", "map.pgm"];

/// Replays the recorded drive log of `config`, writing `replay.mcap`, `map.yaml`, `map.pgm`, and `track.svg`.
///
/// # Errors
///
/// Returns a [`DriveError`] if the output interval is invalid, if an output would overwrite the input log, if the
/// log cannot be read or fails its integrity check, if the log has no start state or no lidar scans, or if an output
/// file cannot be written.
pub fn run(config: &DriveReplayConfig) -> Result<DriveReplaySummary, DriveError> {
    let interval = config.output.solution_interval().ok_or(DriveError::Output(
        "solution_interval_s: it must be zero or more seconds",
    ))?;
    for name in OUTPUTS {
        let output = config.output.folder.join(name);
        if is_same_file(&config.path, &output) {
            return Err(DriveError::SameFile(output));
        }
    }

    let reader = LogReader::open(&config.path)?;
    let is_local = reader.is_local();
    let mut writer = ReplayWriter::create(&config.output, interval, is_local)?;
    let mut state: Option<ReplayState> = None;
    let mut duration = Micros(0);
    let mut way = Vec::new();
    let mut scan_poses = Vec::new();
    let mut truths = Vec::new();

    for record in reader {
        let record = record?;
        let vehicle = record.vehicle;
        match record.item {
            LogItem::Start(start_state) => {
                let plane = if is_local {
                    TangentPlane::local()
                } else {
                    TangentPlane::new(Geodetic::from_ecef(&start_state.position)?)
                };
                let initialized =
                    ReplayState::from_start(plane, &start_state, config.imu, tuning::mapper(&config.mapping)?)?;
                way.push(position(&initialized.motion.pose()));
                writer.log.write(vehicle, &LogItem::Start(start_state))?;
                state = Some(initialized);
            }
            LogItem::Event(event) => {
                writer.log.write(vehicle, &LogItem::Event(event))?;
                if !matches!(event.sample, SensorSample::Odometry(_) | SensorSample::Imu(_)) {
                    continue;
                }
                let active = state.as_mut().ok_or_else(|| DriveError::NoStart(config.path.clone()))?;
                let mut reports = Vec::new();
                active.motion.handle(&event, &mut |report| reports.push(report))?;
                let solution = active.motion.solution();
                active.history.push(solution.time, active.motion.pose())?;
                duration = duration.max(solution.time);
                for report in reports {
                    writer.log.write(
                        vehicle,
                        &LogItem::Report {
                            name: ESTIMATOR_NAME.to_owned(),
                            report,
                        },
                    )?;
                }
                writer.write_solution(vehicle, &solution)?;
            }
            LogItem::Truth(truth) => {
                writer.log.write(vehicle, &LogItem::Truth(truth))?;
                if let Some(active) = &state {
                    truths.push((
                        truth.time,
                        planar_pose(&active.plane, &truth.state.position, &truth.state.attitude),
                    ));
                }
            }
            LogItem::Solution { .. } | LogItem::Report { .. } => {}
            item @ LogItem::Extra { .. } => {
                let scan = ScanRecord::from_item(&item).map_err(|cause| DriveError::ScanDecode {
                    path: config.path.clone(),
                    cause,
                })?;
                if let Some(scan) = scan {
                    let active = state.as_mut().ok_or_else(|| DriveError::NoStart(config.path.clone()))?;
                    let pose_at = |time| active.history.at(time).unwrap_or_default();
                    active.mapper.step(&scan.view(), pose_at)?;
                    let pose = active.mapper.pose();
                    let updated = ScanRecord::new(scan.time, &scan.view(), pose);
                    writer.write_scan(vehicle, &updated)?;
                    let ended_at = Micros(scan.started_at.0.saturating_add(scan.duration.0));
                    scan_poses.push((ended_at, pose));
                    way.push(position(&pose));
                    duration = duration.max(scan.time);
                }
            }
        }
    }

    let mut active = state.ok_or_else(|| DriveError::NoStart(config.path.clone()))?;
    if scan_poses.is_empty() {
        return Err(DriveError::NoScans(config.path.clone()));
    }

    let (position_error, heading_error) = score_against_truth(&scan_poses, &truths);
    let truth_way: Vec<Vector2<f64>> = truths.iter().map(|(_, pose)| position(pose)).collect();
    let map = active.mapper.map()?;
    let plot = picture::replay_svg(map, &way, &truth_way);
    writer.finish(&plot, map, &config.output.folder)?;

    Ok(DriveReplaySummary {
        duration,
        scans: scan_poses.len(),
        position_error,
        heading_error,
    })
}

/// Converts an ECEF position and body-to-ECEF attitude into a planar pose on `plane`.
fn planar_pose(plane: &TangentPlane, position: &Vec3<Ecef, Position>, attitude: &Rot<Body, Ecef>) -> PlanarPose {
    let local = plane.to_local(position).get::<meter>();
    let heading = (plane.axes().inverse() * *attitude).roll_pitch_heading().heading;
    PlanarPose {
        north: Length::new::<meter>(local.x),
        east: Length::new::<meter>(local.y),
        heading,
    }
}

/// Scores replayed scan poses against recorded truth, interpolating truth linearly between bracketing samples.
fn score_against_truth(
    scans: &[(Micros, PlanarPose)],
    truths: &[(Micros, PlanarPose)],
) -> (Option<Size<Length>>, Option<Size<Angle>>) {
    if truths.is_empty() {
        return (None, None);
    }
    let mut errors = ErrorTotal::default();
    let mut scored = false;
    for (time, pose) in scans {
        if let Some(truth) = truth_at(truths, *time) {
            errors.add(pose, &truth);
            scored = true;
        }
    }
    if scored {
        (Some(errors.position()), Some(errors.heading()))
    } else {
        (None, None)
    }
}

/// Linearly interpolates the planar truth pose at `time`, returning `None` if `time` is outside the truth span.
fn truth_at(truths: &[(Micros, PlanarPose)], time: Micros) -> Option<PlanarPose> {
    let first = truths.first()?;
    let last = truths.last()?;
    if time < first.0 || time > last.0 {
        return None;
    }
    let index = truths.partition_point(|(sample_time, _)| *sample_time < time);
    let &(after_time, after_pose) = truths.get(index)?;
    if after_time == time || index == 0 {
        return Some(after_pose);
    }
    let &(before_time, before_pose) = truths.get(index.saturating_sub(1))?;
    let span = after_time.0.saturating_sub(before_time.0);
    if span == 0 {
        return Some(after_pose);
    }
    let part = time.0.saturating_sub(before_time.0) as f64 / span as f64;
    let delta_heading = (after_pose.heading - before_pose.heading).get::<radian>();
    let wrapped = delta_heading.sin().atan2(delta_heading.cos());
    Some(PlanarPose {
        north: before_pose.north + (after_pose.north - before_pose.north) * part,
        east: before_pose.east + (after_pose.east - before_pose.east) * part,
        heading: before_pose.heading + Angle::new::<radian>(wrapped * part),
    })
}
