//! Drives in simulated rooms: a robot maps a building that it doesn't know, and then goes where it is told by that map.
//!
//! While it maps, somebody steers it along the `way` of the floor plan, as a person would with a joystick. After that,
//! nobody helps. Only its lidar and what shows how it moves, such as its
//! wheels, tell it where it is, all the time. [`run`] says how each drive ended, and
//! writes to the output folder:
//!
//! - `drive.mcap`, a [log](strapdown_cli::log) with everything that the robot was given: the readings of its wheels or
//!   what else shows how it moves, and the [scans](ScanRecord) of its lidar. Beside them, it has where the robot was by
//!   these alone, where it was on its map,
//!   and the truth.
//! - `track.svg`, a plot of the map with the way of the robot and its goals.
//! - `map.yaml` and `map.pgm`, the map, which other tools can read.
//!
//! The log and the plot have temporary names, such as `drive.mcap.partial`, until the drive is over. One that ends with an
//! error removes them, and leaves those of an older drive as they were.
//!
//! The same settings give the same files, bit for bit, on the same machine.

mod drive_record;
mod error;
mod picture;
mod recorder;
pub mod replay;
mod sensors;
mod summary;

use std::sync::Arc;

use brant_flight::{CollisionGuard, CollisionGuardConfig, ControlFault, Echo, RobotShape, SpeedTurn};
use brant_map::{Mapper, MapperConfig, PoseHistory, ScanPoints};
use brant_route::{Guide, GuideConfig, Layer, Progress, Rule, Speeds, Zone};
use brant_world::{FloorPlan, LidarConfig, LidarRobot, MotionSensors, Seen, position};
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::f64::{Length, Time, Velocity};
use strapdown::uom::si::length::meter;
use strapdown::uom::si::time::second;
use strapdown::uom::si::velocity::meter_per_second;
use strapdown::{Estimator, Micros, NavError, PlanarNavigator, PlanarPose, SensorEvent, SensorSample};
use strapdown_physics::Seed;

use crate::config::{DriveFile, DriveRouteConfig, DriveSource, Output, ZoneConfig};

pub use drive_record::ScanRecord;
pub use error::DriveError;
pub use replay::{DriveReplayConfig, DriveReplaySummary};
pub use summary::{DriveSummary, GoalSummary, GuardSummary};

use recorder::Recorder;
use summary::ErrorTotal;

/// How long the robot stands still at first, in steps of its simulation.
const STEPS_AT_REST: u32 = 20;
/// How long back it knows how it has moved. A turn of the lidar takes a tenth of a second.
const HISTORY: Micros = Micros(500_000);

/// What to drive through, and where to.
#[derive(Debug, Clone)]
pub struct DriveConfig {
    /// The building. It needs a [`way`](FloorPlan::way), along which the robot is steered while it maps.
    pub plan: FloorPlan,
    /// Where to go, one after the other: north and east in metres, on the floor plan.
    pub goals: Vec<Vector2<f64>>,
    /// Parts of the floor that are closed, or where the robot has to be slow. Whoever steers it while it maps doesn't look at
    /// them.
    pub zones: Vec<Zone>,
    /// Route planning preferences for driving on the map.
    pub route: DriveRouteConfig,
    /// What shows the robot how it moves.
    pub motion: MotionSensors,
    /// What lidar the robot has.
    pub lidar: LidarConfig,
    /// What sets the errors of the sensors.
    pub seed: u64,
    /// Where the results go.
    pub output: Output,
}

impl TryFrom<&DriveFile> for DriveConfig {
    type Error = DriveError;

    /// Reads the floor plan that `file` names, and checks its zones, route settings and sensors.
    fn try_from(file: &DriveFile) -> Result<Self, DriveError> {
        let DriveSource::Simulator { seed, rooms } = &file.source else {
            return Err(DriveError::NotSimulated);
        };
        let sensors = file.sensors_on_board();
        let route = file.route.unwrap_or_default();
        check_route(&route)?;
        let goals = file.goal.iter().map(|goal| Vector2::new(goal.north_m, goal.east_m));
        Ok(Self {
            plan: rooms.as_ref().map_or_else(FloorPlan::office, FloorPlan::load)?,
            goals: goals.collect(),
            zones: (1..)
                .zip(&file.zone)
                .map(|(number, config)| zone(config).map_err(|source| DriveError::Zone { number, source }))
                .collect::<Result<_, _>>()?,
            route,
            motion: sensors::motion(&sensors)?,
            lidar: sensors::lidar(&sensors)?,
            seed: *seed,
            output: file.output.clone(),
        })
    }
}

/// Checks the optional `[route]` settings and converts them to a [`GuideConfig`].
fn check_route(route: &DriveRouteConfig) -> Result<GuideConfig, DriveError> {
    let positive = |key: &str, value: Option<f64>| -> Result<Option<f64>, DriveError> {
        match value {
            None => Ok(None),
            Some(number) if number.is_finite() && number > 0.0 => Ok(Some(number)),
            Some(_) => Err(DriveError::Sensor {
                section: "[route]".to_owned(),
                problem: format!("{key}: it must be finite and more than zero"),
            }),
        }
    };
    let mut config = GuideConfig::new(LidarRobot::radius());
    if let Some(clearance_m) = positive("clearance_m", route.clearance_m)? {
        config.room = Length::new::<meter>(clearance_m);
    }
    if let Some(margin_m) = positive("margin_m", route.margin_m)? {
        config.margin = Length::new::<meter>(margin_m);
    }
    if let Some(speed_m_s) = positive("speed_m_s", route.speed_m_s)? {
        config.speed = Velocity::new::<meter_per_second>(speed_m_s);
    }
    if let Some(patience_s) = positive("patience_s", route.patience_s)? {
        config.patience = Time::new::<second>(patience_s);
    }
    Ok(config)
}

fn zone(config: &ZoneConfig) -> Result<Zone, NavError> {
    let corners = config.corners_m.iter().copied().map(Vector2::from).collect();
    let rule = config.speed_m_s.map_or(Rule::Closed, |speed| {
        Rule::AtMost(Velocity::new::<meter_per_second>(speed))
    });
    Zone::new(corners, rule)
}

/// The last check before the wheels, for the robot with this lidar in its middle.
fn guard(lidar: &LidarConfig) -> Result<CollisionGuard, ControlFault> {
    CollisionGuard::new(&CollisionGuardConfig {
        lidar: lidar.mounting,
        smallest_range: lidar.smallest_range,
        ..CollisionGuardConfig::new(RobotShape::Round {
            radius: LidarRobot::radius(),
        })
    })
}

/// How the robot rolls, if that is what the sensor saw: its wheels or a camera.
fn rolled(event: &SensorEvent) -> Option<SpeedTurn> {
    let SensorSample::Odometry(odometry) = &event.sample else {
        return None;
    };
    Some(SpeedTurn {
        speed: odometry.forward.as_ref()?.value,
        turn_rate: odometry.turn_rate.as_ref()?.value,
    })
}

/// The robot, and what finds it: what shows how it moves, and the map that it makes.
struct Drive {
    robot: LidarRobot,
    motion: PlanarNavigator,
    history: PoseHistory,
    mapper: Mapper,
    /// Stops it before a wall, whatever its guide says.
    guard: CollisionGuard,
    guarded: GuardSummary,
    recorder: Recorder,
    /// How far the robot was wrong about its place on the map.
    errors: ErrorTotal,
}

impl Drive {
    fn new(config: &DriveConfig) -> Result<Self, DriveError> {
        let (plan, seed) = (&config.plan, Seed::single(config.seed));
        let motion = config.motion.navigator(plan.start())?;
        Ok(Self {
            robot: LidarRobot::with_sensors(plan.clone(), config.lidar, &config.motion, seed)?,
            history: PoseHistory::new(HISTORY),
            mapper: Mapper::new(&plan.start(), MapperConfig::default())?,
            guard: guard(&config.lidar)?,
            guarded: GuardSummary::default(),
            recorder: Recorder::create(&config.output, &config.motion, &motion.solution())?,
            errors: ErrorTotal::default(),
            motion,
        })
    }

    /// Takes what a sensor saw. If it was a scan, it gives its points.
    fn see(&mut self, seen: &Seen) -> Result<Option<ScanPoints>, DriveError> {
        match seen {
            Seen::Sensor(event) => {
                let mut reports = Vec::new();
                self.motion.handle(event, &mut |report| reports.push(report))?;
                // That is before now if what came last is late, such as the odometry of a camera.
                let solution = self.motion.solution();
                self.history.push(solution.time, self.motion.pose())?;
                if let Some(rolled) = rolled(event) {
                    self.guard.roll(event.measured_at, &rolled);
                }
                self.recorder.add_event(event, &reports)?;
                self.recorder
                    .add_solution(&solution, &self.robot.true_state_at(solution.time))?;
                Ok(None)
            }
            Seen::Scan(scan) => {
                self.guard.see(scan.view().beams().map(|beam| Echo {
                    time: beam.time,
                    angle: beam.angle,
                    range: beam.range,
                }));
                let pose_at = |time| self.history.at(time).unwrap_or_default();
                self.mapper.step(&scan.view(), pose_at)?;
                let pose = self.mapper.pose();
                self.recorder
                    .add_scan(&ScanRecord::new(scan.available_at, &scan.view(), pose))?;
                let ended_at = Micros(scan.view().started_at.0.saturating_add(scan.view().duration.0));
                self.errors.add(&pose, &self.robot.pose_at(ended_at));
                let lidar_on_robot = PlanarPose::default();
                Ok(Some(ScanPoints::straighten(&scan.view(), &lidar_on_robot, pose_at)?))
            }
        }
    }

    /// Is steered along `way`, and maps what it sees.
    fn map(&mut self, way: &[Vector2<f64>]) -> Result<(), DriveError> {
        for _ in 0..STEPS_AT_REST {
            for seen in self.robot.wait(1)? {
                self.see(&seen)?;
            }
        }
        for place in way {
            while let Some(all_seen) = self.robot.tick_towards(*place)? {
                for seen in all_seen {
                    self.see(&seen)?;
                }
            }
        }
        Ok(())
    }

    /// Drives to `goal` by its own map, until it is there or gives up.
    fn go_to(&mut self, goal: Vector2<f64>, guide: &mut Guide) -> Result<GoalSummary, DriveError> {
        guide
            .go_to(goal, None)
            .map_err(|source| DriveError::Goal { goal, source })?;
        let mut progress = Progress::Waiting;
        let mut speeds = Speeds::default();
        while !matches!(progress, Progress::Arrived | Progress::GaveUp(_)) {
            for seen in self.go(&speeds)? {
                let corrections = self.mapper.corrections();
                let Some(points) = self.see(&seen)? else { continue };
                if self.mapper.corrections() != corrections {
                    guide.renew_map(self.mapper.map()?)?;
                }
                progress = guide.step(&points, &self.mapper.pose())?;
                speeds = progress.speeds();
            }
        }
        Ok(GoalSummary {
            goal,
            gave_up: match progress {
                Progress::GaveUp(reason) => Some(reason),
                _ => None,
            },
            end: self.robot.now(),
            off: Length::new::<meter>((position(&self.robot.pose()) - goal).norm()),
        })
    }

    /// Goes on for 10 ms with these speeds, or with what the guard makes of them.
    fn go(&mut self, speeds: &Speeds) -> Result<Vec<Seen>, DriveError> {
        let wanted = SpeedTurn {
            speed: speeds.forward,
            turn_rate: speeds.turn_rate,
        };
        let guarded = self.guard.check(self.robot.now(), &wanted);
        self.guarded.note(guarded.reason);
        Ok(self.robot.go(guarded.speeds.speed, guarded.speeds.turn_rate)?)
    }

    /// The least distance from the side of the robot to a wall of `plan` on its whole way.
    fn nearest(&self, plan: &FloorPlan) -> Length {
        let distances = self.robot.way().flat_map(|place| {
            plan.walls()
                .iter()
                .map(move |wall| (wall.nearest(place) - place).norm())
        });
        Length::new::<meter>(distances.fold(f64::INFINITY, f64::min)) - LidarRobot::radius()
    }
}

/// Maps the building of `config`, drives to its goals one after the other, and writes the results. See the [module](self)
/// for what these are. It goes on to the next goal if it gives one up.
///
/// # Errors
///
/// Returns a [`DriveError`] if the floor plan has no way, if no goal is given or one is no place, if the robot doesn't fit
/// where a goal is, if a number can't be used, or if a result can't be written. Not if the robot gives up or touches
/// something: see [`DriveSummary::is_success`].
///
/// # Examples
///
/// ```no_run
/// use brant_cli::config::{DriveRouteConfig, Output};
/// use brant_cli::drive::{DriveConfig, DriveError, run};
/// use brant_world::{FloorPlan, LidarConfig, MotionSensors};
/// use strapdown::nalgebra::Vector2;
///
/// let summary = run(&DriveConfig {
///     plan: FloorPlan::office()?,
///     goals: vec![Vector2::new(7.5, 9.5)],
///     zones: Vec::new(),
///     route: DriveRouteConfig::default(),
///     motion: MotionSensors::wheels(),
///     lidar: LidarConfig::small(),
///     seed: 1,
///     output: Output::new("target/drive".into()),
/// })?;
/// println!("{summary}");
/// # Ok::<(), DriveError>(())
/// ```
pub fn run(config: &DriveConfig) -> Result<DriveSummary, DriveError> {
    if config.plan.way().is_empty() {
        return Err(DriveError::NoWay);
    }
    if config.goals.is_empty() {
        return Err(DriveError::NoGoal);
    }
    let no_place = |goal: &&Vector2<f64>| goal.iter().any(|number| !number.is_finite());
    if let Some((number, goal)) = (1..).zip(&config.goals).find(|(_, goal)| no_place(goal)) {
        return Err(DriveError::GoalNotFinite { number, goal: *goal });
    }
    let guide_config = check_route(&config.route)?;
    let mut drive = Drive::new(config)?;
    drive.map(config.plan.way())?;
    let mapped = drive.robot.now();
    let places_before = drive.robot.way().count();
    let zones = config.zones.iter().map(|zone| Arc::new(zone.clone()) as Arc<dyn Layer>);
    let guide = Guide::new(drive.mapper.map()?, guide_config)?;
    let mut guide = guide.with_layers(zones.collect());
    let goals = config.goals.iter().map(|goal| drive.go_to(*goal, &mut guide));
    let goals = goals.collect::<Result<_, _>>()?;

    let nearest = drive.nearest(&config.plan);
    let map = drive.mapper.map()?;
    map.save(config.output.folder.join("map.yaml"))?;
    let way: Vec<_> = drive.robot.way().collect();
    let picture = picture::svg(map, way.split_at(places_before.min(way.len())), config);
    drive.recorder.finish(&picture)?;
    Ok(DriveSummary {
        plan: config.plan.name().to_owned(),
        duration: drive.robot.now(),
        mapped,
        goals,
        position_error: drive.errors.position(),
        heading_error: drive.errors.heading(),
        guard: drive.guarded,
        nearest,
    })
}
