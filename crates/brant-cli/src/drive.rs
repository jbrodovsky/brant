//! Drives in simulated rooms: a robot maps a building that it doesn't know, or takes a map of it, and then goes where it is told by
//! that map.
//!
//! While it maps, somebody steers it along the `way` of the floor plan, as a person would with a joystick. After that,
//! nobody helps. Only its lidar and what shows how it moves, such as its
//! wheels, tell it where it is, all the time.
//!
//! # What drives it
//!
//! The same [`Commander`](brant::Commander) as in an aircraft, in a [local frame](brant::NavigationFrame::Local): that
//! of the floor plan. If the config says where the [origin](DriveConfig::origin) of that is on the Earth, the commander, the log and the
//! simulation are there, on a level plane through that point. The map, the guide and the goals stay in the
//! frame of the plan. Every 10 ms, this happens:
//!
//! ```text
//! wheels, IMU, compass, ... ---------------------> navigation --> Commander --> CollisionGuard --> wheels
//!      |                                             ^     |          ^
//!      +--> motion --> Mapper or Localizer --> fix --+     +--> Guide +
//! lidar ---------------^                             |          speeds
//! GNSS, tags, ... -----------------------------------+
//! ```
//!
//! - The **navigation** is a [`PlanarNavigator`] that takes in everything: how the robot moves, and about once a second where the lidar
//!   has it on the map. [`run_with`] also gives it what you add, such as the tags that a camera sees.
//! - The **motion** is a second one that knows nothing of the map, nor of GNSS, which would make it jump. The [`Mapper`](brant::map::Mapper) and the
//!   [`Localizer`](brant::map::Localizer) must not be told what they have found themselves.
//! - The [`Guide`] finds the way from where the navigation has the robot, and
//!   [steers](brant::Commander::steer) the commander, which holds. What it says counts until 0.35 s after the last scan.
//! - The [`CollisionGuard`] is the last before the wheels, whatever the commander wants. It lets go only while a person steers.
//!
//! # When it doesn't go on
//!
//! - **Without a lidar, the robot stands still** after 0.35 s, and goes on if the scans come back. After 10 s, the drive is over:
//!   [`Stopped::NoLidar`].
//! - **On a map that it has, it turns on the spot until it knows where it is.** If that takes longer than 30 s, the drive is over:
//!   [`Stopped::NotFound`].
//! - **Mapping has an end, too.** The drive is over after a minute, with 30 s more for each place on the `way` of the floor plan and
//!   10 s for each metre of it, but after a day at most: [`Stopped::StillMapping`]. A robot that gets there takes a fraction of that.
//! - If its navigation or a part of the commander fails, it stands still and is disarmed: [`Stopped::Disarmed`].
//! - If it doesn't come to rest within 30 s in the end, it stays armed: [`Stopped::StillArmed`].
//!
//! # What it leaves behind
//!
//! [`run`] says how each drive ended, and writes to the output folder:
//!
//! - `drive.mcap`, a [log](strapdown_cli::log) with everything that the robot was given: the readings of its wheels or
//!   what else shows how it moves, the [scans](ScanRecord) of its lidar, and the positions and headings that its navigation got from
//!   the [map](MAP) and from what you add. Beside them, it has where the robot was by its motion alone, where its navigation
//!   (`autopilot`) had it, where it was on its map, and the truth.
//! - `track.svg`, a plot of the map with the way of the robot and its goals.
//! - `map.yaml` and `map.pgm`, the map, which other tools can read. Not if it had one already and didn't map on.
//! - `map.record`, what the map is made of. A later drive can [go on](DriveStart::SavedMap) with it.
//!
//! The log and the plot have temporary names, such as `drive.mcap.partial`, until the drive is over. One that ends with an
//! error removes them, and leaves those of an older drive as they were.
//!
//! The same settings give the same files, bit for bit, on the same machine.
//!
//! # Outdoors, and GNSS
//!
//! The robot needs no GNSS anywhere. On open ground, where its lidar sees nothing, it then goes by what shows how it moves, and is
//! as far off as that has drifted.
//!
//! It can have a [receiver](MotionSensors::gnss) if the drive has an [origin](DriveConfig::origin), because GNSS says where on the Earth
//! something is. Its navigation takes in the fixes all the time. As soon as the map may have drifted by more than 25 cm, where
//! no wall held it, the navigation goes by GNSS and no longer by the map, until the two agree again. Before that, it gets no surer of its
//! place than the map is. Where a scan shows nothing, the map tells the navigation nothing either.
//!
//! A robot that leaves a building needs [`UnseenGround::Open`], or its guide refuses
//! goals that aren't on the map.

mod dock;
mod drive_record;
mod error;
mod finder;
mod picture;
pub(crate) mod pilot;
mod place;
mod recorder;
pub mod replay;
mod sensors;
mod summary;
mod sweep;
pub(crate) mod timing;
mod tuning;

use std::path::{Path, PathBuf};
use std::sync::Arc;

use brant::map::{MapRecord, OccupancyGrid, PoseHistory, ScanPoints};
use brant::route::{Guide, Lane, Layer, Progress, Rule, Speeds, Traffic, Zone};
use brant::world::{
    FloorPlan, LidarConfig, LidarRobot, MotionSensors, Scan, Seen, Surroundings, Touched, position, seen_from,
};
use brant::{CollisionGuard, CollisionGuardConfig, ControlFault, Echo, RobotShape, SpeedTurn};
use strapdown::nalgebra::{Rotation2, Vector2};
use strapdown::uom::si::angle::{degree, radian};
use strapdown::uom::si::angular_velocity::radian_per_second;
use strapdown::uom::si::f64::{Angle, AngularVelocity, Length, Velocity};
use strapdown::uom::si::length::{centimeter, meter};
use strapdown::uom::si::velocity::meter_per_second;
use strapdown::{
    Estimator, Geodetic, MeasurementReport, Micros, NavError, PlanarNavigator, PlanarPose, PlanarStart, SensorEvent,
    SensorSample, TangentPlane,
};
use strapdown_physics::Seed;

use crate::around;
use crate::config::{
    ArmingConfig, DriveFile, DriveRouteConfig, DriveSource, FailsafeConfig, LaneConfig, LocalizationConfig,
    ManoeuvresConfig, MapConfig, MappingConfig, MavlinkConfig, OutageConfig, Output, SignalsConfig, UnseenGround,
    ZoneConfig,
};
use crate::extension::{Extension, RunKind, RunStart, Table};
use crate::fly::{ErrorSource, Outages, Sources};
use crate::participation::{Guest, Invited, Participation};
use crate::scene::{Environment, MapCells, PlannedPath, PlannedWay, ScannedPoints, SceneRecord};
use crate::score::{Offsets, ScoreTotal};
use crate::signals::SignalRecorder;

pub use dock::Dock;
pub use drive_record::ScanRecord;
pub use error::DriveError;
pub use finder::MAP;
pub use replay::{DriveReplayConfig, DriveReplaySummary};
pub use summary::{DockSummary, DriveSummary, FloorSummary, GoalSummary, GuardSummary, Stopped};
pub(crate) use summary::{why_gave_up, why_gave_up_dock};
pub use sweep::{Area, Sweep};

use finder::{Finder, Fixes, Tuning, news};
use pilot::Pilot;
use recorder::Recorder;
use summary::ErrorTotal;

/// How long the robot stands still at first, in steps of its simulation.
const STEPS_AT_REST: u32 = 20;
/// The names of all files that a drive writes.
pub(crate) const OUTPUTS: [&str; 5] = ["drive.mcap", "track.svg", "map.record", "map.yaml", "map.pgm"];
/// How long back it knows how it has moved. A turn of the lidar takes a tenth of a second.
const HISTORY: Micros = Micros(500_000);
/// What the guide says counts for so long after the last scan. The collision guard waits as long.
const BLIND: Micros = Micros(350_000);
/// Without a scan for so long, the drive is over.
const PATIENCE: Micros = Micros(10_000_000);
/// It may take the robot so long to find itself on a map.
const LONGEST_SEARCH: Micros = Micros(30_000_000);
/// How fast it turns meanwhile, in rad/s.
const SEARCH_TURN: f64 = 0.8;
/// In the end, it is disarmed after about a second. If it doesn't come to rest in so many steps, nobody waits any more.
const STEPS_TO_LAND: u32 = 3_000;
/// So many steps longer a ground station sees how the drive has ended.
const STEPS_OF_GOODBYE: u32 = 500;
/// The longest time for the mapping, in seconds, without the way.
const TIME_TO_MAP: f64 = 60.0;
/// So much more for each place on the way, to turn there. A half turn takes a few seconds.
const TIME_PER_PLACE: f64 = 30.0;
/// And so much for each metre, at a fifth of the speed of the robot.
const TIME_PER_METER: f64 = 10.0;
/// No way is so long that the robot may map for longer than a day.
const LONGEST_MAPPING: Micros = Micros(86_400_000_000);

/// What to drive through, and where to.
#[derive(Debug, Clone)]
pub struct DriveConfig {
    /// The building. It needs a [`way`](FloorPlan::way), along which the robot is steered while it maps.
    pub plan: FloorPlan,
    /// What else is in the rooms, such as furniture. Its places are those of the plan, and its heights are above the floor.
    pub surroundings: Surroundings,
    /// Where the origin of the floor plan is on the Earth. Its north is that of the Earth, and its floor is level there. `None` is
    /// nowhere: the robot navigates in a local frame.
    pub origin: Option<Geodetic>,
    /// What the robot knows of the building before it sets out.
    pub start: DriveStart,
    /// Where to go, one after the other: north and east in metres, on the floor plan.
    pub goals: Vec<Vector2<f64>>,
    /// Parts of the floor that are closed, or where the robot has to be slow. Whoever steers it while it maps doesn't look at
    /// them.
    pub zones: Vec<Zone>,
    /// Lanes to which the robot keeps on its way to a goal, where there are any.
    pub lanes: Vec<Lane>,
    /// The floor that the robot sweeps once it has been at all of its goals, if it has a tool for that, such as a brush.
    pub cover: Option<Sweep>,
    /// Where it docks after that, such as on its charger, even if it gave up a goal or a part of the floor.
    pub dock: Option<Dock>,
    /// The ground station that commands the robot, in place of the goals. It then waits at its start until somebody there arms it, and
    /// drives on a mission or as a joystick says, with its collision guard on. It maps what it sees on the way.
    pub mavlink: Option<MavlinkConfig>,
    /// How it plans its way on the map and drives along it.
    pub route: DriveRouteConfig,
    /// How it makes its map.
    pub mapping: MappingConfig,
    /// How it finds itself on a map that it has.
    pub localization: LocalizationConfig,
    /// How its autopilot drives the mission of a ground station, and when the robot counts as still.
    pub manoeuvres: ManoeuvresConfig,
    /// How well the robot has to know where it is before it sets out.
    pub arming: ArmingConfig,
    /// How uncertain its navigation can get on the way before it stops.
    pub failsafe: FailsafeConfig,
    /// What shows the robot how it moves.
    pub motion: MotionSensors,
    /// A time in which its GNSS receiver has no fixes, if it has one.
    pub gnss_outage: Option<OutageConfig>,
    /// What lidar the robot has.
    pub lidar: LidarConfig,
    /// What sets the errors of the sensors.
    pub seed: u64,
    /// Writes what is on the wires of the control loops into the log.
    pub signals: Option<SignalsConfig>,
    /// Where the results go.
    pub output: Output,
}

/// What a robot knows of the rooms, and of where it is in them.
#[derive(Debug, Clone, PartialEq, Default)]
pub enum DriveStart {
    /// It has an empty map, and stands at the [start](FloorPlan::start) of the floor plan, to 1 cm and half a degree. If that is at
    /// zero, the rooms are measured from where it stands.
    #[default]
    EmptyMap,
    /// It has a map from another drive, and somebody has said where it stands about. Where it truly stands is the start of the
    /// floor plan.
    SavedMap {
        /// The `map.yaml` of the map, or its `map.record`. With the record, the robot maps on once it knows where it is.
        map: PathBuf,
        /// Where it stands on that map, as far as anybody knows: at most 100 km from the origin along each axis, and with a heading of at
        /// most 360 degrees either way.
        pose: PlanarPose,
        /// How far that may be off along each axis, as a standard deviation. At most
        /// [`LARGEST_POSITION_SIGMA_M`](MapConfig::LARGEST_POSITION_SIGMA_M).
        position_sigma: Length,
        /// How far the heading may be off, as a standard deviation. At most
        /// [`LARGEST_HEADING_SIGMA_DEG`](MapConfig::LARGEST_HEADING_SIGMA_DEG).
        heading_sigma: Angle,
    },
}

impl DriveStart {
    /// Where the robot takes itself to be at first, in the rooms of `plan`.
    fn pose(&self, plan: &FloorPlan) -> Result<PlanarStart, DriveError> {
        let Self::SavedMap {
            pose,
            position_sigma,
            heading_sigma,
            ..
        } = self
        else {
            return Ok(pilot::exactly_at(plan.start()));
        };
        let largest = MapConfig::LARGEST_POSITION_SIGMA_M;
        if !(*position_sigma > Length::default() && *position_sigma <= Length::new::<meter>(largest)) {
            return Err(sigma_error("position_sigma_m", largest));
        }
        let largest = MapConfig::LARGEST_HEADING_SIGMA_DEG;
        if !(*heading_sigma > Angle::default() && *heading_sigma <= Angle::new::<degree>(largest)) {
            return Err(sigma_error("heading_sigma_deg", largest));
        }
        if ![pose.north.value, pose.east.value, pose.heading.value]
            .iter()
            .all(|number| number.is_finite())
        {
            return Err(DriveError::Start(
                "north_m, east_m and heading_deg have to be finite".to_owned(),
            ));
        }
        place::check_pose(pose).map_err(DriveError::Start)?;
        Ok(PlanarStart {
            time: Micros(0),
            pose: *pose,
            position_sigma: *position_sigma,
            heading_sigma: *heading_sigma,
        })
    }
}

impl From<&MapConfig> for DriveStart {
    fn from(config: &MapConfig) -> Self {
        Self::SavedMap {
            map: config.file.clone(),
            pose: PlanarPose {
                north: Length::new::<meter>(config.north_m),
                east: Length::new::<meter>(config.east_m),
                heading: Angle::new::<degree>(config.heading_deg),
            },
            position_sigma: Length::new::<meter>(config.position_sigma_m),
            heading_sigma: Angle::new::<degree>(config.heading_sigma_deg),
        }
    }
}

impl TryFrom<&DriveFile> for DriveConfig {
    type Error = DriveError;

    /// Reads the floor plan that `file` names, and checks its zones and lanes, the frame and the sensors.
    fn try_from(file: &DriveFile) -> Result<Self, DriveError> {
        let DriveSource::Simulator {
            seed,
            date,
            rooms,
            surroundings,
            gnss_outage,
        } = &file.source
        else {
            return Err(DriveError::NotSimulated);
        };
        place::check(&file.navigation)?;
        let plan = rooms.as_ref().map_or_else(FloorPlan::office, FloorPlan::load)?;
        let plan = dock::with_dock(plan, file.dock.as_ref())?;
        let sensors = file.sensors_on_board();
        let surroundings = around::read_on_level_ground(surroundings.as_deref())?;
        let goals = file.goal.iter().map(|goal| Vector2::new(goal.north_m, goal.east_m));
        let origin = place::origin(file)?;
        Ok(Self {
            origin,
            plan: place::with_start(plan, &surroundings, file)?,
            surroundings,
            start: file.map.as_ref().map_or_default(DriveStart::from),
            goals: goals.collect(),
            zones: (1..)
                .zip(&file.zone)
                .map(|(number, config)| zone(config).map_err(|source| DriveError::Zone { number, source }))
                .collect::<Result<_, _>>()?,
            lanes: (1..)
                .zip(&file.lane)
                .map(|(number, config)| lane(config).map_err(|source| DriveError::Lane { number, source }))
                .collect::<Result<_, _>>()?,
            cover: file.cover.as_ref().map(Sweep::try_from).transpose()?,
            dock: file.dock.as_ref().map(Dock::try_from).transpose()?,
            mavlink: file.mavlink.clone(),
            route: file.route.unwrap_or_default(),
            mapping: file.mapping.unwrap_or_default(),
            localization: file.localization.unwrap_or_default(),
            manoeuvres: file.manoeuvres.unwrap_or_default(),
            arming: file.arming,
            failsafe: file.failsafe,
            motion: sensors::motion(&sensors, origin.as_ref(), *date)?,
            gnss_outage: *gnss_outage,
            lidar: sensors::lidar(&sensors)?,
            seed: *seed,
            signals: file.signals,
            output: file.output.clone(),
        })
    }
}

impl DriveConfig {
    /// The floor, whose origin and axes are those of the floor plan.
    fn plane(&self) -> TangentPlane {
        self.origin.map_or_else(TangentPlane::local, TangentPlane::new)
    }
}

fn zone(config: &ZoneConfig) -> Result<Zone, NavError> {
    let corners = config.corners_m.iter().copied().map(Vector2::from).collect();
    let rule = config.speed_m_s.map_or(Rule::Closed, |speed| {
        Rule::AtMost(Velocity::new::<meter_per_second>(speed))
    });
    Zone::new(corners, rule)
}

fn lane(config: &LaneConfig) -> Result<Lane, NavError> {
    let points = config.points_m.iter().copied().map(Vector2::from).collect();
    let traffic = if config.one_way {
        Traffic::OneWay
    } else {
        Traffic::BothWays
    };
    Lane::new(points, Length::new::<meter>(config.width_m), traffic)
}

fn layers(config: &DriveConfig) -> Vec<Arc<dyn Layer>> {
    let zones = config.zones.iter();
    zones.map(|zone| Arc::new(zone.clone()) as Arc<dyn Layer>).collect()
}

/// When the receiver of `config` says nothing.
fn outages(config: &DriveConfig) -> Result<Outages, DriveError> {
    Outages::new(config.gnss_outage, None).map_err(sensors::refused)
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

/// What is wrong with this key of `[map]`.
fn sigma_error(key: &str, largest: f64) -> DriveError {
    DriveError::Start(format!("{key}: it must be more than zero, and at most {largest}"))
}

/// Whether this is the record of a map, and not its picture.
fn is_record(map: &Path) -> bool {
    map.extension().is_some_and(|extension| extension == "record")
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

/// Where a robot is that was at `from` and has moved like this since: forward, to the right, and turned.
fn moved(from: &PlanarPose, by: &PlanarPose) -> PlanarPose {
    let way = Rotation2::new(from.heading.get::<radian>()) * position(by);
    PlanarPose {
        north: from.north + Length::new::<meter>(way.x),
        east: from.east + Length::new::<meter>(way.y),
        heading: from.heading + by.heading,
    }
}

/// Whether two poses are as good as the same for a robot that sets out: within 10 cm and 5 degrees.
fn agree(one: &PlanarPose, other: &PlanarPose) -> bool {
    let turned = (one.heading - other.heading).get::<radian>();
    (position(one) - position(other)).norm() < Length::new::<centimeter>(10.0).get::<meter>()
        && turned.cos() > Angle::new::<degree>(5.0).get::<radian>().cos()
}

/// When the mapping of `plan` has taken so long that the robot will never come to the end of the way.
fn longest_mapping(plan: &FloorPlan) -> Micros {
    let start = position(&plan.start());
    let places = std::iter::once(&start).chain(plan.way());
    let seconds: f64 = places
        .zip(plan.way())
        .map(|(from, to)| TIME_PER_PLACE + TIME_PER_METER * (to - from).norm())
        .sum();
    Micros::from_seconds(TIME_TO_MAP + seconds).map_or(LONGEST_MAPPING, |time| time.min(LONGEST_MAPPING))
}

/// Stands between the sensors of the robot and all else, with what they saw in the last 10 ms.
type Between<'a> = dyn FnMut(&LidarRobot, Vec<Seen>) -> Vec<Seen> + 'a;

/// What a scan is to the guide.
struct View {
    points: ScanPoints,
    /// Where the navigation has the robot at the end of the scan.
    pose: PlanarPose,
}

/// The log gets the map so often while it changes.
const BETWEEN_MAPS: Micros = Micros(2_000_000);
/// And the way to the goal so often.
const BETWEEN_WAYS: Micros = Micros(1_000_000);

/// The robot, and what finds it and drives it.
struct Drive<'a> {
    /// Has the origin of the floor plan.
    plane: TangentPlane,
    /// When the log got the map for the last time.
    mapped_at: Option<Micros>,
    /// When it got the way to the goal.
    planned_at: Option<Micros>,
    robot: LidarRobot,
    /// Which errors its sensors have.
    sources: Sources,
    between: &'a mut Between<'a>,
    participation: Participation,
    /// Where the robot is by its motion alone.
    motion: PlanarNavigator,
    history: PoseHistory,
    finder: Finder,
    fixes: Fixes,
    /// When its GNSS receiver says nothing.
    outages: Outages,
    pilot: Pilot,
    /// Stops it before a wall, whatever its pilot wants.
    guard: CollisionGuard,
    /// Not while a person steers.
    is_guarded: bool,
    guarded: GuardSummary,
    /// When the last scan came.
    scanned_at: Micros,
    /// While the robot maps: when the drive is over if it still does.
    map_until: Option<Micros>,
    stopped: Option<Stopped>,
    recorder: Recorder,
    signals: Option<SignalRecorder>,
    /// How far the robot was wrong about its place on the map.
    errors: ErrorTotal,
    /// How far its navigation was.
    navigation_errors: ErrorTotal,
    score: ScoreTotal,
}

impl<'a> Drive<'a> {
    fn new(config: &DriveConfig, sources: Sources, between: &'a mut Between<'a>) -> Result<Self, DriveError> {
        let (plan, plane, seed) = (&config.plan, config.plane(), Seed::single(config.seed));
        let start = config.start.pose(plan)?;
        let manoeuvres = tuning::manoeuvres(&config.manoeuvres)?;
        let tuning = Tuning {
            mapper: tuning::mapper(&config.mapping)?,
            localizer: tuning::localizer(&config.localization)?,
        };
        let finder = match &config.start {
            DriveStart::EmptyMap => Finder::mapping(&start, tuning)?,
            DriveStart::SavedMap { map, .. } if is_record(map) => {
                Finder::on_a_record(MapRecord::load(map)?, &start, tuning)?
            }
            DriveStart::SavedMap { map, .. } => Finder::on_a_map(OccupancyGrid::load(map)?, &start, tuning)?,
        };
        let motion = config.motion.navigator_on(plane, start)?;
        let (sensors, lidar) = sources.limit_robot(config.motion, config.lidar);
        let mut robot = LidarRobot::on_plane(plan.clone(), plane, lidar, &sensors, seed)?;
        robot.put_among(&config.surroundings);
        let (wheels, limits) = (robot.wheels(), pilot::limits_of(config)?);
        let pilot = match &config.mavlink {
            Some(mavlink) => Pilot::wait_for(mavlink, manoeuvres, wheels, &config.motion, plane, &start, limits)?,
            None => Pilot::arm(manoeuvres, wheels, &config.motion, plane, &start, limits)?,
        };
        let recorder = Recorder::create(&config.output, &config.motion, &plane, &motion.solution())?;
        let mut drive = Self {
            plane,
            mapped_at: None,
            planned_at: None,
            pilot,
            robot,
            sources,
            between,
            participation: Participation::default(),
            history: PoseHistory::new(HISTORY),
            finder,
            fixes: Fixes::new(plane),
            outages: outages(config)?,
            guard: guard(&config.lidar)?,
            is_guarded: false,
            guarded: GuardSummary::default(),
            scanned_at: Micros(0),
            map_until: (config.start == DriveStart::EmptyMap && config.mavlink.is_none())
                .then(|| longest_mapping(plan)),
            stopped: None,
            recorder,
            signals: SignalRecorder::new(config.signals.as_ref()).map_err(DriveError::Signals)?,
            errors: ErrorTotal::default(),
            navigation_errors: ErrorTotal::default(),
            score: ScoreTotal::default(),
            motion,
        };
        drive.record_scene(config)?;
        Ok(drive)
    }

    /// Records what is to be drawn from the start on.
    fn record_scene(&mut self, config: &DriveConfig) -> Result<(), DriveError> {
        let (now, plane) = (self.robot.now(), self.plane);
        let surroundings = config.surroundings.clone().with_walls_of(&config.plan);
        let environment = Environment::new(&surroundings, None, &LidarRobot::body());
        self.recorder
            .add_scene(now, &plane, &SceneRecord::Environment(environment))?;
        let (on, fences) = self.pilot.fences(plane);
        if !fences.are_none() {
            self.recorder.add_scene(now, &on, &SceneRecord::Fences(fences))?;
        }
        if !config.goals.is_empty() {
            let goals = PlannedPath::to_places(config.goals.iter().map(|goal| [goal.x, goal.y]));
            self.recorder.add_scene(now, &plane, &SceneRecord::Mission(goals))?;
        }
        if config.start != DriveStart::EmptyMap {
            self.record_map()?;
        }
        Ok(())
    }

    fn record_map(&mut self) -> Result<(), DriveError> {
        let now = self.robot.now();
        self.mapped_at = Some(now);
        let map = SceneRecord::Map(MapCells::from(self.finder.map()?));
        Ok(self.recorder.add_scene(now, &self.plane, &map)?)
    }

    /// Records the way that the `guide` has in mind from the robot, if it is time for that.
    fn record_way(&mut self, guide: &Guide, from: Vector2<f64>) -> Result<(), DriveError> {
        let now = self.robot.now();
        let is_due = |last: Micros| now.since(last).is_none_or(|time| time >= BETWEEN_WAYS);
        if !self.planned_at.is_none_or(is_due) {
            return Ok(());
        }
        self.planned_at = Some(now);
        self.add_way(guide, guide.way_from(from))
    }

    /// Records that the robot has no way any more, now that it is at its goal or stopped before that. The next goal has another one.
    fn record_no_way(&mut self, guide: &Guide) -> Result<(), DriveError> {
        self.planned_at = None;
        self.add_way(guide, Vec::new())
    }

    fn add_way(&mut self, guide: &Guide, way: Vec<Vector2<f64>>) -> Result<(), DriveError> {
        let way = PlannedWay {
            way_m: way.into_iter().map(Into::into).collect(),
            radius_m: LidarRobot::radius().get::<meter>(),
            clearance_m: guide.config().room.get::<meter>(),
            margin_m: guide.config().margin.get::<meter>(),
        };
        Ok(self
            .recorder
            .add_scene(self.robot.now(), &self.plane, &SceneRecord::Way(way))?)
    }

    /// Records the `points` of a scan that ended at this `pose` on the map, and the map if it is time for that.
    fn record_view(&mut self, points: &ScanPoints, pose: &PlanarPose) -> Result<(), DriveError> {
        let (now, seen) = (self.robot.now(), ScannedPoints::new(points, pose));
        self.recorder.add_scene(now, &self.plane, &SceneRecord::Points(seen))?;
        let is_due = |last: Micros| now.since(last).is_none_or(|time| time >= BETWEEN_MAPS);
        if self.finder.is_mapping() && self.mapped_at.is_none_or(is_due) {
            self.record_map()?;
        }
        Ok(())
    }

    /// Goes on for 10 ms, and does all that this brings with it. It gives what the guide needs if a scan has come.
    fn go_on(&mut self) -> Result<Option<View>, DriveError> {
        let speeds = self.last_check();
        let mut seen = self.robot.go(speeds.speed, speeds.turn_rate)?;
        seen.retain(|seen| !matches!(seen, Seen::Sensor(event) if self.outages.withhold(event)));
        for seen in &mut seen {
            if let Seen::Sensor(event) = seen {
                self.sources.restate(&mut event.sample);
            }
        }
        let (mut events, mut points) = (Vec::new(), None);
        let seen = (self.between)(&self.robot, seen);
        for seen in self.let_change(seen)? {
            match seen {
                Seen::Sensor(event) => {
                    self.take_in(&event)?;
                    self.fixes.notice(&event);
                    events.push(event);
                }
                Seen::Scan(scan) => points = Some(self.look(&scan, &mut events)?),
            }
        }
        self.navigate(&events)?;
        self.notice_silence();
        let view = points.map(|points| {
            let pose = self.pose_at(points.taken_at());
            self.navigation_errors
                .add(&pose, &self.robot.pose_at(points.taken_at()));
            View { points, pose }
        });
        Ok(view)
    }

    /// Lets an extension change what the sensors saw, if one takes part.
    fn let_change(&mut self, seen: Vec<Seen>) -> Result<Vec<Seen>, DriveError> {
        if self.participation.is_nobody() {
            return Ok(seen);
        }
        let (mut events, mut scans) = (Vec::new(), Vec::new());
        for seen in seen {
            match seen {
                Seen::Sensor(event) => events.push(event),
                Seen::Scan(scan) => scans.push(scan),
            }
        }
        let now = self.robot.now();
        let state = self.robot.true_state_at(now);
        let solution = Some(self.pilot.solution());
        let items = self
            .participation
            .step(now, &state, solution, &mut events, &mut scans)?;
        self.recorder.add_items(&items)?;
        // The robot hands over its scans last, too.
        let events = events.into_iter().map(Seen::Sensor);
        Ok(events.chain(scans.into_iter().map(Seen::Scan)).collect())
    }

    /// Lets an extension take part from here on. The log has begun.
    fn invite(&mut self, participation: Participation) -> Result<(), DriveError> {
        self.participation = participation;
        let items = self.participation.introduce(self.robot.now())?;
        Ok(self.recorder.add_items(&items)?)
    }

    /// What the pilot wants the wheels to do, or what the collision guard makes of that. Nothing comes after this but the wheels.
    fn last_check(&mut self) -> SpeedTurn {
        let wanted = self.pilot.wanted();
        if !self.is_guarded {
            return wanted;
        }
        let guarded = self.guard.check(self.robot.now(), &wanted);
        self.guarded.note(guarded.reason);
        guarded.speeds
    }

    /// Takes what a sensor saw. Only what shows how the robot moves and where it points is for all; the navigation gets everything.
    fn take_in(&mut self, event: &SensorEvent) -> Result<(), DriveError> {
        if !matches!(
            event.sample,
            SensorSample::Odometry(_) | SensorSample::Imu(_) | SensorSample::Mag(_)
        ) {
            return Ok(self.recorder.add_event(event, &[])?);
        }
        let mut reports = Vec::new();
        self.motion.handle(event, &mut |report| reports.push(report))?;
        // That is before now if what came last is late, such as the odometry of a camera.
        let solution = self.motion.solution();
        self.history.push(solution.time, self.motion.pose())?;
        if let Some(rolled) = rolled(event) {
            self.guard.roll(event.measured_at, &rolled);
        }
        self.recorder.add_event(event, &reports)?;
        let truth = self.robot.true_state_at(solution.time);
        Ok(self.recorder.add_solution(&solution, &truth)?)
    }

    /// Takes a scan. If it is time for that, the navigation gets where the robot was among its `events`.
    fn look(&mut self, scan: &Scan, events: &mut Vec<SensorEvent>) -> Result<ScanPoints, DriveError> {
        let view = scan.view();
        self.scanned_at = self.robot.now();
        self.guard.see(view.beams().map(|beam| Echo {
            time: beam.time,
            angle: beam.angle,
            range: beam.range,
        }));
        let pose_at = |time| self.history.at(time).unwrap_or_default();
        let lidar_on_robot = PlanarPose::default();
        let points = ScanPoints::straighten(&view, &lidar_on_robot, pose_at)?;
        let located = self.finder.step(&view, pose_at)?;
        let ended_at = Micros(view.started_at.0.saturating_add(view.duration.0));
        let pose = located.map_or_else(|| self.pose_at(points.taken_at()), |located| located.pose);
        let record = ScanRecord::new(scan.available_at, &view, pose);
        self.recorder.add_scan(&record)?;
        self.record_view(&points, &pose)?;
        if let Some(located) = located {
            self.errors.add(&located.pose, &self.robot.pose_at(ended_at));
        }
        let corrections = self.finder.corrections();
        // The navigation believes the map before GNSS, so it gets nothing from a map that has drifted.
        let adrift = self.finder.adrift();
        let drift = Length::new::<meter>((adrift.m11 + adrift.m22).sqrt());
        let here = self.pose_at(points.taken_at());
        let known_to = self.pilot.known_to();
        let is_trusted = located.is_some_and(|located| {
            self.fixes
                .trusts(points.taken_at(), &located.pose, drift, &here, known_to)
        });
        let shown = self.finder.shown().filter(|_| is_trusted).map(|shown| {
            // Without GNSS, the frame of the navigation is the map itself, wherever that is.
            if self.fixes.has_gnss(points.taken_at()) {
                news(&shown, &adrift, &self.pilot.position_covariance())
            } else {
                shown
            }
        });
        let fix = shown.and_then(|shown| self.fixes.next(points.taken_at(), &shown, corrections));
        for sample in fix.into_iter().flatten() {
            let event = SensorEvent {
                measured_at: points.taken_at(),
                available_at: scan.available_at,
                sample,
            };
            self.recorder.add_event(&event, &[])?;
            events.push(event);
        }
        Ok(points)
    }

    /// Goes through the commander.
    fn navigate(&mut self, events: &[SensorEvent]) -> Result<(), DriveError> {
        let mut reports = Vec::new();
        self.pilot
            .step(self.robot.now(), events, &mut |report| reports.push(report))?;
        self.score(&reports);
        if let Some((plane, path)) = self.pilot.new_mission()? {
            self.recorder
                .add_scene(self.robot.now(), &plane, &SceneRecord::Mission(path))?;
        }
        self.recorder.add_autopilot(self.pilot.solution(), &reports)?;
        if let Some(signals) = &mut self.signals {
            let items = signals.step(self.robot.now(), |see| self.pilot.each_loop(see));
            self.recorder.add_items(&items)?;
        }
        Ok(())
    }

    /// Notes how far off the navigation is after these `reports`, and which fixes of GNSS it used.
    fn score(&mut self, reports: &[MeasurementReport]) {
        for report in reports {
            self.score.add_report(report);
            self.fixes.notice_use(report);
        }
        let solution = self.pilot.solution();
        let truth = self.robot.true_state_at(solution.time);
        let offsets = Offsets::new(&self.plane.axes().inverse(), &truth, solution);
        self.score.add(solution.time, &offsets, solution);
    }

    /// Where the navigation has the robot at a time that is not long ago. How it has moved since, its motion alone says best: that
    /// doesn't jump with a fix.
    fn pose_at(&self, time: Micros) -> PlanarPose {
        let (now, pose) = self.pilot.pose();
        match (self.history.at(now), self.history.at(time)) {
            (Some(here), Some(there)) => moved(&pose, &seen_from(&here, &there)),
            _ => pose,
        }
    }

    /// Ends the drive if no scan comes any more, if the robot was disarmed, or if it has mapped for too long.
    fn notice_silence(&mut self) {
        let silence = self.robot.now().since(self.scanned_at).unwrap_or_default();
        if self.stopped.is_some() {
            return;
        }
        if self.pilot.is_stopped() {
            self.stopped = Some(Stopped::Asked);
        } else if let Some(why) = self.pilot.end() {
            self.stopped = Some(Stopped::Disarmed(why.to_owned()));
        } else if silence > PATIENCE {
            self.stopped = Some(Stopped::NoLidar);
        } else if let Some(limit) = self.map_until.filter(|limit| self.robot.now() > *limit) {
            self.stopped = Some(Stopped::StillMapping(limit));
        }
    }

    /// Goes on for 10 ms with these speeds, as far as the commander and the guard let it.
    fn steer(&mut self, speeds: &SpeedTurn) -> Result<Option<View>, DriveError> {
        let until = Micros(self.scanned_at.0.saturating_add(BLIND.0));
        self.pilot.steer(speeds, until)?;
        self.go_on()
    }

    /// The same with the speeds of a guide.
    fn steer_by(&mut self, Speeds { forward, turn_rate }: Speeds) -> Result<Option<View>, DriveError> {
        self.steer(&SpeedTurn {
            speed: forward,
            turn_rate,
        })
    }

    /// Stands until the commander can be steered.
    fn stand(&mut self) -> Result<(), DriveError> {
        for _ in 0..STEPS_AT_REST {
            self.go_on()?;
        }
        while !self.pilot.is_holding() && self.stopped.is_none() {
            self.go_on()?;
        }
        Ok(())
    }

    /// Is steered along `way`, and maps what it sees.
    fn map(&mut self, way: &[Vector2<f64>]) -> Result<(), DriveError> {
        for place in way {
            while self.stopped.is_none()
                && let Some((speed, turn_rate)) = self.robot.speeds_towards(*place)?
            {
                self.steer(&SpeedTurn { speed, turn_rate })?;
            }
        }
        self.map_until = None;
        Ok(())
    }

    /// Turns on the spot until the lidar has found the robot on its map, and the navigation agrees.
    fn find_itself(&mut self) -> Result<(), DriveError> {
        let began = self.robot.now();
        let turning = SpeedTurn {
            speed: Velocity::default(),
            turn_rate: AngularVelocity::new::<radian_per_second>(SEARCH_TURN),
        };
        let mut is_found = false;
        while !is_found && self.stopped.is_none() {
            if let Some(view) = self.steer(&turning)? {
                is_found = self.is_found(&view);
            }
            let searched = self.robot.now().since(began).unwrap_or_default();
            if !is_found && self.stopped.is_none() && searched > LONGEST_SEARCH {
                self.stopped = Some(Stopped::NotFound);
            }
        }
        Ok(())
    }

    /// Whether the lidar has found the robot on its map, and the navigation agrees. If the robot is to map on, it does so from then on.
    fn is_found(&mut self, view: &View) -> bool {
        let is_found = self
            .finder
            .located()
            .is_some_and(|located| agree(&located.pose, &view.pose));
        if is_found {
            self.finder.notice_found();
        }
        is_found
    }

    /// Drives to `goal` by its own map, until it is there or gives up. `None` if the whole drive is over before that.
    fn go_to(&mut self, goal: Vector2<f64>, guide: &mut Guide) -> Result<Option<GoalSummary>, DriveError> {
        guide
            .go_to(goal, None)
            .map_err(|source| DriveError::Goal { goal, source })?;
        let mut progress = Progress::Waiting;
        let mut corrections = self.finder.corrections();
        while !matches!(progress, Progress::Arrived | Progress::GaveUp(_)) {
            if self.stopped.is_some() {
                self.record_no_way(guide)?;
                return Ok(None);
            }
            let Some(view) = self.steer_by(progress.speeds())? else {
                continue;
            };
            if self.finder.corrections() != corrections {
                corrections = self.finder.corrections();
                guide.renew_map(self.finder.map()?)?;
            }
            progress = guide.step(&view.points, &view.pose)?;
            self.record_way(guide, position(&view.pose))?;
        }
        self.record_no_way(guide)?;
        Ok(Some(GoalSummary {
            goal,
            gave_up: match progress {
                Progress::GaveUp(reason) => Some(reason),
                _ => None,
            },
            end: self.robot.now(),
            off: Length::new::<meter>((position(&self.robot.pose()) - goal).norm()),
        }))
    }

    /// A guide on its map, with the zones and lanes of `config`.
    fn guide(&mut self, config: &DriveConfig) -> Result<Guide, DriveError> {
        let guide = Guide::new(self.finder.map()?, tuning::guide(&config.route)?)?;
        Ok(guide.with_layers(layers(config)).with_lanes(config.lanes.clone()))
    }

    /// Drives to the goals, one after the other. It goes on to the next if it gives one up.
    fn go_to_all(&mut self, config: &DriveConfig) -> Result<Vec<GoalSummary>, DriveError> {
        let mut reached = Vec::new();
        if self.stopped.is_some() {
            return Ok(reached);
        }
        self.is_guarded = true;
        let mut guide = self.guide(config)?;
        for goal in &config.goals {
            let Some(summary) = self.go_to(*goal, &mut guide)? else {
                break;
            };
            reached.push(summary);
        }
        Ok(reached)
    }

    /// Goes on as somebody at the ground station wants, until the robot is disarmed again.
    fn obey(&mut self) -> Result<(), DriveError> {
        self.is_guarded = true;
        while self.stopped.is_none() {
            if let Some(view) = self.go_on()? {
                self.is_found(&view);
            }
        }
        let before = self.trouble();
        self.pilot.say_goodbye();
        for _ in 0..STEPS_OF_GOODBYE {
            self.go_on()?;
        }
        // The robot may still be disarmed as it should. That doesn't bring its lidar back.
        self.stopped = before.or_else(|| self.trouble());
        Ok(())
    }

    /// Why the robot stopped, unless that is what somebody asked for.
    fn trouble(&mut self) -> Option<Stopped> {
        let is_disarmed_well = self.pilot.has_ended_well();
        self.stopped
            .take()
            .filter(|stopped| !(is_disarmed_well && matches!(stopped, Stopped::Disarmed(_))))
    }

    /// Has the robot come to rest, and disarms it. If it doesn't within 30 s, that is why the drive has failed.
    fn land(&mut self) -> Result<(), DriveError> {
        let stopped = self.stopped.take();
        self.pilot.land();
        for _ in 0..STEPS_TO_LAND {
            if self.pilot.end().is_some() {
                break;
            }
            self.go_on()?;
        }
        // What stopped the drive before counts first. Only a robot that is still armed has failed now.
        self.stopped = stopped.or_else(|| self.pilot.end().is_none().then_some(Stopped::StillArmed));
        Ok(())
    }

    /// The least distance from the side of the robot to a wall, or to something else that it could touch, on its whole way.
    fn nearest(&self, config: &DriveConfig) -> Length {
        let scene = LidarRobot::scene_among(config.plan.clone(), &config.surroundings);
        let clearances = self.robot.way().map(|place| scene.clearance(&pose_at(place)));
        clearances.fold(Length::new::<meter>(f64::INFINITY), Length::min) - LidarRobot::radius()
    }

    /// What of the `surroundings` the robot touched first on its whole way. It is on a level floor, so the hills aren't there.
    fn touched(&self, surroundings: &Surroundings) -> Option<Touched> {
        self.robot
            .way()
            .find_map(|place| surroundings.solid_touched_by(&LidarRobot::body(), &pose_at(place), Length::default()))
    }
}

/// How long the way through these places is, which are in metres.
fn driven(places: &[Vector2<f64>]) -> Length {
    let steps = places.iter().zip(places.iter().skip(1));
    Length::new::<meter>(steps.map(|(from, to)| (to - from).norm()).sum())
}

/// A place of a round robot. Its heading makes no difference to what it touches.
fn pose_at(place: Vector2<f64>) -> PlanarPose {
    PlanarPose {
        north: Length::new::<meter>(place.x),
        east: Length::new::<meter>(place.y),
        heading: Angle::default(),
    }
}

/// Drives as `config` says, and writes the results. See the [module](self) for what these are.
///
/// The robot maps the building, or finds itself on the map that it has. Then it drives to its goals, one after the other. It goes on to
/// the next goal if it gives one up. With a tool to [cover](DriveConfig::cover) the floor, it then drives over all of it, unless
/// it gave up a goal: it wouldn't begin where it was told to. In the end it goes onto its [dock](DriveConfig::dock), if it has one,
/// also if it gave up a goal or a part of the floor: it has to get home.
///
/// # Errors
///
/// Returns a [`DriveError`] if the robot has to map and the floor plan has no way, if no goal is given or one is no place, if the robot
/// doesn't fit where a goal is, if a number can't be used, or if a file can't be read or written. Not if the robot gives up, stops or
/// touches something: see [`DriveSummary::is_success`].
///
/// # Examples
///
/// ```no_run
/// use brant_cli::config::{
///     ArmingConfig, DriveRouteConfig, FailsafeConfig, LocalizationConfig, ManoeuvresConfig, MappingConfig, Output,
/// };
/// use brant_cli::drive::{DriveConfig, DriveError, DriveStart, run};
/// use brant::world::{FloorPlan, LidarConfig, MotionSensors, Surroundings};
/// use strapdown::nalgebra::Vector2;
///
/// let summary = run(&DriveConfig {
///     plan: FloorPlan::office()?,
///     surroundings: Surroundings::default(),
///     origin: None,
///     start: DriveStart::EmptyMap,
///     goals: vec![Vector2::new(7.5, 9.5)],
///     zones: Vec::new(),
///     lanes: Vec::new(),
///     cover: None,
///     dock: None,
///     mavlink: None,
///     signals: None,
///     route: DriveRouteConfig::default(),
///     mapping: MappingConfig::default(),
///     localization: LocalizationConfig::default(),
///     manoeuvres: ManoeuvresConfig::default(),
///     arming: ArmingConfig::default(),
///     failsafe: FailsafeConfig::default(),
///     motion: MotionSensors::wheels(),
///     gnss_outage: None,
///     lidar: LidarConfig::small(),
///     seed: 1,
///     output: Output::new("target/drive".into()),
/// })?;
/// println!("{summary}");
/// # Ok::<(), DriveError>(())
/// ```
pub fn run(config: &DriveConfig) -> Result<DriveSummary, DriveError> {
    run_with(config, |_, seen| seen)
}

/// [`run`], with an [extension](crate::extension) that takes part. `table` is what the config file has for it, and
/// [`DriveFile::read_extended`] reads both.
///
/// # Errors
///
/// Those of [`run`]. It is also a [`DriveError::ExtensionSetting`] if the extension can't use its `table`, and a
/// [`DriveError::Extension`] if it can't go on.
pub fn run_extended(config: &DriveConfig, extension: &dyn Extension, table: Table) -> Result<DriveSummary, DriveError> {
    run_from(config, Sources::All, Some(&Guest { extension, table }))
}

/// Lets the `guest` begin, if there is one.
fn take_part(config: &DriveConfig, sources: Sources, guest: Option<&Guest<'_>>) -> Result<Participation, DriveError> {
    let Some(guest) = guest else {
        return Ok(Participation::default());
    };
    let start = RunStart {
        kind: RunKind::Drive,
        seed: config.seed,
        plane: config.plane(),
        has_errors: sources.has(ErrorSource::Extension),
    };
    let begun = Invited::new(guest, start).begin();
    begun.map_err(|(name, cause)| DriveError::ExtensionSetting { name, cause })
}

/// The same with `between` standing between the sensors of the robot and all that uses them.
///
/// It is called every 10 ms with the robot and what its sensors saw in that time, and what it returns takes the place of that. So it
/// can add something else that finds the robot: a [position](SensorSample::Position) and a [heading](SensorSample::Heading) in the
/// frame of the floor plan, such as those of a [`Locator::local`](brant::tags::Locator::local), from any source but [`MAP`]. If the plan
/// has an [origin](DriveConfig::origin) on the Earth, positions have to be on the Earth as well. The
/// navigation takes them in. It can also leave something out, to try what the robot does without its lidar.
///
/// # Errors
///
/// Those of [`run`].
pub fn run_with(
    config: &DriveConfig,
    mut between: impl FnMut(&LidarRobot, Vec<Seen>) -> Vec<Seen>,
) -> Result<DriveSummary, DriveError> {
    check(config)?;
    run_as(config, Sources::All, &mut between, Participation::default())
}

/// The drive with only the errors of these `sources`, in which a `guest` takes part.
pub(crate) fn run_from(
    config: &DriveConfig,
    sources: Sources,
    guest: Option<&Guest<'_>>,
) -> Result<DriveSummary, DriveError> {
    check(config)?;
    run_as(config, sources, &mut |_, seen| seen, take_part(config, sources, guest)?)
}

fn run_as<'a>(
    config: &DriveConfig,
    sources: Sources,
    between: &'a mut Between<'a>,
    participation: Participation,
) -> Result<DriveSummary, DriveError> {
    let mut drive = Drive::new(config, sources, between)?;
    drive.invite(participation)?;
    if config.mavlink.is_some() {
        drive.obey()?;
        return drive.finish(config, Way::default());
    }
    drive.stand()?;
    let is_mapping = config.start == DriveStart::EmptyMap;
    if is_mapping {
        drive.map(config.plan.way())?;
    } else {
        drive.is_guarded = true;
        drive.find_itself()?;
    }
    let (mapped, knows_rooms) = (drive.robot.now(), drive.stopped.is_none());
    let places_before = drive.robot.way().count();
    let goals = drive.go_to_all(config)?;
    let floor = match &config.cover {
        // It is somewhere else than where it was to begin.
        Some(sweep) if goals.iter().any(|goal| goal.gave_up.is_some()) => Some(FloorSummary::new(sweep.tool)),
        Some(sweep) if goals.len() == config.goals.len() => Some(drive.cover(config, sweep)?),
        _ => None,
    };
    let is_running = goals.len() == config.goals.len() && drive.stopped.is_none();
    let docked = match &config.dock {
        // Even if it gave something up. It has to get home, and the summary still says that not all is well.
        Some(dock) if is_running => drive.dock(config, dock)?,
        _ => None,
    };
    drive.land()?;
    let way = Way {
        mapped,
        knows_rooms,
        places_before,
        goals,
        floor,
        docked,
    };
    drive.finish(config, way)
}

/// How far the robot came with its goals.
#[derive(Default)]
struct Way {
    mapped: Micros,
    knows_rooms: bool,
    /// How many places it had been at when it set out for the first goal.
    places_before: usize,
    goals: Vec<GoalSummary>,
    floor: Option<FloorSummary>,
    docked: Option<DockSummary>,
}

impl Drive<'_> {
    /// Saves the map if the robot is making one.
    fn save_map(&mut self, folder: &Path) -> Result<(), DriveError> {
        if !self.finder.is_mapping() {
            return Ok(());
        }
        if let Some(record) = self.finder.record() {
            record.save(folder.join("map.record"))?;
        }
        let map = self.finder.map()?;
        // A robot whose lidar never said anything has nothing to save.
        if map.cells().next().is_some() {
            map.save(folder.join("map.yaml"))?;
        }
        Ok(())
    }

    /// Saves the map, and keeps it as it is from then on.
    fn keep_map(&mut self, folder: &Path) -> Result<(), DriveError> {
        self.save_map(folder)?;
        self.finder.keep_map()
    }

    /// Writes the results.
    fn finish(mut self, config: &DriveConfig, way: Way) -> Result<DriveSummary, DriveError> {
        self.save_map(&config.output.folder)?;
        let nearest = self.nearest(config);
        let touched = self.touched(&config.surroundings);
        let map = self.finder.map()?;
        let places: Vec<_> = self.robot.way().collect();
        let left = way.floor.as_ref().map_or(&[][..], |floor| &floor.left);
        let picture = picture::svg(map, places.split_at(way.places_before.min(places.len())), left, config);
        self.recorder.finish(&picture)?;
        Ok(DriveSummary {
            plan: config.plan.name().to_owned(),
            duration: self.robot.now(),
            mapped: way.mapped,
            knows_rooms: way.knows_rooms,
            is_commanded: config.mavlink.is_some(),
            had_map: config.start != DriveStart::EmptyMap,
            was_steered: !config.plan.way().is_empty(),
            has_gnss: config.motion.gnss.is_some(),
            goals: way.goals,
            floor: way.floor,
            has_dock: config.dock.is_some(),
            docked: way.docked,
            stopped: self.stopped,
            position_error: self.errors.position(),
            heading_error: self.errors.heading(),
            navigation_position_error: self.navigation_errors.position(),
            navigation_heading_error: self.navigation_errors.heading(),
            score: self.score.score(),
            guard: self.guarded,
            extension: self.participation.summary(),
            driven: driven(&places),
            nearest,
            touched,
        })
    }
}

/// What can be said to be wrong before anything drives.
pub(crate) fn check(config: &DriveConfig) -> Result<(), DriveError> {
    sensors::check_gnss(&config.motion, config.origin.is_some())?;
    outages(config)?;
    tuning::mapper(&config.mapping)?;
    tuning::localizer(&config.localization)?;
    tuning::manoeuvres(&config.manoeuvres)?;
    pilot::limits_of(config)?;
    if let Some(mavlink) = &config.mavlink {
        if !config.goals.is_empty() {
            return Err(DriveError::GoalsAndGroundStation);
        }
        if !config.zones.is_empty() {
            return Err(DriveError::ZonesAndGroundStation);
        }
        if !config.lanes.is_empty() {
            return Err(DriveError::LanesAndGroundStation);
        }
        if config.cover.is_some() {
            return Err(DriveError::CoverAndGroundStation);
        }
        if config.dock.is_some() {
            return Err(DriveError::DockAndGroundStation);
        }
        if config.route != DriveRouteConfig::default() {
            return Err(DriveError::RouteAndGroundStation);
        }
        return pilot::check_ground_station(mavlink, &config.plane());
    }
    let has_to_map = config.start == DriveStart::EmptyMap && config.route.unseen_ground == UnseenGround::Closed;
    if has_to_map && config.plan.way().is_empty() {
        return Err(DriveError::NoWay);
    }
    if config.goals.is_empty() && config.cover.is_none() && config.dock.is_none() {
        return Err(DriveError::NoGoal);
    }
    if config.cover.is_some() && !config.lanes.is_empty() {
        return Err(DriveError::CoverAndLanes);
    }
    let no_place = |goal: &&Vector2<f64>| goal.iter().any(|number| !number.is_finite());
    if let Some((number, goal)) = (1..).zip(&config.goals).find(|(_, goal)| no_place(goal)) {
        return Err(DriveError::GoalNotFinite { number, goal: *goal });
    }
    // A drive that stops while it maps would never get to use the settings, and wouldn't say that they are wrong.
    tuning::guide(&config.route).map(drop)
}

#[cfg(test)]
mod tests {
    use super::{
        Drive, DriveConfig, DriveError, DriveStart, LONGEST_MAPPING, Rule, SpeedTurn, Stopped, Zone, longest_mapping,
        run, run_with,
    };
    use crate::config::{
        ArmingConfig, DriveRouteConfig, FailsafeConfig, LocalizationConfig, ManoeuvresConfig, MappingConfig,
        MavlinkConfig, Output,
    };
    use crate::fly::Sources;
    use crate::person::{Person, stay};
    use brant::mavlink::mavlink::dialects::common::{MavCmd, MavFrame};
    use brant::world::{FloorPlan, LidarConfig, LidarRobot, MotionSensors, Seen, Surroundings, position};
    use std::cell::Cell;
    use std::fs;
    use strapdown::SensorSample;
    use strapdown::uom::si::f64::{AngularVelocity, Velocity};
    use strapdown::uom::si::length::centimeter;
    use strapdown::uom::si::velocity::meter_per_second;

    /// A robot in a cell, 1 m from the walls beside it and 2 m from the one ahead.
    fn in_a_cell(name: &str) -> DriveConfig {
        let plan = "name = \"cell\"\nstart = { north = 1.0, east = 1.0 }\n\
                    walls = [[[0.0, 0.0], [3.0, 0.0], [3.0, 2.0], [0.0, 2.0], [0.0, 0.0]]]";
        let folder = std::env::temp_dir().join(format!("brant_{name}_{}", std::process::id()));
        DriveConfig {
            plan: FloorPlan::from_toml(plan).unwrap(),
            surroundings: Surroundings::default(),
            origin: None,
            start: DriveStart::EmptyMap,
            goals: Vec::new(),
            zones: Vec::new(),
            lanes: Vec::new(),
            cover: None,
            dock: None,
            mavlink: None,
            route: DriveRouteConfig::default(),
            mapping: MappingConfig::default(),
            localization: LocalizationConfig::default(),
            manoeuvres: ManoeuvresConfig::default(),
            arming: ArmingConfig::default(),
            failsafe: FailsafeConfig::default(),
            motion: MotionSensors::wheels(),
            gnss_outage: None,
            lidar: LidarConfig::small(),
            seed: 1,
            signals: None,
            output: Output::new(folder),
        }
    }

    /// At 0.5 m/s, and with some seconds for each turn, a robot needs less than a quarter of it.
    #[test]
    fn the_time_to_map_is_generous_and_has_an_end() {
        for plan in [
            FloorPlan::office(),
            FloorPlan::corridor(),
            FloorPlan::ring(),
            FloorPlan::floor(),
        ] {
            let plan = plan.unwrap();
            let (mut place, mut seconds) = (position(&plan.start()), 0.0);
            for next in plan.way() {
                seconds += (next - place).norm() / 0.5 + 5.0;
                place = *next;
            }
            let longest = longest_mapping(&plan).as_seconds();
            assert!(longest > 4.0 * seconds, "{}: {longest} s, {seconds} s", plan.name());
        }
        for far in [1e6, 1e300] {
            let plan = FloorPlan::office().unwrap().with_way(vec![[far, 0.0].into()]).unwrap();
            assert_eq!(longest_mapping(&plan), LONGEST_MAPPING);
        }
    }

    /// Whoever steers sees nothing and wants straight on, and the commander does as it is told. A wall is 2 m ahead.
    #[test]
    fn a_stop_by_the_guard_reaches_the_wheels_whatever_the_autopilot_wants() {
        let config = in_a_cell("guarded_drive");
        let ahead = SpeedTurn {
            speed: Velocity::new::<meter_per_second>(0.5),
            turn_rate: AngularVelocity::default(),
        };
        let mut as_it_is = |_: &LidarRobot, seen| seen;
        let mut drive = Drive::new(&config, Sources::All, &mut as_it_is).unwrap();
        drive.stand().unwrap();
        drive.is_guarded = true;
        for _ in 0..1_000 {
            drive.steer(&ahead).unwrap();
        }
        let wanted = drive.pilot.wanted().speed.get::<meter_per_second>();
        assert!(wanted > 0.45, "the commander still wants {wanted} m/s");
        let allowed = drive.last_check();
        assert_eq!(allowed, SpeedTurn::default());
        let place = position(&drive.robot.pose());
        drive.steer(&ahead).unwrap();
        assert_eq!(position(&drive.robot.pose()), place);
        assert!(drive.robot.wheel_rates().left.value.abs() < 1e-9);
        let left = drive.nearest(&config).get::<centimeter>();
        assert!((3.0..15.0).contains(&left), "{left} cm");
        assert!(
            drive.guarded.stopped > 0 && place.x > 2.6,
            "{place}: {:?}",
            drive.guarded
        );
        drop(drive);
        fs::remove_dir_all(&config.output.folder).unwrap();
    }

    /// Its wheels say that it still rolls, so its commander never disarms it.
    #[test]
    fn a_robot_that_does_not_come_to_rest_has_not_ended_its_drive() {
        let config = in_a_cell("restless_drive");
        let rolls = Cell::new(false);
        let mut restless = |_: &LidarRobot, mut seen: Vec<Seen>| {
            for seen in &mut seen {
                if let Seen::Sensor(event) = seen
                    && let SensorSample::Odometry(odometry) = &mut event.sample
                    && let Some(forward) = &mut odometry.forward
                    && rolls.get()
                {
                    // To and fro, so that it doesn't get far.
                    let direction = if event.measured_at.0 / 500_000 % 2 == 0 {
                        0.3
                    } else {
                        -0.3
                    };
                    forward.value = Velocity::new::<meter_per_second>(direction);
                }
            }
            seen
        };
        let mut drive = Drive::new(&config, Sources::All, &mut restless).unwrap();
        drive.stand().unwrap();
        rolls.set(true);
        drive.land().unwrap();
        assert_eq!(drive.stopped, Some(Stopped::StillArmed));
        // Once it stands, all is well.
        rolls.set(false);
        drive.stopped = None;
        drive.land().unwrap();
        assert_eq!(drive.stopped, None);
        drop(drive);
        fs::remove_dir_all(&config.output.folder).unwrap();
    }

    /// A person arms the robot, rolls ahead until its collision guard stops it before the wall, and lets go. In the end it goes back to its
    /// start by itself.
    #[test]
    fn a_joystick_drives_the_robot_and_not_into_a_wall() {
        let mut config = in_a_cell("drive_by_hand");
        let (mut person, mavlink) = Person::new(stay(MavFrame::MAV_FRAME_LOCAL_NED), &MavlinkConfig::default());
        config.mavlink = Some(mavlink);
        let mut at_the_wall = 0.0;
        let mut let_go = 0.0;
        let mut end = 0.0;
        let summary = run_with(&config, |robot, seen| {
            person.answer();
            let now = robot.now();
            let place = position(&robot.pose());
            end = place.x;
            if !now.0.is_multiple_of(100_000) {
                return seen;
            }
            match now.0 / 100_000 {
                10 => person.command(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, 1.0),
                30 => person.command(MavCmd::MAV_CMD_DO_PAUSE_CONTINUE, 0.0),
                40..140 => person.hold_sticks([1_000, 0, 500, 0]),
                140 => at_the_wall = place.x,
                180 => let_go = place.x,
                181 => person.command(MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH, 0.0),
                _ => {}
            }
            seen
        })
        .unwrap();
        fs::remove_dir_all(&config.output.folder).unwrap();
        assert!(
            summary.is_success() && summary.is_commanded,
            "{summary} {:?}",
            person.texts
        );
        assert!((2.6..2.9).contains(&at_the_wall), "{at_the_wall}, {:?}", person.texts);
        assert!((let_go - at_the_wall).abs() < 0.05, "{at_the_wall} {let_go}");
        assert!((end - 1.0).abs() < 0.2, "{end}, {:?}", person.texts);
        assert!(
            summary.guard.stopped > 0 && summary.to_string().contains("A ground station"),
            "{summary}"
        );
    }

    /// Its lidar breaks while it is about to land, and then it is disarmed as it was told.
    #[test]
    fn a_lidar_that_fails_before_the_end_is_not_forgotten() {
        let mut config = in_a_cell("blind_at_the_end");
        let (mut person, mavlink) = Person::new(stay(MavFrame::MAV_FRAME_LOCAL_NED), &MavlinkConfig::default());
        config.mavlink = Some(mavlink);
        let summary = run_with(&config, |robot, mut seen| {
            person.answer();
            let now = robot.now().0;
            if now >= 4_000_000 {
                seen.retain(|seen| !matches!(seen, Seen::Scan(_)));
            }
            match now {
                1_000_000 => person.command(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, 1.0),
                13_500_000 => person.command(MavCmd::MAV_CMD_NAV_LAND, 0.0),
                _ => {}
            }
            seen
        });
        let summary = summary.unwrap();
        fs::remove_dir_all(&config.output.folder).unwrap();
        assert_eq!(summary.stopped, Some(Stopped::NoLidar), "{summary}");
    }

    /// The robot is steered, so nothing looks at them.
    #[test]
    fn a_ground_station_and_zones_do_not_go_together() {
        let mut config = in_a_cell("zones_by_hand");
        config.mavlink = Some(MavlinkConfig::default());
        let corners = [[0.1, 0.1], [0.5, 0.1], [0.5, 0.5]].map(Into::into).to_vec();
        config.zones = vec![Zone::new(corners, Rule::Closed).unwrap()];
        let error = run(&config).unwrap_err().to_string();
        assert!(error.contains("[[zone]]") && error.contains("fences"), "{error}");
    }

    /// The robot goes straight from place to place then, and nothing plans a way.
    #[test]
    fn a_ground_station_and_a_route_do_not_go_together() {
        let mut config = in_a_cell("route_by_hand");
        config.mavlink = Some(MavlinkConfig::default());
        config.route.speed_m_s = 0.3;
        let error = run(&config).unwrap_err().to_string();
        assert!(error.contains("[route]"), "{error}");
    }

    #[test]
    fn a_ground_station_and_goals_do_not_go_together() {
        let mut config = in_a_cell("two_masters");
        config.mavlink = Some(MavlinkConfig::default());
        config.goals = vec![[1.0, 1.0].into()];
        assert!(matches!(run(&config), Err(DriveError::GoalsAndGroundStation)));
        config.goals.clear();
        config.mavlink = Some(MavlinkConfig {
            speed: 0.0,
            ..MavlinkConfig::default()
        });
        let error = run(&config).unwrap_err().to_string();
        assert!(error.starts_with("[mavlink]: speed"), "{error}");
    }
}
