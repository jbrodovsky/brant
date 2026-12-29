//! A simulated x500 flies in a room that is nowhere on the Earth: by its lidar and a map, and again by AprilTags.

use std::error::Error;
use std::io::{Write, stdout};

use brant_devices::{PrintedTag, TagCamera, TagCameraConfig};
use brant_examples::figure::{Color, Corner, Figure};
use brant_examples::setup::{degrees, ins_config, meters, start_sigmas};
use brant_examples::x500::{SAMPLE, World, sensor_errors};
use brant_examples::{ExampleResult, wants_figure};
use brant_flight::orientate::vehicle::path::LineOfSight;
use brant_flight::regulate::geometric::AttitudeController;
use brant_flight::{
    Commander, CommanderConfig, CommanderStatus, Disarmed, Failsafe, LocalAlignment, LocalAlignmentConfig, LocalPose,
    Mission, MissionItem, Mode, MultirotorPilot, NavigationFrame, OutsideLimits, PathFollower, Request,
    indoor_health_limits, indoor_lost_limits, x500,
};
use brant_map::{Localizer, LocalizerConfig, Located, Mapper, MapperConfig, OccupancyGrid, PoseHistory, Whereabouts};
use brant_tags::{Camera, DetectorConfig, Locator, LocatorConfig, Mounting, Picture, Tag, find_tags};
use brant_world::{FloorPlan, Lean, Lidar, LidarConfig, LidarRobot, Scene, Seen, Wall, navigator};
use strapdown::nalgebra::{SVector, Vector2};
use strapdown::uom::si::angle::radian;
use strapdown::uom::si::angular_velocity::radian_per_second;
use strapdown::uom::si::f64::{Angle, AngularVelocity, Time};
use strapdown::uom::si::length::{centimeter, meter};
use strapdown::uom::si::time::hour;
use strapdown::uom::si::velocity::meter_per_second;
use strapdown::{
    BiasSigmas, Body, Estimator, LocalConfig, LocalNavigator, Ltp, Micros, NavError, PlanarPose, Plant, Position,
    RollPitchHeading, Rot, SensorEvent, SensorSample, SensorSource, SourceId, StartState, TangentPlane, Vec3,
};
use strapdown_physics::{
    Earth, Environment, FlightDynamics, Ground, Multirotor, RangeErrors, Seed, SensorErrors, SensorSuite, Simulator,
    SimulatorConfig, StartPlace, Wind,
};

const SEED: u64 = 1;
/// What says where the vehicle is.
const EYES: SourceId = SourceId(1);
/// The room is so long to the north and to the east, in metres. The origin of the frame is its south-west corner, on the floor.
const ROOM: [f64; 2] = [10.0, 8.0];
/// The vehicle stands here, in metres. It looks north.
const START: [f64; 2] = [3.0, 2.0];
/// How high its middle is while it stands.
const STANDING: f64 = 0.222;
/// The mission takes less than this.
const LONGEST: Micros = Micros(120_000_000);
/// The navigation gets a position from the lidar this often, which is from every second scan.
const BETWEEN_FIXES: Micros = Micros(200_000);
/// The camera takes five pictures a second, and each takes so long until the position is known.
const BETWEEN_PICTURES: Micros = Micros(200_000);
const LATENCY: Micros = Micros(50_000);
/// The lidar is so far above the middle of the vehicle, in metres.
const LIDAR_ABOVE: f64 = 0.1;

/// The lens of a cheap camera.
const LENS: TagCameraConfig = TagCameraConfig {
    size: [480, 360],
    focal_length: [300.0, 300.0],
    middle: [241.0, 178.0],
    distortion: [0.0; 5],
    blur: 0.7,
    noise: 3.0,
};

/// Where the vehicle is and how it is turned.
type Truth = (Vec3<Ltp, Position>, Rot<Body, Ltp>);

/// The walls, and three cupboards in the corners, without which nobody could tell the north from the south.
fn room() -> Result<FloorPlan, NavError> {
    let [north, east] = ROOM;
    let outlines: [&[[f64; 2]]; 4] = [
        &[[0.0, 0.0], [north, 0.0], [north, east], [0.0, east], [0.0, 0.0]],
        &[[0.0, 1.2], [0.6, 1.2], [0.6, 0.0]],
        &[[north, 7.0], [9.2, 7.0], [9.2, east]],
        &[[9.5, 0.0], [9.5, 0.9], [north, 0.9]],
    ];
    let walls = outlines.iter().flat_map(|corners| {
        let ends = corners.iter().skip(1);
        corners.iter().zip(ends).map(|(from, to)| Wall {
            from: Vector2::from(*from),
            to: Vector2::from(*to),
        })
    });
    let way = [[8.0, 2.0], [8.0, 6.0], [2.0, 6.0], [2.0, 2.0]];
    FloorPlan::new("room", stands_at(), walls.collect())?.with_way(way.map(Vector2::from).to_vec())
}

fn stands_at() -> PlanarPose {
    let [north, east] = START.map(meters);
    PlanarPose {
        north,
        east,
        ..PlanarPose::default()
    }
}

/// A robot drives through the room once with the same lidar, and leaves a map.
fn map() -> Result<OccupancyGrid, Box<dyn Error>> {
    let plan = room()?;
    let mut robot = LidarRobot::new(plan.clone(), LidarConfig::small(), Seed::single(SEED))?;
    let mut mapper = Mapper::new(&robot.pose(), MapperConfig::default())?;
    let mut wheels = navigator(robot.pose())?;
    let mut history = PoseHistory::new(Micros(500_000));
    for place in plan.way() {
        for seen in robot.drive_to(*place)? {
            match seen {
                Seen::Sensor(event) => {
                    wheels.handle(&event, &mut |_| {})?;
                    history.push(event.available_at, wheels.pose())?;
                }
                Seen::Scan(scan) => mapper.step(&scan.view(), |time| history.at(time).unwrap_or_default())?,
            }
        }
    }
    Ok(mapper.map()?.clone())
}

/// How the vehicle moved lately, for scans that take 0.1 s. The turns are those of the gyroscope and the speed is that of the
/// navigation, but where it is comes from neither: what finds it on the map mustn't be told that by itself.
struct Motion {
    pose: PlanarPose,
    history: PoseHistory,
}

impl Motion {
    // --8<-- [start:motion]
    fn follow(
        &mut self,
        now: Micros,
        events: &[SensorEvent],
        navigator: Option<&LocalNavigator>,
    ) -> Result<(), NavError> {
        let Some(solution) = navigator.map(Estimator::solution) else {
            return self.history.push(now, self.pose);
        };
        for event in events {
            let SensorSample::Imu(increment) = &event.sample else {
                continue;
            };
            let interval = increment.interval.as_time();
            let seconds = increment.interval.as_seconds();
            let velocity = solution.velocity.get::<meter_per_second>();
            let turn_rate = solution.attitude * (increment.angle / interval - solution.gyro_bias);
            self.pose.north += meters(velocity.x * seconds);
            self.pose.east += meters(velocity.y * seconds);
            self.pose.heading += Angle::new::<radian>(turn_rate.get::<radian_per_second>().z * seconds);
        }
        self.history.push(now, self.pose)
    }
    // --8<-- [end:motion]
}

/// A lidar on top of the vehicle, and what finds the vehicle on the map by its scans.
struct LidarEyes {
    scene: Scene,
    lidar: Lidar,
    localizer: Localizer,
    motion: Motion,
    /// Whether the scans have ever told that the vehicle is where it was told to be.
    is_sure: bool,
    last_fix: Option<Micros>,
}

impl LidarEyes {
    fn new() -> Result<Self, Box<dyn Error>> {
        // --8<-- [start:localizer]
        let config = LocalizerConfig {
            // The speed of the navigation is off by a few cm/s, which is more than wheels are.
            drift: meters(0.1),
            ..LocalizerConfig::default()
        };
        let mut localizer = Localizer::new(&map()?, config)?;
        localizer.start_at(&stands_at(), meters(0.05), degrees(2.0))?;
        // --8<-- [end:localizer]
        Ok(Self {
            scene: Scene::new(room()?),
            lidar: Lidar::new(LidarConfig::small(), Seed::single(SEED))?,
            localizer,
            motion: Motion {
                pose: PlanarPose::default(),
                history: PoseHistory::new(Micros(500_000)),
            },
            is_sure: false,
            last_fix: None,
        })
    }

    /// The lidar leans with the vehicle, so it sees the walls too far away, and sometimes the floor.
    fn look(&mut self, now: Micros, (place, attitude): Truth) -> Result<(), NavError> {
        let [north, east, down] = place.get::<meter>().into();
        let angles = attitude.roll_pitch_heading();
        let pose = PlanarPose {
            north: meters(north),
            east: meters(east),
            heading: angles.heading,
        };
        let lean = Lean {
            roll: angles.roll,
            pitch: angles.pitch,
            height: meters(LIDAR_ABOVE - down),
        };
        self.lidar.observe_leaning(now, &pose, &lean, &self.scene)
    }

    /// Where the scans have the vehicle. On the ground it hasn't moved yet, and only knows that they fit to where it was told to be.
    fn located(&mut self) -> Option<Located> {
        // --8<-- [start:located]
        match self.localizer.whereabouts() {
            Whereabouts::Found(located) => {
                self.is_sure = true;
                Some(located)
            }
            Whereabouts::Unsure(1) if !self.is_sure => self.localizer.guesses().next(),
            Whereabouts::Unsure(_) | Whereabouts::Lost => None,
        }
        // --8<-- [end:located]
    }

    fn events(&mut self, now: Micros) -> Result<Vec<SensorEvent>, Box<dyn Error>> {
        let mut events = Vec::new();
        while let Some(scan) = self.lidar.next_scan() {
            let scan = scan.view();
            let history = &self.motion.history;
            self.localizer
                .step(&scan, |time| history.at(time).unwrap_or_default())?;
            let measured_at = scan.beams().last().ok_or("an empty scan")?.time;
            let last = self.last_fix.and_then(|last| measured_at.since(last));
            if last.is_some_and(|since| since < BETWEEN_FIXES) {
                continue;
            }
            if let Some(located) = self.located() {
                self.last_fix = Some(measured_at);
                // --8<-- [start:samples]
                let samples = located.samples(&TangentPlane::local(), EYES);
                // --8<-- [end:samples]
                events.extend(samples.map(|sample| SensorEvent {
                    measured_at,
                    available_at: now,
                    sample,
                }));
            }
        }
        Ok(events)
    }
}

/// A camera that looks ahead, and what finds the vehicle by the tags in its pictures.
struct TagEyes {
    camera: TagCamera,
    printed: Vec<PrintedTag>,
    locator: Locator,
    /// Positions that are still being worked out.
    coming: Vec<SensorEvent>,
}

/// 10 cm ahead of the middle of the vehicle.
fn mounting() -> Mounting {
    Mounting {
        place: Vec3::forward_right_down::<meter>(0.1, 0.0, 0.02),
        turn: RollPitchHeading::default(),
    }
}

/// Three tags of 50 cm on each wall. The map says where they should be, and each hangs up to 1 cm beside that.
fn tags() -> Result<(Vec<PrintedTag>, Vec<Tag>), brant_tags::TagError> {
    let [north, east] = ROOM;
    let walls = [
        ([north, east / 2.0], [0.0, 1.0], 180.0),
        ([north / 2.0, east], [-1.0, 0.0], 270.0),
        ([0.0, east / 2.0], [0.0, -1.0], 0.0),
        ([north / 2.0, 0.0], [1.0, 0.0], 90.0),
    ];
    let (mut printed, mut known) = (Vec::new(), Vec::new());
    let mut number = 0_u16;
    for ([middle_north, middle_east], [right_north, right_east], faces) in walls {
        for (along, up) in [(-2.2, 1.2), (0.0, 2.2), (2.2, 1.4)] {
            let place = |off: f64| {
                Vec3::<Ltp, Position>::north_east_down::<meter>(
                    middle_north + right_north * (along + off),
                    middle_east + right_east * (along + off),
                    off - up,
                )
            };
            known.push(Tag::on_wall(number, meters(0.5), place(0.0), degrees(faces))?);
            printed.push(PrintedTag {
                number,
                size: meters(0.5),
                middle: place(0.01 * f64::from(number).sin()),
                right: [right_north, right_east, 0.0],
                down: [0.0, 0.0, 1.0],
            });
            number = number.saturating_add(1);
        }
    }
    Ok((printed, known))
}

impl TagEyes {
    fn new() -> Result<Self, Box<dyn Error>> {
        let (printed, known) = tags()?;
        let camera = Camera {
            size: LENS.size,
            focal_length: LENS.focal_length,
            middle: LENS.middle,
            distortion: LENS.distortion,
        };
        // --8<-- [start:locator]
        let locator = Locator::local(camera, mounting(), known, LocatorConfig::new(EYES))?;
        // --8<-- [end:locator]
        Ok(Self {
            camera: TagCamera::new(LENS, Seed::single(SEED)),
            printed,
            locator,
            coming: Vec::new(),
        })
    }

    fn look(&mut self, now: Micros, (place, attitude): Truth) -> Result<(), Box<dyn Error>> {
        if !now.0.is_multiple_of(BETWEEN_PICTURES.0) {
            return Ok(());
        }
        let pixels = self
            .camera
            .take(place + attitude * mounting().place, attitude, &self.printed);
        let seen = find_tags(&Picture::new(&pixels, 480, 360)?, &DetectorConfig::default());
        if let Ok(location) = self.locator.locate(&seen) {
            let available_at = Micros(now.0.saturating_add(LATENCY.0));
            self.coming.extend(location.events(now, available_at));
        }
        Ok(())
    }
}

/// What finds the vehicle in the room.
enum Eyes {
    Lidar(Box<LidarEyes>),
    Tags(Box<TagEyes>),
}

impl Eyes {
    fn look(&mut self, now: Micros, truth: Truth) -> Result<(), Box<dyn Error>> {
        match self {
            Self::Lidar(eyes) => Ok(eyes.look(now, truth)?),
            Self::Tags(eyes) => eyes.look(now, truth),
        }
    }

    /// What they have found by now.
    fn events(&mut self, now: Micros) -> Result<Vec<SensorEvent>, Box<dyn Error>> {
        match self {
            Self::Lidar(eyes) => eyes.events(now),
            Self::Tags(eyes) => Ok(eyes.coming.extract_if(.., |event| event.available_at <= now).collect()),
        }
    }

    /// Whether they find the vehicle without being told its start.
    const fn find_the_start(&self) -> bool {
        matches!(self, Self::Tags(_))
    }
}

/// It stands on the floor of a room with neither GNSS nor a magnetic field that is good for anything. A range finder looks down.
fn standing() -> Result<World, NavError> {
    let environment = Environment {
        earth: Earth::local(),
        wind: Wind::Calm,
        magnetic_field: Vec3::zeros(),
    };
    let [north, east] = START.map(meters);
    let dynamics = FlightDynamics::on_ground(
        Multirotor::x500()?,
        environment,
        Ground::grass(meters(0.0)),
        StartPlace::Local { north, east },
        degrees(0.0),
        SVector::zeros(),
        Micros(0),
    )?;
    let range = RangeErrors {
        noise: meters(0.02),
        bias: meters(0.01),
        bias_time_constant: Time::new::<hour>(1.0),
        limit: meters(8.0),
        interval: Micros(50_000),
        first_at: Micros(2_000),
        delay: Micros(20_000),
    };
    let sensors = SensorErrors {
        gnss: None,
        mag: None,
        range: Some(range),
        ..sensor_errors()
    };
    let sensors = SensorSuite::new(sensors, Seed::single(SEED))?;
    let off = [AngularVelocity::default(); 4];
    Simulator::new(dynamics, sensors, off, SimulatorConfig::default())
}

fn truth(world: &World) -> Truth {
    let (plane, state) = (TangentPlane::local(), world.state());
    (plane.to_local(&state.position), plane.axes().inverse() * state.attitude)
}

// --8<-- [start:alignment]
/// Finds out how the vehicle stands, and where: by the tags, or by what it is told.
fn alignment(finds_the_start: bool) -> Result<LocalAlignment, NavError> {
    let sigmas = start_sigmas();
    let biases = BiasSigmas {
        accel: sigmas.accel_bias,
        gyro: sigmas.gyro_bias,
        baro: sigmas.baro_bias,
        mag: sigmas.mag_bias,
    };
    let [north, east] = START;
    let pose = LocalPose {
        position: Vec3::north_east_down::<meter>(north, east, -STANDING),
        ..LocalPose::default()
    };
    let source = finds_the_start.then_some(EYES);
    LocalAlignment::new(LocalAlignmentConfig {
        position_from: source,
        heading_from: source,
        ..LocalAlignmentConfig::spatial(pose, &ins_config().noise, biases)
    })
}

/// The origin is on the floor, so that is the height that the range finder sees.
fn navigator_from(start: &StartState) -> Result<LocalNavigator, NavError> {
    LocalNavigator::new(LocalConfig::new(ins_config().noise), *start)
}
// --8<-- [end:alignment]

type MakeNavigator = fn(&StartState) -> Result<LocalNavigator, NavError>;
type RoomCommander = Commander<
    LocalNavigator,
    LineOfSight<f64>,
    AttitudeController<f64>,
    MultirotorPilot,
    MakeNavigator,
    LocalAlignment,
>;

/// On the heap, because it is large.
fn commander(finds_the_start: bool) -> Result<Box<RoomCommander>, Box<dyn Error>> {
    // --8<-- [start:commander]
    let config = CommanderConfig {
        frame: NavigationFrame::Local,
        actuators_off: [AngularVelocity::default(); 4],
        samples_per_command: 5,
        health_limits: indoor_health_limits(),
        lost_limits: indoor_lost_limits(),
        return_height: meters(1.5),
        outside: OutsideLimits {
            position: meters(0.02),
            ..OutsideLimits::default()
        },
    };
    let manoeuvres = x500::indoor_manoeuvres();
    let control = brant_flight::Multirotor::new(&x500::properties(), &x500::response())?;
    let commander = Commander::new(
        alignment(finds_the_start)?,
        navigator_from as MakeNavigator,
        PathFollower::new(x500::path_laws(manoeuvres.line_speed)?.line_of_sight),
        x500::geometric()?,
        MultirotorPilot::new(control, manoeuvres)?,
        config,
    );
    // --8<-- [end:commander]
    Ok(commander.map(Box::new)?)
}

/// Up to 1.5 m, round a rectangle, and down. The places count from where the vehicle starts.
fn mission() -> Result<Mission, Box<dyn Error>> {
    let height = meters(1.5);
    let corner = |[north, east]: [f64; 2]| MissionItem::Waypoint {
        north: meters(north),
        east: meters(east),
        height,
    };
    let [first, second, third, last] = CORNERS.map(corner);
    Ok(Mission::new(&[
        MissionItem::TakeOff { height },
        first,
        second,
        third,
        last,
        MissionItem::Land,
    ])?)
}

/// North and east of the start, in metres.
const CORNERS: [[f64; 2]; 4] = [[4.0, 0.0], [4.0, 4.0], [0.0, 4.0], [0.0, 0.0]];

/// How a flight went.
#[derive(Debug, Default)]
struct Flight {
    /// How far off the position of the navigation was in all three directions, in centimetres, over the time in seconds.
    errors: Vec<(f64, f64)>,
    /// Where the vehicle truly was, seen from its start: north, east and up in metres.
    way: Vec<[f64; 3]>,
    /// The first failsafe, and when that was.
    failsafe: Option<(f64, Failsafe)>,
    /// When it stood on the floor again, disarmed.
    ended: f64,
    /// What it did last.
    mode: Option<Mode>,
}

impl Flight {
    fn note(&mut self, world: &World, navigator: &LocalNavigator) {
        let position = world.state().position;
        let off = (navigator.solution().position - position).norm().get::<centimeter>();
        self.errors.push((world.time().as_seconds(), off));
        let [north, east, down] = position.get::<meter>().into();
        let [start_north, start_east] = START;
        self.way
            .push([north - start_north, east - start_east, -down - STANDING]);
    }

    /// The mean and the largest error, in centimetres.
    fn sizes(&self) -> [f64; 2] {
        let errors = self.errors.iter().map(|(_, error)| *error);
        let sum: f64 = errors.clone().sum();
        [sum / self.errors.len() as f64, errors.fold(0.0, f64::max)]
    }

    /// How far from its start it came down, in centimetres.
    fn lands(&self) -> f64 {
        self.way
            .last()
            .map_or(f64::NAN, |[north, east, _]| 100.0 * north.hypot(*east))
    }
}

/// Flies the mission by these `eyes`, which are shut at some time if `shut_at` says so.
fn fly(mut eyes: Eyes, shut_at: Option<Micros>) -> Result<Flight, Box<dyn Error>> {
    let mut world = standing()?;
    let mut commander = commander(eyes.find_the_start())?;
    commander.load(mission()?)?;
    let mut flight = Flight::default();
    while world.time() < LONGEST {
        let now = world.time();
        eyes.look(now, truth(&world))?;
        let mut events = eyes.events(now)?;
        if shut_at.is_some_and(|shut_at| now >= shut_at) {
            events.clear();
        }
        while let Some(event) = world.next()? {
            events.push(event);
        }
        let output = commander.step(now, &events, &mut |_report| {});
        if let Eyes::Lidar(eyes) = &mut eyes {
            eyes.motion.follow(now, &events, commander.estimator())?;
        }
        match &output.status {
            CommanderStatus::Disarmed(disarmed) if !flight.way.is_empty() => {
                if let Some(failure) = disarmed.failed {
                    return Err(failure.fault.into());
                }
                flight.ended = now.as_seconds();
                return Ok(flight);
            }
            CommanderStatus::Disarmed(Disarmed { ready: Ok(()), .. }) => commander.request(Request::Arm)?,
            CommanderStatus::Disarmed(_) => {}
            CommanderStatus::Armed(armed) => {
                flight.mode = Some(armed.stage.mode);
                let failsafe = armed.failsafe.map(|failsafe| (now.as_seconds(), failsafe));
                flight.failsafe = flight.failsafe.or(failsafe);
                flight.note(
                    &world,
                    commander.estimator().ok_or("an armed vehicle has an estimator")?,
                );
            }
        }
        world.command(&output.actuators)?;
        world.advance(Micros(now.0.saturating_add(SAMPLE.0)))?;
    }
    Err("the vehicle hasn't landed".into())
}

fn by_lidar() -> Result<Eyes, Box<dyn Error>> {
    Ok(Eyes::Lidar(Box::new(LidarEyes::new()?)))
}

fn by_tags() -> Result<Eyes, Box<dyn Error>> {
    Ok(Eyes::Tags(Box::new(TagEyes::new()?)))
}

/// Both are lost on the way to the second corner.
const SHUT_AT: Micros = Micros(25_000_000);

fn main() -> ExampleResult {
    let mut out = stdout().lock();
    let (lidar, tags) = (fly(by_lidar()?, None)?, fly(by_tags()?, None)?);
    writeln!(out, "how far off, in centimetres:   mean  worst  landing")?;
    for (words, flight) in [("by a lidar and a map", &lidar), ("by tags", &tags)] {
        let [mean, worst] = flight.sizes();
        writeln!(out, "  {words:26}{mean:7.1}{worst:7.1}{:9.1}", flight.lands())?;
    }
    let lost = fly(by_lidar()?, Some(SHUT_AT))?;
    let (at, failsafe) = lost.failsafe.ok_or("nothing happened without the lidar")?;
    let since = |seconds: f64| seconds - SHUT_AT.as_seconds();
    writeln!(out, "without the lidar from {:.0} s on:", SHUT_AT.as_seconds())?;
    writeln!(out, "  after {:.1} s: {failsafe}, so it comes down", since(at))?;
    writeln!(out, "  after {:.1} s: it stands on the floor", since(lost.ended))?;
    if wants_figure() {
        let figure = Figure::new("time (s)", "error of the position (cm)")
            .legend(Corner::UpperRight)
            .line("by a lidar and a map", Color::Blue, lidar.errors)
            .line("by tags", Color::Orange, tags.errors);
        writeln!(out, "wrote {}", figure.save("indoors")?.display())?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// It has passed all corners, never came near a wall, and landed where it started.
    fn assert_flew_its_mission(flight: &Flight) {
        assert_eq!(flight.failsafe, None);
        assert_eq!(flight.mode, Some(Mode::Land));
        for [north, east] in CORNERS {
            let ways = flight
                .way
                .iter()
                .map(|[at_north, at_east, up]| (at_north - north).hypot(at_east - east).hypot(up - 1.5));
            let nearest = ways.fold(f64::INFINITY, f64::min);
            assert!(nearest < 0.25, "{nearest} m from {north}, {east}");
        }
        assert!(flight.lands() < 20.0, "{} cm", flight.lands());
        let [_, worst] = flight.sizes();
        assert!(worst < 25.0, "{worst} cm");
    }

    #[test]
    fn it_flies_a_mission_by_real_scans_of_a_lidar_that_leans() {
        assert_flew_its_mission(&fly(by_lidar().unwrap(), None).unwrap());
    }

    /// It isn't told where it starts.
    #[test]
    fn it_flies_a_mission_by_real_pictures_of_tags() {
        assert_flew_its_mission(&fly(by_tags().unwrap(), None).unwrap());
    }

    #[test]
    fn it_comes_down_when_it_sees_nothing_any_more() {
        for eyes in [by_lidar().unwrap(), by_tags().unwrap()] {
            let flight = fly(eyes, Some(SHUT_AT)).unwrap();
            let (at, failsafe) = flight.failsafe.unwrap();
            assert!(matches!(failsafe, Failsafe::NavigationLost(_)), "{failsafe}");
            assert_eq!(flight.mode, Some(Mode::Descend));
            let [fails, ends] = [at, flight.ended].map(|seconds| seconds - SHUT_AT.as_seconds());
            assert!((5.0..12.0).contains(&fails) && ends < 18.0, "{fails} s, {ends} s");
        }
    }
}
