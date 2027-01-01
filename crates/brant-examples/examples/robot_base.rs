//! A robot base finds the size of its wheels on a test drive, maps an office and drives through it. All that the program knows
//! comes from the bytes of the base and of a lidar, and all that it does are bytes.

use std::io::{Write, stdout};

use brant::devices::{BadLine, Faults};
use brant::map::{LaserScan, Mapper, MapperConfig, PoseHistory, ScanPoints};
use brant::route::{Guide, GuideConfig, Progress, Speeds};
use brant::world::{FloorPlan, LidarConfig, LidarRobot, Seen, WHEELS, navigator, position};
use brant_drivers::create2::{BaseReport, Create2, TICKS_PER_TURN, wheel_radius};
use brant_drivers::ld19::Ld19;
use brant_drivers::lidar::{Turn, Turns};
use brant_drivers::wheels::TestDrive;
use brant_examples::figure::{Color, Corner, Figure};
use brant_examples::{ExampleResult, wants_figure};
use strapdown::nalgebra::{Rotation2, Vector2};
use strapdown::uom::si::angle::{degree, radian, revolution};
use strapdown::uom::si::angular_velocity::radian_per_second;
use strapdown::uom::si::f64::{Angle, AngularVelocity, Length, Velocity};
use strapdown::uom::si::length::{centimeter, meter, millimeter};
use strapdown::uom::si::velocity::meter_per_second;
use strapdown::{
    DifferentialDrive, EncoderConfig, Estimator, Micros, PlanarNavigator, PlanarPose, SensorEvent, SensorSample,
    WheelEncoders, WheelTicks,
};
use strapdown_physics::Seed;

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

/// The base fits into a circle of this radius, in centimetres.
const RADIUS: f64 = 17.5;

/// A place in each of the six rooms, north and east in metres.
const ROOMS: [[f64; 2]; 6] = [[3.0, 2.5], [3.7, 8.0], [3.0, 13.5], [8.0, 12.5], [7.5, 9.5], [8.0, 3.5]];

/// The simulated robot, with a line to its base and one from its lidar. Its wheels are a little smaller than the manual says and
/// a little further apart than one would measure.
struct World {
    robot: LidarRobot,
    base: brant::devices::Create2,
    lidar: brant::devices::Ld19,
    base_line: BadLine,
    lidar_line: BadLine,
}

impl World {
    fn new() -> Result<Self> {
        let wheels = DifferentialDrive::new(Length::new::<millimeter>(35.6), Length::new::<millimeter>(238.0))?;
        let faults = Faults {
            flipped: 1e-4,
            lost: 1e-4,
            longest_delay: Micros(8_000),
        };
        Ok(Self {
            robot: LidarRobot::with_wheels(FloorPlan::office()?, wheels, LidarConfig::ld19(), Seed::single(1))?,
            base: brant::devices::Create2::new(),
            lidar: brant::devices::Ld19::new(),
            base_line: BadLine::new(faults, Seed::single(1)),
            lidar_line: BadLine::new(faults, Seed::single(2)),
        })
    }

    /// Goes on for 10 ms, and gives what came from the base and from the lidar.
    fn tick(&mut self, requests: &[u8]) -> Result<[Vec<(Micros, u8)>; 2]> {
        self.base.receive(requests);
        let seen = self.robot.tick(&self.base.wheel_rates())?;
        let with_time = |sent: brant::devices::Sent| sent.bytes.into_iter().map(move |byte| (sent.at, byte));
        let from_base = self.base.advance(self.robot.now(), self.robot.wheel_rates());
        let from_base = from_base.iter().map(|sent| self.base_line.pass(sent));
        let from_base = from_base.flat_map(with_time).collect();
        let scans = seen.iter().filter_map(|seen| match seen {
            Seen::Scan(scan) => Some(scan),
            Seen::Sensor(_) => None,
        });
        let from_lidar = scans.flat_map(|scan| self.lidar.see(&scan.view())).collect::<Vec<_>>();
        let from_lidar = from_lidar.iter().map(|sent| self.lidar_line.pass(sent));
        Ok([from_base, from_lidar.flat_map(with_time).collect()])
    }
}

// --8<-- [start:odometry]
/// What makes odometry of the counts of the base.
struct Odometry {
    wheels: DifferentialDrive,
    encoders: Option<WheelEncoders>,
    last: Micros,
}

impl Odometry {
    const fn new(wheels: DifferentialDrive) -> Self {
        Self {
            wheels,
            encoders: None,
            last: Micros(0),
        }
    }

    fn step(&mut self, report: &BaseReport) -> Result<Option<SensorEvent>> {
        let dt = report.measured_at.since(self.last).unwrap_or(Micros(0));
        self.last = report.measured_at;
        if let Some(encoders) = self.encoders.as_mut().filter(|_| !report.is_new_count) {
            if dt == Micros(0) {
                // It came at once with the one before. The next one has its counts too.
                return Ok(None);
            }
            return Ok(Some(SensorEvent {
                measured_at: report.measured_at,
                available_at: report.measured_at,
                sample: SensorSample::Odometry(encoders.step(report.ticks, dt)?),
            }));
        }
        let config = EncoderConfig {
            source: WHEELS,
            drive: self.wheels,
            ticks_per_turn: TICKS_PER_TURN,
            slip: Length::new::<millimeter>(5.0),
            turn: Angle::new::<degree>(3.0),
            sideways: Velocity::new::<meter_per_second>(0.01),
        };
        self.encoders = Some(WheelEncoders::new(config, report.ticks)?);
        Ok(None)
    }
}
// --8<-- [end:odometry]

/// The program on the robot's computer.
struct Program {
    base: Create2,
    lidar: Ld19,
    turns: Turns,
    ticks: WheelTicks,
    odometry: Odometry,
    navigator: PlanarNavigator,
    history: PoseHistory,
    mapper: Mapper,
    /// The points of the last scan, until somebody takes them.
    points: Option<ScanPoints>,
    reports: Vec<BaseReport>,
}

fn as_scan<'a>(turn: &Turn<'a>) -> LaserScan<'a> {
    LaserScan {
        started_at: turn.started_at,
        duration: turn.duration,
        first_angle: turn.first_angle,
        angle_step: turn.angle_step,
        smallest_range: Length::new::<centimeter>(2.0),
        largest_range: Length::new::<meter>(12.0),
        ranges: turn.ranges,
    }
}

impl Program {
    fn new(wheels: DifferentialDrive, start: &PlanarPose) -> Result<Self> {
        Ok(Self {
            base: Create2::new(wheels),
            lidar: Ld19::new(),
            turns: Turns::new(),
            ticks: WheelTicks::default(),
            odometry: Odometry::new(wheels),
            navigator: navigator(PlanarPose::default())?,
            history: PoseHistory::new(Micros(500_000)),
            mapper: Mapper::new(start, MapperConfig::default())?,
            points: None,
            reports: Vec::new(),
        })
    }

    // --8<-- [start:tick]
    /// Asks the base for these speeds, and reads what the base and the lidar say.
    fn tick(&mut self, world: &mut World, speeds: Option<Speeds>) -> Result<()> {
        let now = world.robot.now();
        let mut requests = Vec::new();
        self.base.keep_up(now, &mut requests);
        if let Some(speeds) = speeds {
            self.base.drive(speeds.forward, speeds.turn_rate, now, &mut requests);
        }
        let [from_base, from_lidar] = world.tick(&requests)?;
        for (at, byte) in from_base {
            let Some(report) = self.base.receive(byte, at) else {
                continue;
            };
            self.ticks = report.ticks;
            self.reports.push(report);
            if let Some(event) = self.odometry.step(&report)? {
                self.navigator.handle(&event, &mut |_| {})?;
                self.history.push(event.available_at, self.navigator.pose())?;
            }
        }
        // --8<-- [end:tick]
        for (at, byte) in from_lidar {
            let Some(packet) = self.lidar.receive(byte, at) else {
                continue;
            };
            for point in &packet.points {
                if let Some(turn) = self.turns.add(point) {
                    let scan = as_scan(&turn);
                    let pose_at = |time| self.history.at(time).unwrap_or_default();
                    self.mapper.step(&scan, pose_at)?;
                    self.points = Some(ScanPoints::straighten(&scan, &PlanarPose::default(), pose_at)?);
                }
            }
        }
        Ok(())
    }

    fn run(&mut self, world: &mut World, speeds: Speeds, ticks: usize) -> Result<()> {
        (0..ticks).try_for_each(|_| self.tick(world, Some(speeds)))
    }

    /// Drives towards a place until it is there, by what the program believes.
    fn head_for(&mut self, world: &mut World, place: Vector2<f64>) -> Result<()> {
        loop {
            let pose = self.mapper.pose();
            let way = place - position(&pose);
            if way.norm() < 0.1 {
                return Ok(());
            }
            let way = Rotation2::new(-pose.heading.get::<radian>()) * way;
            let angle = way.y.atan2(way.x);
            let speeds = speeds(0.35 * (1.0 - angle.abs()).max(0.0), (2.0 * angle).clamp(-0.8, 0.8));
            self.tick(world, Some(speeds))?;
        }
    }
}

fn speeds(forward: f64, turn_rate: f64) -> Speeds {
    Speeds {
        forward: Velocity::new::<meter_per_second>(forward),
        turn_rate: AngularVelocity::new::<radian_per_second>(turn_rate),
    }
}

/// How far the counters went from one to the other.
const fn between(before: WheelTicks, after: WheelTicks) -> WheelTicks {
    WheelTicks {
        left: after.left.wrapping_sub(before.left),
        right: after.right.wrapping_sub(before.right),
    }
}

/// Drives straight ahead and back, and turns on the spot. The one who measures reads a tape to 3 mm, and sees the angle to a
/// degree.
fn test_drive(world: &mut World, program: &mut Program) -> Result<TestDrive> {
    program.run(world, Speeds::default(), 50)?;
    let (before, from) = (program.ticks, world.robot.pose());
    program.run(world, speeds(0.25, 0.0), 600)?;
    program.run(world, Speeds::default(), 100)?;
    let straight = between(before, program.ticks);
    let distance = (position(&world.robot.pose()) - position(&from)).norm() + 0.003;
    program.run(world, speeds(-0.25, 0.0), 600)?;
    program.run(world, Speeds::default(), 100)?;
    let (before, from) = (program.ticks, world.robot.pose().heading);
    program.run(world, speeds(0.0, 1.0), 3_142)?;
    program.run(world, Speeds::default(), 100)?;
    Ok(TestDrive {
        ticks_per_turn: TICKS_PER_TURN,
        straight,
        distance: Length::new::<meter>(distance),
        spin: between(before, program.ticks),
        turned: world.robot.pose().heading - from + Angle::new::<degree>(1.0),
    })
}

/// Where the robot would be by its wheels alone, if they had this size.
fn by_wheels(wheels: DifferentialDrive, reports: &[BaseReport], start: &PlanarPose) -> Result<Vec<Vector2<f64>>> {
    let mut odometry = Odometry::new(wheels);
    let mut navigator = navigator(*start)?;
    let mut way = Vec::new();
    for report in reports {
        if let Some(event) = odometry.step(report)? {
            navigator.handle(&event, &mut |_| {})?;
            way.push(position(&navigator.pose()));
        }
    }
    Ok(way)
}

/// Drives to a room, and says how it ended and whether the robot touched something.
fn drive_to(
    room: Vector2<f64>,
    world: &mut World,
    program: &mut Program,
    guide: &mut Guide,
) -> Result<(Progress, bool)> {
    guide.go_to(room, None)?;
    let (mut progress, mut touched) = (Progress::Waiting, false);
    let mut corrections = program.mapper.corrections();
    while !matches!(progress, Progress::Arrived | Progress::GaveUp(_)) {
        program.tick(world, Some(progress.speeds()))?;
        if let Some(points) = program.points.take() {
            if program.mapper.corrections() != corrections {
                corrections = program.mapper.corrections();
                guide.renew_map(program.mapper.map()?)?;
            }
            progress = guide.step(&points, &program.mapper.pose())?;
        }
        let radius = Length::new::<centimeter>(RADIUS);
        touched |= world.robot.scene().is_touched_by(radius, &world.robot.pose())?;
    }
    Ok((progress, touched))
}

/// Lets the program ask for a speed, and then for nothing more. It gives how far the robot still went, in metres.
fn fall_silent(world: &mut World, program: &mut Program) -> Result<f64> {
    program.run(world, speeds(0.3, 0.0), 100)?;
    let from = position(&world.robot.pose());
    (0..300).try_for_each(|_| program.tick(world, None))?;
    Ok((position(&world.robot.pose()) - from).norm())
}

/// Finds the wheels with a test drive, for a program that was told the `stated` ones.
fn find_wheels(stated: DifferentialDrive, start: &PlanarPose, out: &mut impl Write) -> Result<DifferentialDrive> {
    let mut world = World::new()?;
    let test_drive = test_drive(&mut world, &mut Program::new(stated, start)?)?;
    let [distance, turned] = [
        test_drive.distance.get::<meter>(),
        test_drive.turned.get::<revolution>(),
    ];
    writeln!(out, "test drive: {distance:.2} m and {turned:.1} turns")?;
    Ok(test_drive.wheels()?)
}

fn main() -> ExampleResult {
    let mut out = stdout().lock();
    let start = FloorPlan::office()?.start();

    let stated = DifferentialDrive::new(wheel_radius(), Length::new::<millimeter>(235.0))?;
    let found = find_wheels(stated, &start, &mut out)?;

    let mut world = World::new()?;
    let mut program = Program::new(found, &start)?;
    program.run(&mut world, Speeds::default(), 50)?;
    for place in FloorPlan::office()?.way() {
        program.head_for(&mut world, *place)?;
    }
    writeln!(out, "mapped the office in {:.0} s", world.robot.now().as_seconds())?;
    writeln!(out, "How far off the robot was then, in centimetres:")?;
    let truth = position(&world.robot.pose());
    let from_manual = by_wheels(stated, &program.reports, &start)?;
    let from_test_drive = by_wheels(found, &program.reports, &start)?;
    let off = |place: Vector2<f64>| 100.0 * (place - truth).norm();
    let end = |way: &[Vector2<f64>]| way.last().copied().map_or(f64::NAN, off);
    writeln!(
        out,
        "{:>36}{:>8.0}",
        "by new wheels, as in the manual",
        end(&from_manual)
    )?;
    writeln!(
        out,
        "{:>36}{:>8.0}",
        "by wheels from the test drive",
        end(&from_test_drive)
    )?;
    writeln!(
        out,
        "{:>36}{:>8.0}",
        "with the lidar too",
        off(position(&program.mapper.pose()))
    )?;
    let toured: Vec<_> = world.robot.way().collect();

    let config = GuideConfig {
        speed: Velocity::new::<meter_per_second>(0.35),
        ..GuideConfig::new(Length::new::<centimeter>(RADIUS))
    };
    let mut guide = Guide::new(program.mapper.map()?, config)?;
    for room in ROOMS.map(Vector2::from) {
        let (progress, touched) = drive_to(room, &mut world, &mut program, &mut guide)?;
        let arrived = if progress == Progress::Arrived {
            "arrived"
        } else {
            "gave up"
        };
        let touched = if touched { "something" } else { "nothing" };
        writeln!(
            out,
            "{:4.0} s: {arrived}, {:.0} cm from the goal, touched {touched}",
            world.robot.now().as_seconds(),
            100.0 * (position(&world.robot.pose()) - room).norm(),
        )?;
    }
    writeln!(
        out,
        "at 0.3 m/s the program fell silent: the base stopped after {:.0} cm",
        100.0 * fall_silent(&mut world, &mut program)?
    )?;
    if wants_figure() {
        let figure = figure(&toured, &from_manual, &from_test_drive)?;
        writeln!(out, "wrote {}", figure.save("robot_base")?.display())?;
    }
    Ok(())
}

fn figure(truth: &[Vector2<f64>], manual: &[Vector2<f64>], test_drive: &[Vector2<f64>]) -> Result<Figure> {
    let drawn = |way: &[Vector2<f64>]| -> Vec<_> { way.iter().step_by(20).map(|place| (place.y, place.x)).collect() };
    let plan = FloorPlan::office()?;
    let figure = Figure::new("east (m)", "north (m)")
        .equal_axes()
        .legend(Corner::LowerRight)
        .line("where it was", Color::Grey, drawn(truth))
        .line("by the manual", Color::Orange, drawn(manual))
        .line("after the test drive", Color::Blue, drawn(test_drive));
    Ok(plan.walls().iter().fold(figure, |figure, wall| {
        figure.line("", Color::Grey, [(wall.from.y, wall.from.x), (wall.to.y, wall.to.x)])
    }))
}
