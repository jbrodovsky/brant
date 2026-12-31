//! Whole recordings of simulated devices that send the same bytes as real ones, in simulated time.

use std::cell::RefCell;
use std::collections::VecDeque;
use std::fs;
use std::io::ErrorKind;
use std::net::{Ipv4Addr, SocketAddr, UdpSocket};
use std::path::{Path, PathBuf};
use std::rc::Rc;

use brant_devices::{Icm42688, ImuBus, ImuMotion, OptiTrack, OptiTrackConfig, Truth, UBlox, UpAxis};
use brant_logs::read_events;
use rand_chacha::ChaCha8Rng;
use rand_core::SeedableRng;
use rand_distr::{Distribution, StandardNormal};
use strapdown::nalgebra::Vector3;
use strapdown::uom::si::angle::degree;
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length::meter;
use strapdown::uom::si::velocity::meter_per_second;
use strapdown::{
    Covariance, Estimator, FixVelocity, Geodetic, GnssFix, LatitudeLongitude, Micros, RollPitchHeading, Rot,
    SensorEvent, SensorSample, SensorSource, Vec3,
};
use strapdown_cli::log::{LogItem, LogReader};
use strapdown_cli::replay::AnyIns;
use strapdown_physics::Seed;

use super::devices::{Devices, Line};
use super::navigator::Navigator;
use super::{RecordError, RecordSummary, run};
use crate::config::{RecordConfig, StartHeadingConfig};

const BAUD_RATE: u32 = 38_400;

/// What gravity is at 45 degrees north, in m/s^2.
const GRAVITY: f64 = 9.8062;

const FILE: &str = "
    [gnss]
    port = '/dev/ttyUSB0'
    baud_rate = 38400

    [imu]
    bus = '/dev/spidev0.0'
    x_axis = 'forward'
    y_axis = 'left'
";

/// A car on a plane, whose speed and turns are given.
struct Car {
    /// The speed in m/s that it goes up or down to, and the rate of turn to the right in rad/s, from these seconds on.
    plan: Vec<(f64, f64, f64)>,
    time: f64,
    north: f64,
    east: f64,
    speed: f64,
    heading: f64,
    noise: ChaCha8Rng,
}

impl Car {
    fn new(plan: &[(f64, f64, f64)]) -> Self {
        Self {
            plan: plan.to_vec(),
            time: 0.0,
            north: 0.0,
            east: 0.0,
            speed: 0.0,
            heading: 70_f64.to_radians(),
            noise: ChaCha8Rng::seed_from_u64(1),
        }
    }

    /// Goes on until `time`, and gives what the chip measures. Its axes are forward, left and up.
    fn drive(&mut self, time: f64) -> ImuMotion {
        let interval = time - self.time;
        self.time = time;
        let step = self.plan.iter().rev().find(|(from, ..)| *from <= time);
        let (goal, turn) = step.map_or((0.0, 0.0), |(_, goal, turn)| (*goal, *turn));
        let faster = (goal - self.speed).clamp(-2.0 * interval, 2.0 * interval);
        self.speed += faster;
        self.heading += turn * interval;
        self.north += self.speed * self.heading.cos() * interval;
        self.east += self.speed * self.heading.sin() * interval;
        let mut noise = |deviation: f64| {
            let [x, y, z]: [f64; 3] = std::array::from_fn(|_| StandardNormal.sample(&mut self.noise));
            Vector3::new(x, y, z) * deviation
        };
        // Of a good chip of this kind, at 1000 samples per second.
        let (force, rate) = (noise(0.015), noise(1.1e-3));
        ImuMotion {
            specific_force: Vector3::new(faster / interval, -self.speed * turn, GRAVITY) + force,
            turn_rate: Vector3::new(0.0, 0.0, -turn) + rate,
        }
    }

    fn fix(&self) -> GnssFix {
        let start = Geodetic::new(
            LatitudeLongitude {
                latitude: Angle::new::<degree>(45.0),
                longitude: Angle::new::<degree>(10.0),
            },
            Length::new::<meter>(0.0),
        )
        .unwrap();
        let way = Vec3::north_east_down::<meter>(self.north, self.east, 0.0);
        let velocity = Vec3::north_east_down::<meter_per_second>(
            self.speed * self.heading.cos(),
            self.speed * self.heading.sin(),
            0.0,
        );
        GnssFix {
            position: start.to_ecef() + start.ned_to_ecef() * way,
            position_covariance: Covariance::from_standard_deviations::<meter>([1.0, 1.0, 2.0]),
            has_height: true,
            velocity: FixVelocity::Full {
                velocity: start.ned_to_ecef() * velocity,
                covariance: Covariance::from_standard_deviations::<meter_per_second>([0.1; 3]),
            },
        }
    }
}

/// The car with its two devices. The chip's bus is also the clock.
struct World {
    car: Car,
    chip: Rc<RefCell<Icm42688>>,
    receiver: UBlox,
    on_the_way: VecDeque<(Micros, Vec<u8>)>,
    /// Between these seconds, the cable of the receiver is out, or that of the chip.
    unplugged: Option<[f64; 2]>,
    disconnected: Option<[f64; 2]>,
}

impl World {
    fn new(plan: &[(f64, f64, f64)]) -> Self {
        Self {
            car: Car::new(plan),
            chip: Rc::new(RefCell::new(Icm42688::new(0.01))),
            receiver: UBlox::new(BAUD_RATE, Micros(50_000)),
            on_the_way: VecDeque::new(),
            unplugged: None,
            disconnected: None,
        }
    }

    /// One that has had its power for a while.
    fn started(plan: &[(f64, f64, f64)]) -> Self {
        let mut world = Self::new(plan);
        world.go_on();
        world
    }

    fn is_within(&self, times: Option<[f64; 2]>) -> bool {
        let now = self.chip.borrow().now().as_seconds();
        times.is_some_and(|[from, to]| (from..to).contains(&now))
    }

    /// Lets 4 ms pass.
    fn go_on(&mut self) {
        let now = Micros(self.chip.borrow().now().0.saturating_add(4_000));
        let is_connected = !self.is_within(self.disconnected);
        self.chip.borrow_mut().connect(is_connected);
        let car = &mut self.car;
        self.chip.borrow_mut().run(now, |time| car.drive(time));
        if let Some(sent) = self.receiver.measure(now, Some(&self.car.fix())) {
            self.on_the_way.push_back((sent.at, sent.bytes));
        }
    }
}

struct Cable {
    world: Rc<RefCell<World>>,
    is_out: bool,
}

impl Line for Cable {
    fn read<'a>(&mut self, buffer: &'a mut [u8]) -> &'a [u8] {
        let mut world = self.world.borrow_mut();
        world.go_on();
        let now = world.chip.borrow().now();
        self.is_out = world.is_within(world.unplugged);
        if world.on_the_way.front().is_none_or(|(at, _)| *at > now) {
            return &[];
        }
        let (_, bytes) = world.on_the_way.pop_front().unwrap();
        if self.is_out {
            // It gets its power from there too.
            world.receiver.restart();
            return &[];
        }
        buffer[..bytes.len()].copy_from_slice(&bytes);
        &buffer[..bytes.len()]
    }

    fn write(&mut self, bytes: &[u8]) {
        let mut world = self.world.borrow_mut();
        if !self.is_out {
            let answer = world.receiver.receive(bytes);
            let now = world.chip.borrow().now();
            world.on_the_way.push_front((now, answer));
        }
    }

    fn problem(&self) -> Option<&str> {
        self.is_out.then_some("the device has gone")
    }
}

fn config() -> RecordConfig {
    toml::from_str(FILE).unwrap()
}

/// A path without a file, for the test of this name.
fn new_file(name: &str) -> PathBuf {
    let path = std::env::temp_dir().join(format!("brant_record_{name}_{}.mcap", std::process::id()));
    fs::remove_file(&path).ok();
    path
}

/// Records the `world` for so many seconds. Gives what somebody could read meanwhile, too.
fn recorded(
    config: &RecordConfig,
    output: &Path,
    world: &Rc<RefCell<World>>,
    seconds: f64,
) -> (Result<RecordSummary, RecordError>, Vec<String>) {
    let chip = Rc::clone(&world.borrow().chip);
    let cable = Cable {
        world: Rc::clone(world),
        is_out: false,
    };
    let devices = Devices::new(cable, &config.gnss, ImuBus::new(Rc::clone(&chip)), &config.imu).unwrap();
    let now = || chip.borrow().now();
    let mut lines = Vec::new();
    let is_over = || now().as_seconds() >= seconds;
    let summary = run(config, output, devices, now, is_over, |line| {
        lines.push(line.to_owned());
    });
    (summary, lines)
}

/// A Motive server that replies and sends a frame at a time on the test's clock.
struct Motive {
    socket: UdpSocket,
    device: OptiTrack,
    listener: Option<SocketAddr>,
    next_frame: Micros,
}

impl Motive {
    const LATENCY: u64 = 9_000;

    fn new() -> Self {
        let socket = UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
        socket.set_nonblocking(true).unwrap();
        let config = OptiTrackConfig {
            rigid_body: 7,
            up: UpAxis::Z,
            x_axis: Angle::new::<degree>(27.0),
            version: (4, 1),
            group: None,
            latency: Micros(Self::LATENCY),
            noise: Length::default(),
            turn_noise: Angle::default(),
        };
        Self {
            socket,
            device: OptiTrack::new(config, Seed::single(1)),
            listener: None,
            next_frame: Micros(Self::LATENCY),
        }
    }

    fn send_at(&mut self, now: Micros) {
        let mut request = [0; 512];
        match self.socket.recv_from(&mut request) {
            Ok((length, from)) => {
                if let Some(answer) = self.device.receive(&request[..length], now) {
                    self.socket.send_to(&answer, from).unwrap();
                    self.listener = Some(from);
                }
            }
            Err(error) if error.kind() == ErrorKind::WouldBlock => {}
            Err(error) => panic!("reading the request: {error}"),
        }
        if let Some(listener) = self.listener
            && now >= self.next_frame
        {
            self.next_frame = Micros(now.0.saturating_add(25_000));
            let truth = Truth {
                place: Vec3::north_east_down::<meter>(0.25, 0.5, -0.1),
                attitude: Rot::from_roll_pitch_heading(RollPitchHeading {
                    heading: Angle::new::<degree>(70.0),
                    ..RollPitchHeading::default()
                }),
            };
            let exposure = Micros(now.0.saturating_sub(Self::LATENCY));
            if let Some(frame) = self.device.see(exposure, Some(&truth)) {
                self.socket.send_to(&frame.bytes, listener).unwrap();
            }
        }
    }
}

#[test]
fn optitrack_fixes_are_preserved_before_and_after_alignment() {
    let output = new_file("optitrack");
    let world = Rc::new(RefCell::new(World::started(&[])));
    let chip = Rc::clone(&world.borrow().chip);
    let cable = Cable { world, is_out: false };
    let motive = RefCell::new(Motive::new());
    let port = motive.borrow().socket.local_addr().unwrap().port();
    let config: RecordConfig = toml::from_str(&format!(
        "{FILE}\n[mocap]\ninterface = '127.0.0.1'\nmotive = '127.0.0.1'\nmotive_port = {port}\nrigid_body = 7\n\
         latitude_deg = 45.0\nlongitude_deg = 10.0\nheight_m = 0.0\nx_axis_deg = 27.0\nup = 'z'\n"
    ))
    .unwrap();
    let devices = Devices::new(cable, &config.gnss, ImuBus::new(Rc::clone(&chip)), &config.imu).unwrap();
    let now = || chip.borrow().now();
    let is_over = || {
        let time = now();
        motive.borrow_mut().send_at(time);
        time >= Micros(14_000_000)
    };
    let summary = run(&config, &output, devices, now, is_over, |_| {}).unwrap();
    assert_eq!(summary.runs, 1);

    let start = LogReader::open(&output)
        .unwrap()
        .find_map(|record| match record.unwrap().item {
            LogItem::Start(start) => Some(start.time),
            _ => None,
        })
        .unwrap();
    let origin = Geodetic::new(
        LatitudeLongitude {
            latitude: Angle::new::<degree>(45.0),
            longitude: Angle::new::<degree>(10.0),
        },
        Length::default(),
    )
    .unwrap();
    let expected = origin.to_ecef() + origin.ned_to_ecef() * Vec3::north_east_down::<meter>(0.25, 0.5, -0.1);
    let mut positions = [0; 2];
    let mut headings = [0; 2];
    for event in read_events(&output).unwrap() {
        let phase = usize::from(event.measured_at >= start);
        match event.sample {
            SensorSample::Position(fix) => {
                assert!((fix.position - expected).norm().get::<meter>() < 1e-6);
                assert!(event.measured_at < event.available_at);
                positions[phase] += 1;
            }
            SensorSample::Heading(fix) => {
                assert!((fix.heading.get::<degree>() - 70.0).abs() < 1e-4);
                headings[phase] += 1;
            }
            _ => {}
        }
    }
    assert_eq!(positions, headings);
    assert!(positions.iter().all(|count| *count > 10), "{positions:?}");
    fs::remove_file(output).unwrap();
}

/// Stands for 20 s, and then drives with two bends.
const DRIVE: [(f64, f64, f64); 5] = [
    (20.0, 10.0, 0.0),
    (30.0, 10.0, 0.2),
    (38.0, 10.0, 0.0),
    (45.0, 10.0, -0.3),
    (50.0, 10.0, 0.0),
];

/// How far the last solution in the log is from the truth, along the ground in metres and in the heading in degrees.
fn errors_at_the_end(output: &Path, car: &Car) -> (f64, f64) {
    let solutions = LogReader::open(output)
        .unwrap()
        .filter_map(|record| match record.unwrap().item {
            LogItem::Solution { solution, .. } => Some(solution),
            _ => None,
        });
    let last = solutions.last().unwrap();
    let truth = Geodetic::from_ecef(&car.fix().position).unwrap();
    let to_ned = truth.ned_to_ecef().inverse();
    let distance = (to_ned * (last.position - truth.to_ecef())).si().xy().norm();
    let heading = (to_ned * last.attitude).roll_pitch_heading().heading.get::<degree>();
    let off = (heading - car.heading.to_degrees() + 180.0).rem_euclid(360.0) - 180.0;
    (distance, off.abs())
}

#[test]
fn a_drive_is_navigated_and_can_be_replayed_bit_for_bit() {
    let output = new_file("drive");
    let world = Rc::new(RefCell::new(World::started(&DRIVE)));
    let config = config();
    let (summary, lines) = recorded(&config, &output, &world, 60.0);
    let summary = summary.unwrap();
    assert_eq!((summary.runs, summary.imu_gaps), (1, 0), "{lines:#?}");
    assert!((45.0..52.0).contains(&summary.recorded.as_seconds()), "{summary}");
    assert!(summary.gnss_fixes > 220, "{summary}");
    let (distance, heading) = errors_at_the_end(&output, &world.borrow().car);
    assert!(distance < 1.0, "{distance} m\n{lines:#?}");
    assert!(heading < 3.0, "{heading} degrees\n{lines:#?}");
    assert!(
        lines.iter().any(|line| line.contains("Not navigating yet: ")),
        "{lines:#?}"
    );
    assert!(
        lines.iter().any(|line| line.contains("heading not known yet")),
        "{lines:#?}"
    );
    assert_eq!(world.borrow().chip.borrow().mistakes(), [""; 0]);

    let mut log = LogReader::open(&output).unwrap();
    let (start, mut events) = log.next_segment().unwrap().unwrap();
    let mut again = AnyIns::new(&config.estimator, &start, None).unwrap();
    while let Some(event) = events.next().unwrap() {
        again.handle(&event, &mut |_| {}).unwrap();
    }
    again.finish(&mut |_| {}).unwrap();
    let last = LogReader::open(&output)
        .unwrap()
        .filter_map(|record| match record.unwrap().item {
            LogItem::Solution { solution, .. } => Some(solution),
            _ => None,
        });
    assert_eq!(last.last(), Some(again.solution()));
    fs::remove_file(output).unwrap();
}

#[test]
fn a_heading_that_somebody_states_is_known_from_the_start() {
    let output = new_file("heading");
    let world = Rc::new(RefCell::new(World::new(&[])));
    let mut config = config();
    config.start = Some(StartHeadingConfig {
        heading_deg: 72.0,
        heading_sigma_deg: 3.0,
    });
    let (summary, lines) = recorded(&config, &output, &world, 20.0);
    assert_eq!(summary.unwrap().runs, 1);
    assert!(
        lines.iter().any(|line| line.contains("heading 72 deg (+-3)")),
        "{lines:#?}"
    );
    fs::remove_file(output).unwrap();
}

/// Somebody drives off at once, so the vehicle never stands for long enough. Its way shows where its nose points.
#[test]
fn a_vehicle_that_never_stands_starts_on_its_way() {
    let output = new_file("on_its_way");
    let plan = [
        (2.0, 10.0, 0.0),
        (12.0, 5.0, 0.2),
        (20.0, 12.0, 0.0),
        (30.0, 8.0, -0.3),
        (36.0, 10.0, 0.0),
    ];
    let world = Rc::new(RefCell::new(World::started(&plan)));
    let (summary, lines) = recorded(&config(), &output, &world, 50.0);
    let summary = summary.unwrap();
    assert_eq!(summary.runs, 1, "{lines:#?}");
    assert!(summary.recorded.as_seconds() > 20.0, "{summary}");
    let (distance, heading) = errors_at_the_end(&output, &world.borrow().car);
    assert!(
        distance < 1.5 && heading < 3.0,
        "{distance} m, {heading} degrees\n{lines:#?}"
    );
    fs::remove_file(output).unwrap();
}

#[test]
fn a_receiver_that_loses_its_cable_is_used_again() {
    let output = new_file("cable");
    let mut world = World::started(&DRIVE);
    world.unplugged = Some([32.0, 42.0]);
    let world = Rc::new(RefCell::new(world));
    let (summary, lines) = recorded(&config(), &output, &world, 60.0);
    let summary = summary.unwrap();
    assert_eq!((summary.runs, summary.imu_gaps), (1, 0), "{lines:#?}");
    assert!((150..210).contains(&summary.gnss_fixes), "{summary}");
    let said = lines.join("\n");
    assert!(said.contains("GNSS receiver: the device has gone"), "{said}");
    assert!(said.contains("GNSS receiver: it works again"), "{said}");
    let (distance, _) = errors_at_the_end(&output, &world.borrow().car);
    assert!(distance < 1.5, "{distance} m\n{said}");
    fs::remove_file(output).unwrap();
}

#[test]
fn a_hole_in_the_imu_data_does_not_end_the_run() {
    let output = new_file("hole");
    let mut world = World::started(&[]);
    world.disconnected = Some([25.0, 45.0]);
    let world = Rc::new(RefCell::new(world));
    let (summary, lines) = recorded(&config(), &output, &world, 60.0);
    let summary = summary.unwrap();
    let said = lines.join("\n");
    assert_eq!((summary.runs, summary.imu_gaps), (1, 1), "{said}\n{summary}");
    assert!(said.contains("IMU: not an ICM-42688-P"), "{said}");
    assert!(said.contains("No position without the IMU since 25.0 s"), "{said}");
    assert!(said.contains("IMU: it works again"), "{said}");
    let (distance, _) = errors_at_the_end(&output, &world.borrow().car);
    assert!(distance < 1.0, "{distance} m\n{said}");
    fs::remove_file(output).unwrap();
}

#[test]
fn after_the_estimator_fails_the_same_log_has_another_run() {
    let output = new_file("failure");
    let world = Rc::new(RefCell::new(World::started(&[])));
    let chip = Rc::clone(&world.borrow().chip);
    let config = config();
    let cable = Cable { world, is_out: false };
    let mut devices = Devices::new(cable, &config.gnss, ImuBus::new(Rc::clone(&chip)), &config.imu).unwrap();
    let now = || chip.borrow().now();
    devices.set_up(now()).unwrap();
    let mut navigator = Navigator::new(&config, &output).unwrap();
    let mut failures = 0_u32;
    while now() < Micros(40_000_000) {
        for (number, event) in devices.read(&now).into_iter().enumerate() {
            // A sample is lost, which no driver does without saying so.
            if number != 0 || !(20.0..20.003).contains(&event.measured_at.as_seconds()) {
                navigator.handle(&event).unwrap();
            }
        }
        navigator.start_if_ready(now()).unwrap();
        failures = failures.saturating_add(u32::from(navigator.take_failure().is_some()));
    }
    assert_eq!((failures, navigator.finish().unwrap().runs), (1, 2));
    // The sample with which it failed is there too, and those until the next start.
    let events = read_events(&output).unwrap();
    let mut imu = events.iter().filter_map(|event| match event.sample {
        SensorSample::Imu(increment) => Some((event.measured_at, increment.interval)),
        _ => None,
    });
    let mut last = imu.next().unwrap().0;
    let mut holes = 0_u32;
    for (time, interval) in imu {
        holes = holes.saturating_add(u32::from(time.since(last).unwrap() != interval));
        last = time;
    }
    assert_eq!(holes, 1);
    let mut log = LogReader::open(&output).unwrap();
    let mut runs = 0_u32;
    while let Some((start, mut events)) = log.next_segment().unwrap() {
        let mut ins = AnyIns::new(&config.estimator, &start, None).unwrap();
        while let Some(event) = events.next().unwrap() {
            ins.handle(&event, &mut |_| {}).unwrap();
        }
        runs = runs.saturating_add(1);
    }
    assert_eq!(runs, 2);
    fs::remove_file(output).unwrap();
}

#[test]
fn a_recording_is_never_replaced() {
    let output = new_file("twice");
    fs::write(&output, "precious").unwrap();
    let world = Rc::new(RefCell::new(World::new(&[])));
    let (summary, _) = recorded(&config(), &output, &world, 1.0);
    assert!(matches!(summary, Err(RecordError::Exists { .. })), "{summary:?}");
    assert_eq!(fs::read_to_string(&output).unwrap(), "precious");
    fs::remove_file(output).unwrap();
}

#[test]
fn another_chip_or_none_is_an_error_at_once() {
    let output = new_file("no-chip");
    let mut world = World::new(&[]);
    world.disconnected = Some([0.0, 100.0]);
    world.go_on();
    let (summary, _) = recorded(&config(), &output, &Rc::new(RefCell::new(world)), 1.0);
    let error = summary.unwrap_err().to_string();
    assert!(error.contains("not an ICM-42688-P"), "{error}");
    assert!(!output.exists());
}

#[test]
fn what_was_measured_is_kept_even_if_the_estimator_never_starts() {
    let output = new_file("moving");
    // It never stands, and most of the time, nothing shows how fast it goes.
    let mut world = World::started(&[(0.0, 10.0, 0.3)]);
    world.unplugged = Some([4.0, 100.0]);
    let world = Rc::new(RefCell::new(world));
    let (summary, lines) = recorded(&config(), &output, &world, 20.0);
    let summary = summary.unwrap();
    assert_eq!(summary.runs, 0, "{lines:#?}");
    assert!(summary.to_string().contains("never started"), "{summary}");
    assert!(LogReader::open(&output).unwrap().next_segment().unwrap().is_none());

    let events = read_events(&output).unwrap();
    assert_eq!(events.len() as u64, summary.raw_measurements);
    let is_fix = |event: &&SensorEvent| matches!(event.sample, SensorSample::Gnss(_));
    assert!(events.iter().filter(is_fix).count() > 10, "{lines:#?}");
    let measured = events.iter().map(|event| match event.sample {
        SensorSample::Imu(increment) => increment.interval.as_seconds(),
        _ => 0.0,
    });
    assert!(measured.sum::<f64>() > 18.0, "{lines:#?}");
    // Somebody who knows where it was can start there.
    let flight = brant_logs::read_flight(&output).unwrap();
    assert!(flight.gnss[0].len() > 10 && !flight.streams.is_empty());
    fs::remove_file(output).unwrap();
}

/// The status is asked for with every turn of the loop, which is far too often to look for a start.
#[test]
fn the_status_repeats_what_the_last_search_found() {
    let output = new_file("status");
    let world = Rc::new(RefCell::new(World::started(&[])));
    let chip = Rc::clone(&world.borrow().chip);
    let config = config();
    let cable = Cable { world, is_out: false };
    let mut devices = Devices::new(cable, &config.gnss, ImuBus::new(Rc::clone(&chip)), &config.imu).unwrap();
    let now = || chip.borrow().now();
    devices.set_up(now()).unwrap();
    let mut navigator = Navigator::new(&config, &output).unwrap();
    assert_eq!(navigator.solution(), Err(None));
    // It has stood for longer with each search, and says so.
    let mut changed_at = Vec::new();
    let mut before = None;
    while now() < Micros(8_000_000) {
        for event in devices.read(&now) {
            navigator.handle(&event).unwrap();
        }
        let asked_at = now();
        navigator.start_if_ready(asked_at).unwrap();
        let missing = navigator.solution().unwrap_err();
        assert!(missing.is_some());
        if missing != before {
            changed_at.push(asked_at);
            before = missing;
        }
    }
    assert!(changed_at.len() > 8, "{changed_at:?}");
    for pair in changed_at.windows(2) {
        assert!(pair[1].0 - pair[0].0 >= 500_000, "{changed_at:?}");
    }
    navigator.finish().unwrap();
    fs::remove_file(output).unwrap();
}

#[test]
fn a_recording_without_any_measurement_leaves_no_file() {
    let output = new_file("nothing");
    let navigator = Navigator::new(&config(), &output).unwrap();
    let summary = navigator.finish().unwrap();
    assert!(summary.to_string().contains("nothing was recorded"), "{summary}");
    assert!(!output.exists());
}

#[test]
fn a_setting_that_cannot_be_used_is_named() {
    for (from, to, expected) in [
        ("y_axis = 'left'", "y_axis = 'backward'", "[imu]: x_axis and y_axis"),
        ("y_axis = 'left'", "y_axis = 'left'\nrate_hz = 100", "[imu]: rate_hz"),
        ("baud_rate = 38400", "baud_rate = 0", "[gnss]: baud_rate"),
        ("baud_rate = 38400", "interval_s = 0", "[gnss]: interval_s"),
        ("baud_rate = 38400", "latency_s = -1", "[gnss]: latency_s"),
    ] {
        let config: RecordConfig = toml::from_str(&FILE.replace(from, to)).unwrap();
        let world = Rc::new(RefCell::new(World::new(&[])));
        let bus = ImuBus::new(Rc::clone(&world.borrow().chip));
        let cable = Cable { world, is_out: false };
        let error = Devices::new(cable, &config.gnss, bus, &config.imu)
            .err()
            .unwrap()
            .to_string();
        assert!(error.starts_with(expected), "{error}");
    }
    let output = new_file("settings");
    for (more, expected) in [
        ("[start]\nheading_deg = 0\nheading_sigma_deg = -1", "[start]: "),
        ("[estimator]\nkind = 'ekf'\nbaro = true", "[estimator]: baro"),
        ("[estimator]\nkind = 'ekf'\nmag = true", "[estimator]: mag"),
        (
            "[estimator]\nkind = 'ekf'\ngnss_scale = 0",
            "[estimator]: invalid gnss_scale",
        ),
    ] {
        let config: RecordConfig = toml::from_str(&format!("{FILE}\n{more}")).unwrap();
        let world = Rc::new(RefCell::new(World::new(&[])));
        let error = recorded(&config, &output, &world, 1.0).0.unwrap_err().to_string();
        assert!(error.starts_with(expected), "{error}");
        assert!(!output.exists());
    }
}
