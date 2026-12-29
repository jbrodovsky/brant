//! A simulated x500 flies in a hall by the bytes of OptiTrack's motion capture, with neither GNSS nor a magnetometer.

use std::error::Error;
use std::io::{Write, stdout};

use brant_devices::{OptiTrack as Cameras, OptiTrackConfig, Sent, Truth, UpAxis};
use brant_drivers::opti_track::{Config, Hall, OptiTrack, Up};
use brant_examples::figure::{Color, Corner, Figure};
use brant_examples::setup::{degrees, meters, meters_per_second, place, start_sigmas};
use brant_examples::x500::{SAMPLE, World, navigation_config, navigation_from, plane, standing_in_a_hall};
use brant_examples::{ExampleResult, wants_figure};
use brant_flight::{
    Commander, CommanderConfig, CommanderStatus, Disarmed, Mission, MissionItem, MultirotorPilot, NavigationFrame,
    OutsideLimits, PathFollower, PositionSource, Request, SourceRanking, lost_limits, x500,
};
use strapdown::uom::si::angle::degree;
use strapdown::uom::si::f64::{Angle, AngularVelocity};
use strapdown::uom::si::length::{centimeter, meter};
use strapdown::{
    Alignment, AlignmentConfig, BiasSigmas, Estimator, HeadingOrigin, HealthLimits, Micros, NavError, Plant,
    RollPitchHeading, Rot, SensorEvent, SensorSource, SourceId, Vec3,
};
use strapdown_physics::Seed;

const SEED: u64 = 1;
/// The number of the rigid body in Motive.
const X500: i32 = 1;
const MOTION_CAPTURE: SourceId = SourceId(1);
/// Where Motive's x-axis points, from north towards east, in degrees.
const X_AXIS: f64 = 30.0;
/// The time from one frame of the cameras to the next: 125 a second.
const INTERVAL: Micros = Micros(8_000);
/// From the exposure until the frame is sent.
const LATENCY: Micros = Micros(8_000);
/// Something is in the way of the cameras, for one second.
const HIDDEN: [Micros; 2] = [Micros(18_500_000), Micros(19_500_000)];
/// The mission takes less than this.
const LONGEST: Micros = Micros(120_000_000);

/// The cameras, the network and the driver.
struct MotionCapture {
    cameras: Cameras,
    driver: OptiTrack,
    /// Frames on their way.
    sent: Vec<Sent>,
    /// Whether the fixes keep the time of the exposure, or get the time when they came.
    knows_its_time: bool,
}

/// Which way the hall lies.
fn hall() -> Result<Hall, NavError> {
    Ok(Hall::new(place()?, degrees(X_AXIS), Up::Y))
}

impl MotionCapture {
    fn new(knows_its_time: bool) -> Result<Self, NavError> {
        let cameras = OptiTrackConfig {
            rigid_body: X500,
            up: UpAxis::Y,
            x_axis: degrees(X_AXIS),
            version: (4, 1),
            group: None,
            latency: LATENCY,
            noise: meters(0.0005),
            turn_noise: degrees(0.1),
        };
        // --8<-- [start:config]
        let config = Config {
            rigid_body: X500,
            source: MOTION_CAPTURE,
            hall: hall()?,
            lever_arm: Vec3::zeros(),
            position_sigma: meters(0.005),
            heading_sigma: degrees(0.5),
        };
        // --8<-- [end:config]
        Ok(Self {
            cameras: Cameras::new(cameras, Seed::single(SEED)),
            driver: OptiTrack::new(config),
            sent: Vec::new(),
            knows_its_time,
        })
    }

    /// The bytes go over a wireless network, which holds them back for up to 12 ms.
    fn see(&mut self, now: Micros, truth: Option<&Truth>) {
        if let Some(request) = self.driver.to_send(now)
            && let Some(answer) = self.cameras.receive(&request, now)
        {
            self.driver.receive(&answer, now);
        }
        if let Some(mut frame) = self.cameras.see(now, truth) {
            let held_back = frame.at.0.wrapping_mul(7_919) % 12_000;
            frame.at.0 = frame.at.0.saturating_add(held_back);
            self.sent.push(frame);
        }
    }

    /// What has come by now, as the autopilot takes it.
    fn receive(&mut self, now: Micros) -> Vec<SensorEvent> {
        let mut events = Vec::new();
        for frame in self.sent.extract_if(.., |frame| frame.at <= now) {
            // --8<-- [start:events]
            if let Some(report) = self.driver.receive(&frame.bytes, frame.at) {
                events.extend(report.events());
            }
            // --8<-- [end:events]
        }
        if !self.knows_its_time {
            for event in &mut events {
                event.measured_at = event.available_at;
            }
        }
        events
    }
}

/// Where the vehicle of `world` is, as the cameras could see it.
fn truth(world: &World) -> Result<Truth, NavError> {
    let plane = plane()?;
    let state = world.state();
    Ok(Truth {
        place: plane.to_local(&state.position),
        attitude: plane.axes().inverse() * state.attitude,
    })
}

/// To two digits, and without the sign of a zero.
fn rounded(number: f64) -> f64 {
    (number * 100.0).round() / 100.0 + 0.0
}

/// Carries the vehicle through the hall and prints what the driver says, as one should before the first flight.
fn check_axes(out: &mut impl Write) -> Result<(), Box<dyn Error>> {
    let mut motion_capture = MotionCapture::new(true)?;
    writeln!(out, "carried by hand:      north  east    up  heading")?;
    let steps = [
        ("on the floor", [0.0, 0.0, 0.0], 0.0),
        ("2 m to the north", [2.0, 0.0, 0.0], 0.0),
        ("2 m to the east", [2.0, 2.0, 0.0], 0.0),
        ("1 m up", [2.0, 2.0, 1.0], 0.0),
        ("nose to the east", [2.0, 2.0, 1.0], 90.0),
    ];
    for (second, (words, [north, east, up], heading)) in (1..).zip(steps) {
        let now = Micros::from_seconds(f64::from(second)).ok_or("no such time")?;
        let truth = Truth {
            place: Vec3::north_east_down::<meter>(north, east, -up),
            attitude: Rot::from_roll_pitch_heading(RollPitchHeading {
                heading: degrees(heading),
                ..RollPitchHeading::default()
            }),
        };
        motion_capture.see(now, Some(&truth));
        for frame in motion_capture.sent.drain(..) {
            // --8<-- [start:check]
            let Some(report) = motion_capture.driver.receive(&frame.bytes, frame.at) else {
                continue;
            };
            let Ok(pose) = report.pose else { continue };
            let [north, east, down] = pose.place.get::<meter>().map(rounded).into();
            let heading = pose
                .heading
                .map_or(f64::NAN, |fix| fix.heading.get::<degree>().round() + 0.0);
            writeln!(out, "{words:20} {north:6.2}{east:6.2}{:6.2}{heading:7.0}°", 0.0 - down)?;
            // --8<-- [end:check]
        }
    }
    Ok(())
}

/// Finds out where the vehicle stands and how. The heading is from the cameras.
fn alignment() -> Result<Alignment, NavError> {
    let (ins, sigmas) = (navigation_config(), start_sigmas());
    let biases = BiasSigmas {
        accel: sigmas.accel_bias,
        gyro: sigmas.gyro_bias,
        baro: meters(100.0),
        mag: sigmas.mag_bias,
    };
    let config = AlignmentConfig {
        heading_from: HeadingOrigin::Other(MOTION_CAPTURE),
        ..AlignmentConfig::new(&ins.noise, biases)
    };
    Alignment::new(ins, config)
}

/// Up to 2 m, round a square of 6 m, and down.
fn mission() -> Result<Mission, Box<dyn Error>> {
    let height = meters(2.0);
    let corner = |north, east| MissionItem::Waypoint {
        north: meters(north),
        east: meters(east),
        height,
    };
    Ok(Mission::new(&[
        MissionItem::TakeOff { height },
        corner(6.0, 0.0),
        corner(6.0, 6.0),
        corner(0.0, 6.0),
        corner(0.0, 0.0),
        MissionItem::Land,
    ])?)
}

/// How a flight went.
#[derive(Default)]
struct Flight {
    /// How far off the autopilot's position was, in centimetres, over the time in seconds.
    errors: Vec<(f64, f64)>,
    /// How far from the start it came down, in centimetres.
    lands: f64,
}

fn fly(knows_its_time: bool) -> Result<Flight, Box<dyn Error>> {
    let mut world = standing_in_a_hall(SEED, Angle::default())?;
    let mut motion_capture = MotionCapture::new(knows_its_time)?;
    let config = CommanderConfig {
        frame: NavigationFrame::Geodetic,
        actuators_off: [AngularVelocity::default(); 4],
        samples_per_command: 5,
        health_limits: HealthLimits::default(),
        lost_limits: lost_limits(),
        return_height: meters(2.0),
        // --8<-- [start:limits]
        outside: OutsideLimits {
            position: meters(0.01),
            ..OutsideLimits::default()
        },
        // --8<-- [end:limits]
    };
    let mut commander = Commander::new(
        alignment()?,
        navigation_from,
        PathFollower::new(x500::path_laws(meters_per_second(1.5))?.line_of_sight),
        x500::geometric()?,
        MultirotorPilot::new(
            brant_flight::Multirotor::new(&x500::properties(), &x500::response())?,
            x500::manoeuvres(),
        )?,
        config,
    )?;
    commander.rank_sources(SourceRanking::only(&[PositionSource::Outside(MOTION_CAPTURE)])?);
    commander.load(mission()?)?;

    let start = truth(&world)?.place;
    let mut flight = Flight::default();
    while world.time() < LONGEST {
        let now = world.time();
        if now.0.is_multiple_of(INTERVAL.0) {
            let [from, to] = HIDDEN;
            let is_hidden = (from..to).contains(&now);
            let truth = truth(&world)?;
            motion_capture.see(now, (!is_hidden).then_some(&truth));
        }
        let mut events = motion_capture.receive(now);
        while let Some(event) = world.next()? {
            events.push(event);
        }
        let output = commander.step(now, &events, &mut |_report| {});
        match &output.status {
            CommanderStatus::Disarmed(_) if !flight.errors.is_empty() => {
                flight.lands = (truth(&world)?.place - start).norm().get::<centimeter>();
                return Ok(flight);
            }
            CommanderStatus::Disarmed(Disarmed { ready: Ok(()), .. }) => commander.request(Request::Arm)?,
            CommanderStatus::Disarmed(_) => {}
            CommanderStatus::Armed(_) => {
                let known = commander.estimator().map(|estimator| estimator.solution().position);
                let known = known.ok_or("an armed vehicle has an estimator")?;
                let off = (known - world.state().position).norm().get::<centimeter>();
                flight.errors.push((now.as_seconds(), off));
            }
        }
        world.command(&output.actuators)?;
        world.advance(Micros(now.0.saturating_add(SAMPLE.0)))?;
    }
    Err("the vehicle hasn't landed".into())
}

fn main() -> ExampleResult {
    let mut out = stdout().lock();
    check_axes(&mut out)?;
    let flights = [true, false].map(fly);
    let [right, late] = flights;
    let (right, late) = (right?, late?);
    writeln!(out, "\nhow far off its position was, in centimetres:   mean  worst")?;
    for (words, flight) in [
        ("with the time when the cameras saw it", &right),
        ("with the time when the frame came", &late),
    ] {
        let errors = flight.errors.iter().map(|(_, error)| *error);
        let mean = errors.clone().sum::<f64>() / f64::from(u32::try_from(flight.errors.len())?);
        let worst = errors.fold(0.0, f64::max);
        writeln!(out, "  {words:43}{mean:7.1}{worst:7.1}")?;
    }
    writeln!(out, "it landed {:.0} cm from the start", right.lands)?;

    if wants_figure() {
        let hidden = HIDDEN.map(|time| (time.as_seconds(), 0.0, 8.0));
        let figure = Figure::new("time (s)", "error of the position (cm)")
            .legend(Corner::UpperRight)
            .band("the cameras don't see it", Color::Grey, hidden)
            .line("with the time when the frame came", Color::Orange, late.errors)
            .line("with the time of the cameras", Color::Blue, right.errors);
        writeln!(out, "wrote {}", figure.save("motion_capture")?.display())?;
    }
    Ok(())
}
