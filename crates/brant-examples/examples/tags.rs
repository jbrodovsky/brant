//! A simulated x500 flies in a hall by AprilTags on the walls, with neither GNSS nor a magnetometer.

use std::error::Error;
use std::io::{Write, stdout};

use brant_devices::{PrintedTag, TagCamera, TagCameraConfig};
use brant_examples::figure::{Color, Corner, Figure};
use brant_examples::setup::{degrees, meters, meters_per_second, place, start_sigmas};
use brant_examples::x500::{SAMPLE, World, navigation_config, navigation_from, plane, standing_in_a_hall};
use brant_examples::{ExampleResult, wants_figure};
use brant_flight::{
    Commander, CommanderConfig, CommanderStatus, Disarmed, Mission, MissionItem, MultirotorPilot, NavigationFrame,
    OutsideLimits, PathFollower, PositionSource, Request, SourceRanking, lost_limits, x500,
};
use brant_tags::{Camera, DetectorConfig, Locator, LocatorConfig, Mounting, Picture, Tag, find_tags};
use strapdown::uom::si::angle::degree;
use strapdown::uom::si::f64::{Angle, AngularVelocity};
use strapdown::uom::si::length::{centimeter, meter};
use strapdown::{
    Alignment, AlignmentConfig, BiasSigmas, Body, Estimator, HeadingOrigin, HealthLimits, Ltp, Micros, NavError, Plant,
    Position, RollPitchHeading, Rot, SensorEvent, SensorSource, SourceId, Vec3,
};
use strapdown_physics::Seed;

const SEED: u64 = 1;
const TAGS: SourceId = SourceId(1);
/// The camera takes five pictures a second.
const INTERVAL: Micros = Micros(200_000);
/// From the exposure until the position is known.
const LATENCY: Micros = Micros(80_000);
/// The mission takes less than this.
const LONGEST: Micros = Micros(120_000_000);
/// The walls are so far north, east, south and west of the start, in metres.
const WALLS: [f64; 4] = [7.0, 7.0, 3.0, 3.0];

/// The lens of a cheap camera.
const LENS: TagCameraConfig = TagCameraConfig {
    size: [480, 360],
    focal_length: [300.0, 300.0],
    middle: [241.0, 178.0],
    distortion: [-0.25, 0.06, 0.0005, 0.0, 0.0],
    blur: 0.7,
    noise: 3.0,
};

/// The file that its calibration has left.
const CALIBRATION: &str = "\
image_width: 480
image_height: 360
camera_name: front
camera_matrix:
  rows: 3
  cols: 3
  data: [300.0, 0.0, 241.0, 0.0, 300.0, 178.0, 0.0, 0.0, 1.0]
distortion_model: plumb_bob
distortion_coefficients:
  rows: 1
  cols: 5
  data: [-0.25, 0.06, 0.0005, 0.0, 0.0]
";

/// Where the camera is on the vehicle: 10 cm ahead of its middle, looking ahead.
fn mounting() -> Mounting {
    Mounting {
        place: Vec3::forward_right_down::<meter>(0.1, 0.0, 0.02),
        turn: RollPitchHeading::default(),
    }
}

/// Three tags of 50 cm on each wall. The map says where they should be, and each hangs up to 1 cm beside that.
fn tags() -> Result<(Vec<PrintedTag>, Vec<Tag>), brant_tags::TagError> {
    let [north, east, south, west] = WALLS;
    let (mut printed, mut known) = (Vec::new(), Vec::new());
    let walls = [
        ([north, 2.0], [0.0, 1.0], 180.0),
        ([2.0, east], [-1.0, 0.0], 270.0),
        ([-south, 2.0], [0.0, -1.0], 0.0),
        ([2.0, -west], [1.0, 0.0], 90.0),
    ];
    let mut number = 0_u16;
    for ([middle_north, middle_east], [right_north, right_east], faces) in walls {
        for (along, up) in [(-2.5, 1.2), (0.0, 2.2), (2.5, 1.4)] {
            let place = |off: f64| {
                Vec3::<Ltp, Position>::north_east_down::<meter>(
                    middle_north + right_north * (along + off),
                    middle_east + right_east * (along + off),
                    off - up,
                )
            };
            // --8<-- [start:tag]
            known.push(Tag::on_wall(number, meters(0.5), place(0.0), degrees(faces))?);
            // --8<-- [end:tag]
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

/// The camera, and what finds the vehicle by its pictures.
struct Eye {
    camera: TagCamera,
    printed: Vec<PrintedTag>,
    locator: Locator,
    /// Positions that are still being worked out.
    coming: Vec<SensorEvent>,
    pictures: u32,
    without: u32,
    /// How far off the position by each picture was, in centimetres, over the time in seconds.
    errors: Vec<(f64, f64)>,
}

impl Eye {
    fn new() -> Result<Self, Box<dyn Error>> {
        let (printed, known) = tags()?;
        // --8<-- [start:locator]
        let camera = Camera::from_calibration(CALIBRATION)?;
        let locator = Locator::new(camera, mounting(), place()?, known, LocatorConfig::new(TAGS))?;
        // --8<-- [end:locator]
        Ok(Self {
            camera: TagCamera::new(LENS, Seed::single(SEED)),
            printed,
            locator,
            coming: Vec::new(),
            pictures: 0,
            without: 0,
            errors: Vec::new(),
        })
    }

    /// Takes a picture and looks for the tags in it.
    fn look(&mut self, now: Micros, (place, attitude): Truth) -> Result<(), Box<dyn Error>> {
        let lens = place + attitude * mounting().place;
        let pixels = self.camera.take(lens, attitude, &self.printed);
        self.pictures = self.pictures.saturating_add(1);
        let available_at = Micros(now.0.saturating_add(LATENCY.0));
        // --8<-- [start:locate]
        let picture = Picture::new(&pixels, 480, 360)?;
        let seen = find_tags(&picture, &DetectorConfig::default());
        match self.locator.locate(&seen) {
            Ok(location) => {
                self.coming.extend(location.events(now, available_at));
                // --8<-- [end:locate]
                let error = (location.pose.place - place).norm().get::<centimeter>();
                self.errors.push((now.as_seconds(), error));
            }
            Err(_) => self.without = self.without.saturating_add(1),
        }
        Ok(())
    }
}

/// Where the vehicle is and how it is turned.
type Truth = (Vec3<Ltp, Position>, Rot<Body, Ltp>);

fn truth(world: &World) -> Result<Truth, NavError> {
    let plane = plane()?;
    let state = world.state();
    Ok((plane.to_local(&state.position), plane.axes().inverse() * state.attitude))
}

/// Finds out where the vehicle stands and how. The heading is from the tags.
fn alignment() -> Result<Alignment, NavError> {
    let (ins, sigmas) = (navigation_config(), start_sigmas());
    let biases = BiasSigmas {
        accel: sigmas.accel_bias,
        gyro: sigmas.gyro_bias,
        baro: meters(100.0),
        mag: sigmas.mag_bias,
    };
    let config = AlignmentConfig {
        heading_from: HeadingOrigin::Other(TAGS),
        ..AlignmentConfig::new(&ins.noise, biases)
    };
    Alignment::new(ins, config)
}

/// Up to 1.5 m, round a square of 4 m, and down.
fn mission() -> Result<Mission, Box<dyn Error>> {
    let height = meters(1.5);
    let corner = |north, east| MissionItem::Waypoint {
        north: meters(north),
        east: meters(east),
        height,
    };
    Ok(Mission::new(&[
        MissionItem::TakeOff { height },
        corner(4.0, 0.0),
        corner(4.0, 4.0),
        corner(0.0, 4.0),
        corner(0.0, 0.0),
        MissionItem::Land,
    ])?)
}

/// How the flight went.
struct Flight {
    eye: Eye,
    /// How far off the autopilot's position was, in centimetres, over the time in seconds.
    errors: Vec<(f64, f64)>,
    /// How far from the start it came down, in centimetres.
    lands: f64,
}

fn fly() -> Result<Flight, Box<dyn Error>> {
    let mut world = standing_in_a_hall(SEED, Angle::new::<degree>(0.0))?;
    let mut eye = Eye::new()?;
    let config = CommanderConfig {
        frame: NavigationFrame::Geodetic,
        actuators_off: [AngularVelocity::default(); 4],
        samples_per_command: 5,
        health_limits: HealthLimits::default(),
        lost_limits: lost_limits(),
        return_height: meters(1.5),
        // --8<-- [start:limits]
        outside: OutsideLimits {
            position: meters(0.02),
            ..OutsideLimits::default()
        },
        // --8<-- [end:limits]
    };
    let mut commander = Commander::new(
        alignment()?,
        navigation_from,
        PathFollower::new(x500::path_laws(meters_per_second(1.0))?.line_of_sight),
        x500::geometric()?,
        MultirotorPilot::new(
            brant_flight::Multirotor::new(&x500::properties(), &x500::response())?,
            x500::manoeuvres(),
        )?,
        config,
    )?;
    commander.rank_sources(SourceRanking::only(&[PositionSource::Outside(TAGS)])?);
    commander.load(mission()?)?;

    let (start, _) = truth(&world)?;
    let mut errors = Vec::new();
    while world.time() < LONGEST {
        let now = world.time();
        if now.0.is_multiple_of(INTERVAL.0) {
            eye.look(now, truth(&world)?)?;
        }
        let mut events: Vec<_> = eye.coming.extract_if(.., |event| event.available_at <= now).collect();
        while let Some(event) = world.next()? {
            events.push(event);
        }
        let output = commander.step(now, &events, &mut |_report| {});
        match &output.status {
            CommanderStatus::Disarmed(_) if !errors.is_empty() => {
                let (end, _) = truth(&world)?;
                let lands = (end - start).norm().get::<centimeter>();
                return Ok(Flight { eye, errors, lands });
            }
            CommanderStatus::Disarmed(Disarmed { ready: Ok(()), .. }) => commander.request(Request::Arm)?,
            CommanderStatus::Disarmed(_) => {}
            CommanderStatus::Armed(_) => {
                let known = commander.estimator().map(|estimator| estimator.solution().position);
                let known = known.ok_or("an armed vehicle has an estimator")?;
                let off = (known - world.state().position).norm().get::<centimeter>();
                errors.push((now.as_seconds(), off));
            }
        }
        world.command(&output.actuators)?;
        world.advance(Micros(now.0.saturating_add(SAMPLE.0)))?;
    }
    Err("the vehicle hasn't landed".into())
}

/// The mean and the largest of these errors.
fn sizes(errors: &[(f64, f64)]) -> (f64, f64) {
    let sum: f64 = errors.iter().map(|(_, error)| error).sum();
    let worst = errors.iter().map(|(_, error)| *error).fold(0.0, f64::max);
    (sum / errors.len() as f64, worst)
}

fn main() -> ExampleResult {
    let mut out = stdout().lock();
    let Flight { eye, errors, lands } = fly()?;
    writeln!(
        out,
        "{} pictures, {} of them didn't say where the vehicle was",
        eye.pictures, eye.without
    )?;
    writeln!(out, "how far off the position was, in centimetres:   mean  worst")?;
    for (words, errors) in [("by each picture alone", &eye.errors), ("of the autopilot", &errors)] {
        let (mean, worst) = sizes(errors);
        writeln!(out, "  {words:43}{mean:7.1}{worst:7.1}")?;
    }
    writeln!(out, "it landed {lands:.0} cm from the start")?;

    if wants_figure() {
        let figure = Figure::new("time (s)", "error of the position (cm)")
            .legend(Corner::UpperRight)
            .small_dots("by each picture alone", Color::Orange, eye.errors)
            .line("of the autopilot", Color::Blue, errors);
        writeln!(out, "wrote {}", figure.save("tags")?.display())?;
    }
    Ok(())
}
