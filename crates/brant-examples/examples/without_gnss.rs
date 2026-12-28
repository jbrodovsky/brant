//! A simulated x500 without a GNSS receiver: it finds out where it stands from another source, arms, flies a mission and
//! lands.

use std::error::Error;
use std::io::{Write, stdout};
use std::iter;

use brant_examples::figure::{Color, Corner, Figure};
use brant_examples::setup::{meters, meters_per_second, place, start_sigmas};
use brant_examples::x500::{SAMPLE, World, navigation_config, navigation_from, position, standing};
use brant_examples::{ExampleResult, wants_figure};
use brant_flight::{
    Commander, CommanderConfig, CommanderStatus, Disarmed, Mission, MissionItem, MultirotorPilot, NavigationFrame,
    OutsideLimits, PathFollower, PositionSource, Request, SourceRanking, lost_limits, x500,
};
use rand_chacha::ChaCha12Rng;
use rand_core::SeedableRng;
use rand_distr::{Distribution, StandardNormal};
use strapdown::uom::si::f64::AngularVelocity;
use strapdown::uom::si::length;
use strapdown::{
    Alignment, AlignmentConfig, BiasSigmas, Covariance, Ecef, HealthLimits, Micros, NavError, Ned, Plant, PositionFix,
    Rot, SensorEvent, SensorSample, SensorSource, SourceId, Vec3,
};

const SEED: u64 = 1;
/// Cameras that see markers, for instance.
const MARKERS: SourceId = SourceId(1);
/// The time from one of their positions to the next.
const INTERVAL: Micros = Micros(500_000);
/// The standard deviation of these along each axis, in metres.
const DEVIATION: f64 = 1.0;
/// The mission takes less than this.
const LONGEST: Micros = Micros(300_000_000);
/// To the north and to the east of the start, in metres.
const CORNERS: [(f64, f64); 4] = [(40.0, 0.0), (40.0, 40.0), (0.0, 40.0), (0.0, 0.0)];

/// Finds the position of the vehicle, height included.
struct Finder {
    /// North, east and down.
    axes: Rot<Ned, Ecef>,
    random: ChaCha12Rng,
}

impl Finder {
    fn new() -> Result<Self, NavError> {
        Ok(Self {
            axes: place()?.ned_to_ecef(),
            random: ChaCha12Rng::seed_from_u64(SEED),
        })
    }

    fn measure(&mut self, world: &World) -> SensorEvent {
        let [north, east, down] = [(); 3].map(|()| self.normal() * DEVIATION);
        let error = Vec3::north_east_down::<length::meter>(north, east, down);
        SensorEvent {
            measured_at: world.time(),
            available_at: world.time(),
            sample: SensorSample::Position(PositionFix {
                source: MARKERS,
                position: world.state().position + self.axes * error,
                covariance: Covariance::from_standard_deviations::<length::meter>([DEVIATION; 3]),
                lever_arm: Vec3::zeros(),
                is_reference: false,
            }),
        }
    }

    fn normal(&mut self) -> f64 {
        StandardNormal.sample(&mut self.random)
    }
}

/// Finds out where the vehicle stands and how.
fn alignment() -> Result<Alignment, NavError> {
    let (ins, sigmas) = (navigation_config(), start_sigmas());
    let biases = BiasSigmas {
        accel: sigmas.accel_bias,
        gyro: sigmas.gyro_bias,
        baro: meters(100.0),
        mag: sigmas.mag_bias,
    };
    Alignment::new(ins, AlignmentConfig::new(&ins.noise, biases))
}

/// Up to 10 m, once round a square, and down.
fn mission() -> Result<Mission, Box<dyn Error>> {
    let height = meters(10.0);
    let [first, second, third, last] = CORNERS.map(|(north, east)| MissionItem::Waypoint {
        north: meters(north),
        east: meters(east),
        height,
    });
    Ok(Mission::new(&[
        MissionItem::TakeOff { height },
        first,
        second,
        third,
        last,
        MissionItem::Land,
    ])?)
}

/// Places to the east and to the north of the start, in metres.
type Places = Vec<(f64, f64)>;

/// Where the vehicle truly was, from the arming to the landing.
fn fly(out: &mut impl Write) -> Result<Places, Box<dyn Error>> {
    let (mut world, mut finder) = (standing(SEED)?, Finder::new()?);
    let off = [AngularVelocity::default(); 4];
    let config = CommanderConfig {
        frame: NavigationFrame::Geodetic,
        actuators_off: off,
        samples_per_command: 5,
        health_limits: HealthLimits::default(),
        lost_limits: lost_limits(),
        return_height: meters(10.0),
        outside: OutsideLimits::default(),
    };
    let mut commander = Commander::new(
        alignment()?,
        navigation_from,
        PathFollower::new(x500::path_laws(meters_per_second(5.0))?.line_of_sight),
        x500::geometric()?,
        MultirotorPilot::new(
            brant_flight::Multirotor::new(&x500::properties(), &x500::response())?,
            x500::manoeuvres(),
        )?,
        config,
    )?;
    // --8<-- [start:ranking]
    commander.rank_sources(SourceRanking::new(&[PositionSource::Outside(MARKERS)])?);
    // --8<-- [end:ranking]
    commander.load(mission()?)?;

    let mut places = Places::new();
    let mut said = String::new();
    while world.time() < LONGEST {
        let seconds = world.time().as_seconds();
        let mut events = Vec::new();
        while let Some(event) = world.next()? {
            // There is no receiver.
            if !matches!(event.sample, SensorSample::Gnss(_)) {
                events.push(event);
            }
        }
        if world.time().0.is_multiple_of(INTERVAL.0) {
            events.push(finder.measure(&world));
        }
        let output = commander.step(world.time(), &events, &mut |_report| {});
        let words = match &output.status {
            CommanderStatus::Disarmed(_) if !places.is_empty() => {
                writeln!(out, "{seconds:5.1} s: landed")?;
                return Ok(places);
            }
            CommanderStatus::Disarmed(Disarmed { ready: Ok(()), .. }) => {
                commander.request(Request::Arm)?;
                "ready, so it is armed".to_owned()
            }
            CommanderStatus::Disarmed(_) => "finds out where it stands".to_owned(),
            CommanderStatus::Armed(armed) => {
                let place = position(&world)?;
                places.push((place.east.get::<length::meter>(), place.north.get::<length::meter>()));
                let leader = armed.autopilot.position_source;
                leader.map_or_else(|| "no source leads".to_owned(), |leader| format!("{leader} leads"))
            }
        };
        if words != said {
            writeln!(out, "{seconds:5.1} s: {words}")?;
            said = words;
        }
        world.command(&output.actuators)?;
        world.advance(Micros(world.time().0.saturating_add(SAMPLE.0)))?;
    }
    Err("the vehicle hasn't landed".into())
}

fn main() -> ExampleResult {
    let mut out = stdout().lock();
    let places = fly(&mut out)?;
    if let Some((east, north)) = places.last() {
        writeln!(out, "{:.1} m from where it started", east.hypot(*north))?;
    }

    if wants_figure() {
        let planned = iter::once((0.0, 0.0)).chain(CORNERS.map(|(north, east)| (east, north)));
        let figure = Figure::new("east (m)", "north (m)")
            .equal_axes()
            .legend(Corner::Center)
            .dashed("the mission", Color::Grey, planned)
            .line("the vehicle", Color::Blue, places.into_iter().step_by(50));
        writeln!(out, "wrote {}", figure.save("without_gnss")?.display())?;
    }
    Ok(())
}
