//! A boat without a magnetometer, which never lies still. Somebody steers it by hand until it knows its heading. Then it takes over.

use std::error::Error;
use std::io::{Write, stdout};
use std::iter;

use brant_examples::figure::{Color, Corner, Figure};
use brant_examples::setup::{degrees, meters, place, start_sigmas};
use brant_examples::x500::{Navigation, magnetic_field, navigation_config, navigation_from, plane, sensor_errors};
use brant_examples::{ExampleResult, wants_figure};
use brant_flight::orientate::vehicle::path::IntegralLineOfSight;
use brant_flight::{
    Commander, CommanderConfig, CommanderStatus, Disarmed, Mission, MissionItem, NavigationFrame, OutsideLimits,
    PathFollower, PidSteering, PropellerBoat, PropellerBoatPilot, PropellerSpeeds, Request, otter,
};
use strapdown::nalgebra::{SVector, UnitQuaternion};
use strapdown::uom::si::f64::AngularVelocity;
use strapdown::uom::si::{angular_velocity, length, velocity};
use strapdown::{
    AlignmentConfig, BiasSigmas, Estimator, HeadingOrigin, HealthLimits, LatitudeLongitude, Micros, NavError, Plant,
    SelfAlignment, SensorSource, StartState, Vec3,
};
use strapdown_physics::{
    Boat, BoatActuators, Earth, Environment, FlightDynamics, Seed, SensorErrors, SensorSuite, Simulator,
    SimulatorConfig, Water, Wind,
};

const SEED: u64 = 1;
/// The time from one step to the next.
const TICK: Micros = Micros(4_000);
/// The trip takes less than this.
const LONGEST: Micros = Micros(900_000_000);
/// To the north and to the east of where the boat takes over, in metres.
const PLACES: [(f64, f64); 2] = [(80.0, 0.0), (80.0, 80.0)];
/// The water flows this fast to the north and to the east, in m/s.
const CURRENT: (f64, f64) = (0.3, 0.3);
/// Where the bow points at first, in degrees. Nobody tells the boat.
const HEADING: f64 = 220.0;

type Navigator = fn(&StartState) -> Result<Navigation, NavError>;
type BoatCommander =
    Commander<Navigation, IntegralLineOfSight<f64>, PidSteering, PropellerBoatPilot, Navigator, SelfAlignment>;

// --8<-- [start:alignment]
/// Finds the start while the boat moves. No sensor shows the heading, and nobody states it.
fn alignment() -> Result<SelfAlignment, NavError> {
    let (ins, sigmas) = (navigation_config(), start_sigmas());
    let biases = BiasSigmas {
        accel: sigmas.accel_bias,
        gyro: sigmas.gyro_bias,
        baro: sigmas.baro_bias,
        mag: sigmas.mag_bias,
    };
    let config = AlignmentConfig {
        heading_from: HeadingOrigin::EarthRate,
        ..AlignmentConfig::new(&ins.noise, biases)
    };
    SelfAlignment::new(ins, config)
}
// --8<-- [end:alignment]

fn commander() -> Result<Box<BoatCommander>, Box<dyn Error>> {
    let config = CommanderConfig {
        frame: NavigationFrame::Geodetic,
        actuators_off: PropellerSpeeds::default(),
        samples_per_command: 5,
        health_limits: HealthLimits::default(),
        lost_limits: otter::lost(),
        // The boat has no use for it.
        return_height: meters(0.0),
        outside: OutsideLimits::default(),
    };
    let manoeuvres = otter::manoeuvres();
    let laws = otter::path_laws(manoeuvres.line_speed)?;
    let pilot = PropellerBoatPilot::new(PropellerBoat::new(&otter::properties())?, manoeuvres)?;
    let follower = PathFollower::new(laws.integral_line_of_sight);
    // --8<-- [start:commander]
    let make_estimator = navigation_from as Navigator;
    let mut commander = Commander::new(
        alignment()?,
        make_estimator,
        follower,
        otter::steering()?,
        pilot,
        config,
    )?;
    commander.check_every(Micros(1_000_000));
    // --8<-- [end:commander]
    Ok(Box::new(commander))
}

/// To both places and back to where the boat took over.
fn mission() -> Result<Mission, Box<dyn Error>> {
    // An aircraft would do it 20 m up.
    let height = meters(20.0);
    let [first, second] = PLACES.map(|(north, east)| MissionItem::Waypoint {
        north: meters(north),
        east: meters(east),
        height,
    });
    Ok(Mission::new(&[
        MissionItem::TakeOff { height },
        first,
        second,
        MissionItem::Return,
        MissionItem::Land,
    ])?)
}

/// The boat adrift.
fn adrift() -> Result<Simulator<Boat, 2>, Box<dyn Error>> {
    let calm = Environment {
        earth: Earth::wgs84(),
        wind: Wind::Calm,
        magnetic_field: magnetic_field(),
    };
    let place = place()?;
    let below = LatitudeLongitude {
        latitude: place.latitude(),
        longitude: place.longitude(),
    };
    let (north, east) = CURRENT;
    let water = Water {
        current: Vec3::north_east_down::<velocity::meter_per_second>(north, east, 0.0),
        ..Water::sea(place.height())
    };
    let stopped = SVector::zeros();
    let boat = Boat::otter()?;
    let dynamics = FlightDynamics::afloat(boat, calm, water, below, degrees(HEADING), stopped, Micros(0))?;
    let errors = SensorErrors {
        mag: None,
        ..sensor_errors()
    };
    Ok(Simulator::new(
        dynamics,
        SensorSuite::new(errors, Seed::single(SEED))?,
        BoatActuators::default(),
        SimulatorConfig::default(),
    )?)
}

/// What somebody with a remote control does: ahead, and 6 s to each side in turn.
fn by_hand(now: Micros) -> PropellerSpeeds {
    let turning = AngularVelocity::new::<angular_velocity::radian_per_second>;
    let (fast, slow) = (turning(80.0), turning(40.0));
    if now.as_seconds() % 12.0 < 6.0 {
        PropellerSpeeds {
            left: fast,
            right: slow,
        }
    } else {
        PropellerSpeeds {
            left: slow,
            right: fast,
        }
    }
}

/// How far off the heading of the `navigation` is, in degrees.
fn heading_error(navigation: &Navigation, boat: &Simulator<Boat, 2>) -> f64 {
    let truth = boat.state();
    let error: UnitQuaternion<f64> = navigation.solution().attitude.raw() * truth.attitude.raw().inverse();
    let down = -truth.position.si().normalize();
    error.scaled_axis().dot(&down).to_degrees().abs()
}

/// Places to the east and to the north of where the boat was at first, in metres.
type Places = Vec<(f64, f64)>;

/// Where the boat truly was while it was steered by hand, and after that.
fn sail(out: &mut impl Write) -> Result<(Places, Places), Box<dyn Error>> {
    let (mut boat, plane) = (adrift()?, plane()?);
    let mut commander = commander()?;
    commander.load(mission()?)?;

    let (mut steered, mut sailed) = (Places::new(), Places::new());
    let mut said = String::new();
    while boat.time() < LONGEST {
        boat.advance(Micros(boat.time().0.saturating_add(TICK.0)))?;
        let now = boat.time();
        let mut events = Vec::new();
        while let Some(event) = boat.next()? {
            events.push(event);
        }
        let from_start = plane.to_local(&boat.state().position).get::<length::meter>();
        let is_here = (from_start.y, from_start.x);
        // --8<-- [start:hand_over]
        let output = commander.step(now, &events, &mut |_report| {});
        let (words, propellers) = match &output.status {
            CommanderStatus::Disarmed(_) if !sailed.is_empty() => break,
            CommanderStatus::Disarmed(Disarmed { ready: Err(why), .. }) => (why.to_string(), by_hand(now)),
            CommanderStatus::Disarmed(_) => {
                commander.request(Request::Arm)?;
                ("ready, so it takes over".to_owned(), by_hand(now))
            }
            CommanderStatus::Armed(armed) => (format!("{:?}", armed.stage.mode).to_lowercase(), output.actuators),
        };
        // --8<-- [end:hand_over]
        match output.status {
            CommanderStatus::Disarmed(_) => steered.push(is_here),
            CommanderStatus::Armed(_) => sailed.push(is_here),
        }
        if words != said {
            writeln!(out, "{:5.1} s: {words}", now.as_seconds())?;
            said = words;
        }
        if let (1, Some(navigation)) = (sailed.len(), commander.estimator()) {
            let off = heading_error(navigation, &boat);
            writeln!(out, "         its heading is off by {off:.1} degrees")?;
        }
        let PropellerSpeeds { left, right } = propellers;
        boat.command(&BoatActuators { left, right })?;
    }
    Ok((steered, sailed))
}

fn main() -> ExampleResult {
    let mut out = stdout().lock();
    let (steered, sailed) = sail(&mut out)?;
    if let (Some(first), Some(last)) = (sailed.first(), sailed.last()) {
        let off = (last.0 - first.0).hypot(last.1 - first.1);
        writeln!(out, "{off:.1} m from where it took over")?;
    }

    if wants_figure() {
        let took_over = sailed.first().copied().unwrap_or_default();
        let planned = iter::once((0.0, 0.0))
            .chain(PLACES)
            .map(|(north, east)| (took_over.0 + east, took_over.1 + north));
        let figure = Figure::new("east (m)", "north (m)")
            .equal_axes()
            .legend(Corner::LowerRight)
            .dashed("the mission", Color::Grey, planned)
            .line("steered by hand", Color::Red, steered.into_iter().step_by(50))
            .line("on its own", Color::Blue, sailed.into_iter().step_by(50));
        writeln!(out, "wrote {}", figure.save("boat_by_hand")?.display())?;
    }
    Ok(())
}
