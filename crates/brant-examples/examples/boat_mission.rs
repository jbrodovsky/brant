//! A boat with two propellers sails a whole mission in a current, and holds its place on the way. For a while, it has no GNSS.

use std::error::Error;
use std::io::{Write, stdout};
use std::iter;

use brant_examples::figure::{Color, Corner, Figure};
use brant_examples::setup::{meters, place, start_sigmas};
use brant_examples::x500::{Navigation, magnetic_field, navigation_config, navigation_from, plane, sensor_errors};
use brant_examples::{ExampleResult, wants_figure};
use brant_flight::orientate::vehicle::path::IntegralLineOfSight;
use brant_flight::{
    Armed, Commander, CommanderConfig, CommanderStatus, Disarmed, Mission, MissionItem, NavigationFrame, OutsideLimits,
    PathFollower, PidSteering, PropellerBoat, PropellerBoatPilot, PropellerSpeeds, Request, otter,
};
use strapdown::nalgebra::SVector;
use strapdown::uom::si::f64::{Angle, Time};
use strapdown::uom::si::{length, time, velocity};
use strapdown::{
    Alignment, AlignmentConfig, BiasSigmas, HealthLimits, LatitudeLongitude, Micros, NavError, Plant, SensorSample,
    SensorSource, StartState, Vec3,
};
use strapdown_physics::{
    Boat, BoatActuators, Earth, Environment, FlightDynamics, Seed, SensorSuite, Simulator, SimulatorConfig, Water, Wind,
};

const SEED: u64 = 1;
/// The time from one step to the next.
const TICK: Micros = Micros(4_000);
/// The mission takes less than this.
const LONGEST: Micros = Micros(900_000_000);
/// To the north and to the east of the pier, in metres.
const PLACES: [(f64, f64); 2] = [(80.0, 0.0), (80.0, 80.0)];
/// The water flows this fast to the north and to the east, in m/s.
const CURRENT: (f64, f64) = (0.3, 0.3);
/// There is no GNSS from this second to that one.
const OUTAGE: (f64, f64) = (35.0, 90.0);

type Navigator = fn(&StartState) -> Result<Navigation, NavError>;
type BoatCommander = Commander<Navigation, IntegralLineOfSight<f64>, PidSteering, PropellerBoatPilot, Navigator>;

/// Finds out where the boat is and how it lies.
fn alignment() -> Result<Alignment, NavError> {
    let (ins, sigmas) = (navigation_config(), start_sigmas());
    let biases = BiasSigmas {
        accel: sigmas.accel_bias,
        gyro: sigmas.gyro_bias,
        baro: sigmas.baro_bias,
        mag: sigmas.mag_bias,
    };
    Alignment::new(ins, AlignmentConfig::new(&ins.noise, biases))
}

/// Everything but the mission.
fn commander() -> Result<BoatCommander, Box<dyn Error>> {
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
    // --8<-- [start:pilot]
    let boat = PropellerBoat::new(&otter::properties())?;
    let manoeuvres = otter::manoeuvres();
    let laws = otter::path_laws(manoeuvres.line_speed)?;
    let commander = Commander::new(
        alignment()?,
        navigation_from as Navigator,
        PathFollower::new(laws.integral_line_of_sight),
        otter::steering()?,
        PropellerBoatPilot::new(boat, manoeuvres)?,
        config,
    )?;
    // --8<-- [end:pilot]
    Ok(commander)
}

/// To both places, a minute at the second one, and back to the pier. An aircraft would do it 20 m up.
fn mission() -> Result<Mission, Box<dyn Error>> {
    let height = meters(20.0);
    let [first, second] = PLACES.map(|(north, east)| MissionItem::Waypoint {
        north: meters(north),
        east: meters(east),
        height,
    });
    let hold = MissionItem::Loiter {
        duration: Time::new::<time::second>(60.0),
        radius: meters(20.0),
    };
    Ok(Mission::new(&[
        MissionItem::TakeOff { height },
        first,
        second,
        hold,
        MissionItem::Return,
        MissionItem::Land,
    ])?)
}

/// The boat at its pier, with its nose to the north.
fn moored() -> Result<Simulator<Boat, 2>, Box<dyn Error>> {
    let calm = Environment {
        earth: Earth::wgs84(),
        wind: Wind::Calm,
        magnetic_field: magnetic_field(),
    };
    let pier = place()?;
    let below = LatitudeLongitude {
        latitude: pier.latitude(),
        longitude: pier.longitude(),
    };
    let (north, east) = CURRENT;
    let water = Water {
        current: Vec3::north_east_down::<velocity::meter_per_second>(north, east, 0.0),
        ..Water::sea(pier.height())
    };
    let stopped = SVector::zeros();
    let dynamics = FlightDynamics::afloat(Boat::otter()?, calm, water, below, Angle::default(), stopped, Micros(0))?;
    let sensors = SensorSuite::new(sensor_errors(), Seed::single(SEED))?;
    let config = SimulatorConfig::default();
    Ok(Simulator::new(
        dynamics.moored(),
        sensors,
        BoatActuators::default(),
        config,
    )?)
}

/// What the commander does, in words.
fn in_words(armed: &Armed) -> String {
    let mode = format!("{:?}", armed.stage.mode).to_lowercase();
    let failsafe = armed.failsafe.as_ref();
    failsafe.map_or_else(|| mode.clone(), |failsafe| format!("{mode}, because {failsafe}"))
}

/// Places to the east and to the north of the pier, in metres.
type Places = Vec<(f64, f64)>;

/// Where the boat truly was, from the arming to the end, and where it drifted without GNSS.
fn sail(out: &mut impl Write) -> Result<(Places, Places), Box<dyn Error>> {
    let (mut boat, mut commander, plane) = (moored()?, commander()?, plane()?);
    commander.load(mission()?)?;

    let (mut places, mut drifted) = (Places::new(), Places::new());
    let mut said = String::new();
    while boat.time() < LONGEST {
        boat.advance(Micros(boat.time().0.saturating_add(TICK.0)))?;
        let now = boat.time().as_seconds();
        let is_out = now >= OUTAGE.0 && now < OUTAGE.1;
        let mut events = Vec::new();
        while let Some(event) = boat.next()? {
            if !(is_out && matches!(event.sample, SensorSample::Gnss(_))) {
                events.push(event);
            }
        }
        let output = commander.step(boat.time(), &events, &mut |_report| {});
        let words = match &output.status {
            CommanderStatus::Disarmed(_) if !places.is_empty() => {
                writeln!(out, "{now:5.1} s: disarmed")?;
                return Ok((places, drifted));
            }
            CommanderStatus::Disarmed(Disarmed { ready: Ok(()), .. }) => {
                commander.request(Request::Arm)?;
                boat.launch()?;
                "ready, so it is armed and let go".to_owned()
            }
            CommanderStatus::Disarmed(_) => "finds out where it is".to_owned(),
            CommanderStatus::Armed(armed) => {
                let from_pier = plane.to_local(&boat.state().position).get::<length::meter>();
                places.push((from_pier.y, from_pier.x));
                if armed.failsafe.is_some() {
                    drifted.push((from_pier.y, from_pier.x));
                }
                in_words(armed)
            }
        };
        if words != said {
            writeln!(out, "{now:5.1} s: {words}")?;
            said = words;
        }
        let PropellerSpeeds { left, right } = output.actuators;
        boat.command(&BoatActuators { left, right })?;
    }
    Err("the boat is still on its way".into())
}

fn main() -> ExampleResult {
    let mut out = stdout().lock();
    let (places, drifted) = sail(&mut out)?;
    if let Some((east, north)) = places.last() {
        writeln!(out, "{:.1} m from where it started", east.hypot(*north))?;
    }

    if wants_figure() {
        let planned = iter::once((0.0, 0.0)).chain(PLACES.map(|(north, east)| (east, north)));
        let figure = Figure::new("east (m)", "north (m)")
            .equal_axes()
            .legend(Corner::LowerRight)
            .dashed("the mission", Color::Grey, planned)
            .line("the boat", Color::Blue, places.into_iter().step_by(50))
            .line(
                "without GNSS, propellers stopped",
                Color::Red,
                drifted.into_iter().step_by(50),
            );
        writeln!(out, "wrote {}", figure.save("boat_mission")?.display())?;
    }
    Ok(())
}
