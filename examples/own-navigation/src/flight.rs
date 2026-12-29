//! A mission of a simulated x500 with any estimator.

use std::error::Error;
use std::iter;

use brant_examples::setup::{meters, meters_per_second, place, start_sigmas};
use brant_examples::x500::{SAMPLE, World, navigation_config, position, standing};
use brant_flight::strapdown::uom::si::f64::AngularVelocity;
use brant_flight::strapdown::uom::si::length;
use brant_flight::strapdown::{
    Alignment, AlignmentConfig, BiasSigmas, Ecef, Estimator, HealthLimits, Micros, NavError, Plant, Position,
    SensorSample, SensorSource, StartState, Vec3,
};
use brant_flight::{
    Commander, CommanderConfig, CommanderStatus, Disarmed, Failsafe, Mission, MissionItem, Mode, Multirotor,
    MultirotorPilot, NavigationFrame, OutsideLimits, PathFollower, Request, lost_limits, x500,
};
use rand_chacha::ChaCha12Rng;
use rand_core::SeedableRng;
use rand_distr::{Distribution, StandardNormal};

use crate::beacons::{Distances, Radio};

/// To the north and to the east of the start, in metres.
const CORNERS: [[f64; 2]; 4] = [[40.0, 0.0], [40.0, 40.0], [0.0, 40.0], [0.0, 0.0]];
/// To the north, to the east and above the start, in metres. Two of the beacons are on masts.
const BEACONS: [[f64; 3]; 4] = [
    [-20.0, -20.0, 2.0],
    [60.0, -20.0, 12.0],
    [60.0, 60.0, 2.0],
    [-20.0, 60.0, 12.0],
];
/// The standard deviation of a distance to a beacon, in metres.
const BEACON_SIGMA: f64 = 0.3;
/// The time from one measurement of the radio to the next.
const RADIO_INTERVAL: Micros = Micros(200_000);
/// The mission takes less than this.
const LONGEST: Micros = Micros(300_000_000);

/// When something stops, counted from the start of the simulation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Losses {
    /// The last fix of the GNSS receiver.
    pub gnss: Micros,
    /// The last distances from the radio.
    pub beacons: Micros,
}

impl Losses {
    /// Nothing stops.
    pub const NONE: Self = Self {
        gnss: LONGEST,
        beacons: LONGEST,
    };
}

/// How a flight went.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Flight {
    /// When the vehicle was armed.
    pub armed_at: Micros,
    /// When it landed.
    pub landed_at: Micros,
    /// The largest distance over the ground between where it was and where it believed to be, in metres, for as long as it
    /// trusted that.
    pub largest_error: f64,
    /// How far from its start it landed, in metres.
    pub landed_off: f64,
    /// What it was doing when it landed.
    pub last_mode: Mode,
    /// The first failsafe, and when it was.
    pub failsafe: Option<(Micros, Failsafe)>,
}

/// Flies up to 10 m, twice round a square and down, on the estimator that `make_estimator` makes at the arming.
///
/// The simulated radio puts the distances to the beacons into `radio`, whether anybody takes them out or not.
///
/// # Errors
///
/// Returns an error if the vehicle never lands, or if it refuses to be armed although it said that it is ready.
pub fn fly<E: Estimator>(
    seed: u64,
    losses: Losses,
    radio: &Radio,
    make_estimator: impl Fn(&StartState) -> Result<E, NavError>,
) -> Result<Flight, Box<dyn Error>> {
    let (mut world, mut beacons) = (standing(seed)?, SimulatedRadio::new(seed)?);
    // --8<-- [start:commander]
    let mut commander = Commander::new(
        alignment()?,
        make_estimator,
        PathFollower::new(x500::path_laws(meters_per_second(5.0))?.line_of_sight),
        x500::geometric()?,
        MultirotorPilot::new(
            Multirotor::new(&x500::properties(), &x500::response())?,
            x500::manoeuvres(),
        )?,
        config(),
    )?;
    // --8<-- [end:commander]
    commander.load(mission()?)?;

    let mut flight: Option<Flight> = None;
    while world.time() < LONGEST {
        let now = world.time();
        let mut events = Vec::new();
        while let Some(event) = world.next()? {
            if !matches!(event.sample, SensorSample::Gnss(_)) || now <= losses.gnss {
                events.push(event);
            }
        }
        if now.0.is_multiple_of(RADIO_INTERVAL.0) && now <= losses.beacons {
            radio.set(Some((now, beacons.measure(&world))));
        }
        let output = commander.step(now, &events, &mut |_report| {});
        match &output.status {
            CommanderStatus::Disarmed(Disarmed {
                failed: None,
                gave_up: None,
                ..
            }) if flight.is_some() => {
                return flight.ok_or_else(|| "there was no flight".into());
            }
            CommanderStatus::Disarmed(disarmed) if flight.is_some() => return Err(format!("{disarmed:?}").into()),
            CommanderStatus::Disarmed(Disarmed { ready: Ok(()), .. }) => commander.request(Request::Arm)?,
            CommanderStatus::Disarmed(_) => {}
            CommanderStatus::Armed(armed) => {
                let place = position(&world)?;
                let flight = flight.get_or_insert(Flight::new(now));
                flight.landed_at = now;
                flight.landed_off = place
                    .north
                    .get::<length::meter>()
                    .hypot(place.east.get::<length::meter>());
                flight.last_mode = armed.stage.mode;
                flight.failsafe = flight.failsafe.or(armed.failsafe.map(|failsafe| (now, failsafe)));
                if let Some(estimator) = commander.estimator()
                    && armed.doubts.iter().next().is_none()
                {
                    let error = error_over_ground(&world, &estimator.solution().position)?;
                    flight.largest_error = flight.largest_error.max(error);
                }
            }
        }
        world.command(&output.actuators)?;
        world.advance(Micros(now.0.saturating_add(SAMPLE.0)))?;
    }
    Err("the vehicle hasn't landed".into())
}

impl Flight {
    const fn new(armed_at: Micros) -> Self {
        Self {
            armed_at,
            landed_at: armed_at,
            largest_error: 0.0,
            landed_off: 0.0,
            last_mode: Mode::TakeOff,
            failsafe: None,
        }
    }
}

fn error_over_ground(world: &World, believed: &Vec3<Ecef, Position>) -> Result<f64, NavError> {
    let to_ned = place()?.ned_to_ecef().inverse();
    let error = (to_ned * (*believed - world.state().position)).get::<length::meter>();
    Ok(error.xy().norm())
}

/// Finds out where the vehicle stands and how, before there is an estimator.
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

fn config() -> CommanderConfig<[AngularVelocity; 4]> {
    CommanderConfig {
        frame: NavigationFrame::Geodetic,
        actuators_off: [AngularVelocity::default(); 4],
        samples_per_command: 5,
        health_limits: HealthLimits::default(),
        lost_limits: lost_limits(),
        outside: OutsideLimits::default(),
        return_height: meters(10.0),
    }
}

fn mission() -> Result<Mission, Box<dyn Error>> {
    let height = meters(10.0);
    let corners = CORNERS
        .iter()
        .chain(&CORNERS)
        .map(|[north, east]| MissionItem::Waypoint {
            north: meters(*north),
            east: meters(*east),
            height,
        });
    let items: Vec<_> = iter::once(MissionItem::TakeOff { height })
        .chain(corners)
        .chain([MissionItem::Land])
        .collect();
    Ok(Mission::new(&items)?)
}

/// Measures the distances to the beacons.
struct SimulatedRadio {
    beacons: [Vec3<Ecef, Position>; 4],
    random: ChaCha12Rng,
}

impl SimulatedRadio {
    fn new(seed: u64) -> Result<Self, NavError> {
        let place = place()?;
        let beacon = |[north, east, up]: [f64; 3]| {
            place.to_ecef() + place.ned_to_ecef() * Vec3::north_east_down::<length::meter>(north, east, -up)
        };
        Ok(Self {
            beacons: BEACONS.map(beacon),
            random: ChaCha12Rng::seed_from_u64(seed),
        })
    }

    fn measure(&mut self, world: &World) -> Distances {
        let position = world.state().position;
        let distances = self.beacons.map(|beacon| {
            let noise: f64 = StandardNormal.sample(&mut self.random);
            (position - beacon).norm().get::<length::meter>() + BEACON_SIGMA * noise
        });
        Distances {
            beacons: self.beacons,
            distances,
            sigma: BEACON_SIGMA,
        }
    }
}
