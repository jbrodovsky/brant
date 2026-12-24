//! Positions from outside of the autopilot: a simulated x500 loses GNSS on a long line, once with another source of
//! positions and once without.

use std::error::Error;
use std::io::{Write, stdout};

use brant_examples::figure::{Color, Figure};
use brant_examples::setup::{meters_per_second, place};
use brant_examples::x500::{SAMPLE, World, hovering, navigation, plane, point, position};
use brant_examples::{ExampleResult, wants_figure};
use brant_flight::{Autopilot, AutopilotConfig, Leg, Multirotor, OutsideLimits, PathFollower, x500};
use rand_chacha::ChaCha12Rng;
use rand_core::SeedableRng;
use rand_distr::{Distribution, StandardNormal};
use strapdown::uom::si::length;
use strapdown::{
    Covariance, Ecef, Micros, NavError, Ned, Plant, PositionFix, Rot, SensorEvent, SensorSample, SensorSource,
    SourceId, Vec3,
};

const SEED: u64 = 1;
/// When GNSS falls silent.
const GNSS_ENDS: Micros = Micros(20_000_000);
const END: Micros = Micros(60_000_000);
/// The time from one message to the next.
const INTERVAL: Micros = Micros(500_000);
/// How long one takes.
const DELAY: Micros = Micros(200_000);

/// Finds the position of the vehicle, somehow, to 2 m along each axis.
struct Finder {
    /// North, east and down.
    axes: Rot<Ned, Ecef>,
    random: ChaCha12Rng,
    on_its_way: Option<SensorEvent>,
}

impl Finder {
    fn new() -> Result<Self, NavError> {
        Ok(Self {
            axes: place()?.ned_to_ecef(),
            random: ChaCha12Rng::seed_from_u64(SEED),
            on_its_way: None,
        })
    }

    // --8<-- [start:message]
    fn measure(&mut self, world: &World) -> SensorEvent {
        let [north, east, down] = [(); 3].map(|()| 2.0 * self.normal());
        let error = Vec3::north_east_down::<length::meter>(north, east, down);
        SensorEvent {
            measured_at: world.time(),
            available_at: Micros(world.time().0.saturating_add(DELAY.0)),
            sample: SensorSample::Position(PositionFix {
                source: SourceId(1),
                position: world.state().position + self.axes * error,
                covariance: Covariance::from_standard_deviations::<length::meter>([2.0; 3]),
                lever_arm: Vec3::zeros(),
                is_reference: false,
            }),
        }
    }
    // --8<-- [end:message]

    fn normal(&mut self) -> f64 {
        StandardNormal.sample(&mut self.random)
    }

    /// The message that has arrived by now, if one has.
    fn listen(&mut self, world: &World) -> Option<SensorEvent> {
        if world.time().0.is_multiple_of(INTERVAL.0) {
            self.on_its_way = Some(self.measure(world));
        }
        self.on_its_way.take_if(|event| event.available_at <= world.time())
    }
}

/// Moments, and a number for each.
type Track = Vec<(f64, f64)>;

/// How far the vehicle is from its line, in metres, for each moment in seconds.
fn fly(mut finder: Option<Finder>, out: &mut impl Write) -> Result<Track, Box<dyn Error>> {
    let mut world = hovering(SEED)?;
    let speed = meters_per_second(5.0);
    let config = AutopilotConfig {
        plane: plane()?,
        start_actuators: [x500::hover_speed(); 4],
        samples_per_command: 5,
        outside: OutsideLimits::default(),
    };
    let mut autopilot = Autopilot::new(
        navigation(&world)?,
        PathFollower::new(x500::path_laws(speed)?.vector_field),
        x500::geometric()?,
        Multirotor::new(&x500::properties(), &x500::response())?,
        config,
    )?;
    let line = Leg::Line {
        from: point(0.0, 0.0, 150.0),
        to: point(1_000.0, 0.0, 150.0),
    };
    autopilot.follow(line, speed)?;

    let mut distances = Vec::new();
    let mut said = String::new();
    while world.time() < END {
        // --8<-- [start:step]
        let mut events = Vec::new();
        while let Some(event) = world.next()? {
            let is_lost = matches!(event.sample, SensorSample::Gnss(_)) && world.time() >= GNSS_ENDS;
            if !is_lost {
                events.push(event);
            }
        }
        if let Some(finder) = &mut finder {
            events.extend(finder.listen(&world));
        }
        let output = autopilot.step(world.time(), &events, &mut |_report| {});
        for aid in output.status.outside.iter() {
            let words = aid.to_string();
            if words != said {
                writeln!(out, "{:6.1} s: {words}", world.time().as_seconds())?;
                said = words;
            }
        }
        // --8<-- [end:step]
        world.command(&output.actuators)?;
        world.advance(Micros(world.time().0.saturating_add(SAMPLE.0)))?;
        let east = position(&world)?.east.get::<length::meter>();
        distances.push((world.time().as_seconds(), east.abs()));
    }
    Ok(distances)
}

fn main() -> ExampleResult {
    let mut out = stdout().lock();
    let with_finder = fly(Some(Finder::new()?), &mut out)?;
    let alone = fly(None, &mut out)?;
    for (name, track) in [("with it", &with_finder), ("without it", &alone)] {
        let farthest = track.iter().map(|(_, distance)| *distance).fold(0.0, f64::max);
        writeln!(out, "{name}: at most {farthest:.1} m from the line")?;
    }

    if wants_figure() {
        let thinned = |track: Track| track.into_iter().step_by(50);
        let figure = Figure::new("time (s)", "distance from the line (m)")
            .line("no other source", Color::Orange, thinned(alone))
            .line("positions from outside", Color::Blue, thinned(with_finder))
            .dashed("GNSS ends", Color::Grey, [(20.0, 0.0), (20.0, 60.0)]);
        writeln!(out, "wrote {}", figure.save("outside")?.display())?;
    }
    Ok(())
}
