//! GNSS that is led astray: a simulated x500 flies along a long line, once with GNSS as its best source of positions and
//! once with another one.

use std::error::Error;
use std::io::{Write, stdout};

use brant_examples::figure::{Color, Figure};
use brant_examples::setup::{meters_per_second, place};
use brant_examples::x500::{SAMPLE, World, hovering, navigation, plane, point, position};
use brant_examples::{ExampleResult, wants_figure};
use brant_flight::{
    Autopilot, AutopilotConfig, Leg, Multirotor, OutsideLimits, PathFollower, PositionSource, SourceRanking, x500,
};
use rand_chacha::ChaCha12Rng;
use rand_core::SeedableRng;
use rand_distr::{Distribution, StandardNormal};
use strapdown::uom::si::length;
use strapdown::{
    Covariance, Ecef, Micros, NavError, Ned, Plant, PositionFix, Rot, SensorEvent, SensorSample, SensorSource,
    SourceId, Vec3,
};

const SEED: u64 = 1;
/// From when on the fixes of GNSS move away.
const ASTRAY: Micros = Micros(20_000_000);
/// How fast they do, in m/s to the east.
const DRIFT: f64 = 0.5;
const END: Micros = Micros(120_000_000);
const OTHER: PositionSource = PositionSource::Outside(SourceId(1));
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
fn fly(best_first: &[PositionSource], out: &mut impl Write) -> Result<Track, Box<dyn Error>> {
    let (mut world, mut finder) = (hovering(SEED)?, Finder::new()?);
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
    autopilot.rank_sources(SourceRanking::new(best_first)?);
    let line = Leg::Line {
        from: point(0.0, 0.0, 150.0),
        to: point(1_000.0, 0.0, 150.0),
    };
    autopilot.follow(line, speed)?;

    let mut distances = Vec::new();
    let mut said = String::new();
    while world.time() < END {
        let mut events = Vec::new();
        while let Some(mut event) = world.next()? {
            if let SensorSample::Gnss(fix) = &mut event.sample {
                let off = DRIFT * (world.time().as_seconds() - ASTRAY.as_seconds()).max(0.0);
                fix.position = fix.position + finder.axes * Vec3::north_east_down::<length::meter>(0.0, off, 0.0);
            }
            events.push(event);
        }
        events.extend(finder.listen(&world));
        let output = autopilot.step(world.time(), &events, &mut |_report| {});
        if let Some(gnss) = output.status.gnss {
            let words = gnss.to_string();
            if words != said {
                writeln!(out, "{:6.1} s: GNSS: {words}", world.time().as_seconds())?;
                said = words;
            }
        }
        world.command(&output.actuators)?;
        world.advance(Micros(world.time().0.saturating_add(SAMPLE.0)))?;
        let east = position(&world)?.east.get::<length::meter>();
        distances.push((world.time().as_seconds(), east.abs()));
    }
    Ok(distances)
}

fn main() -> ExampleResult {
    let mut out = stdout().lock();
    writeln!(out, "The other source first:")?;
    let other_first = fly(&[OTHER, PositionSource::Gnss], &mut out)?;
    writeln!(out, "GNSS first:")?;
    let gnss_first = fly(&[PositionSource::Gnss, OTHER], &mut out)?;
    for (name, track) in [("the other source first", &other_first), ("GNSS first", &gnss_first)] {
        let farthest = track.iter().map(|(_, distance)| *distance).fold(0.0, f64::max);
        writeln!(out, "{name}: at most {farthest:.1} m from the line")?;
    }

    if wants_figure() {
        let thinned = |track: Track| track.into_iter().step_by(100);
        let figure = Figure::new("time (s)", "distance from the line (m)")
            .line("GNSS first", Color::Orange, thinned(gnss_first))
            .line("the other source first", Color::Blue, thinned(other_first))
            .dashed("GNSS is led astray", Color::Grey, [(20.0, 0.0), (20.0, 45.0)]);
        writeln!(out, "wrote {}", figure.save("ranking")?.display())?;
    }
    Ok(())
}
