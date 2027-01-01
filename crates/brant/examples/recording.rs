//! Makes a map from a recording, and writes where the robot was. `scoreboard/` runs it to compare the [`Mapper`] with others.
//!
//! ```bash
//! cargo run --release -p brant --features world --example recording -- <folder> <out>
//! ```
//!
//! The folder has `scans.csv`, with the time in microseconds, the angle of the first beam, that between two, the number of beams, and
//! how far each went, and `odometry.csv`, with the time in seconds and the pose of the wheels. Angles are in radians and count to the
//! left, and distances are in metres. `out` gets `live.csv`, with where the robot was believed to be when each scan
//! came, and `final.csv`, with the places of its way after the last correction.

use std::error::Error;
use std::fs::{self, File};
use std::io::{BufRead, BufReader, Write};
use std::path::{Path, PathBuf};

use brant::map::{LaserScan, Mapper, MapperConfig, PoseHistory};
use strapdown::uom::si::angle::radian;
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length::meter;
use strapdown::{Micros, PlanarPose};

type Result<T> = std::result::Result<T, Box<dyn Error>>;

/// The lidar, a Hokuyo UTM-30LX on a PR2: how far it sees, in metres, and how long it takes from beam to beam, in microseconds.
const RANGES: (f64, f64) = (0.05, 30.0);
const BEAM_US: f64 = 17.361_111;
/// How far in front of the middle of the robot it is, in metres.
const FORWARD: f64 = 0.275;

/// The numbers of a line.
fn numbers(line: &str) -> Result<Vec<f64>> {
    Ok(line.split(',').map(str::parse).collect::<std::result::Result<_, _>>()?)
}

/// A whole number of microseconds.
fn micros(time: f64) -> Result<Micros> {
    Ok(Micros(format!("{time:.0}").parse()?))
}

/// A pose from one that counts to the left.
fn pose([x, y, heading]: [f64; 3]) -> PlanarPose {
    PlanarPose {
        north: Length::new::<meter>(x),
        east: Length::new::<meter>(-y),
        heading: Angle::new::<radian>(-heading),
    }
}

/// A line with a time in seconds and a pose that counts to the left.
fn line(time: Micros, pose: &PlanarPose) -> String {
    let (x, y, heading) = (
        pose.north.get::<meter>(),
        -pose.east.get::<meter>(),
        -pose.heading.get::<radian>(),
    );
    format!("{:.6},{x:.6},{y:.6},{heading:.7}\n", time.as_seconds())
}

/// The odometry of the wheels.
fn wheels(path: &Path) -> Result<Vec<(Micros, PlanarPose)>> {
    let text = fs::read_to_string(path)?;
    let poses = text.lines().map(|line| {
        let [time, x, y, heading] = numbers(line)?.try_into().map_err(|_| "a pose has four numbers")?;
        Ok((micros(time * 1e6)?, pose([x, y, heading])))
    });
    poses.collect()
}

/// How far each beam went, if something came back.
fn ranges(numbers: &[f64]) -> Vec<Option<Length>> {
    let is_seen = |range: &f64| (RANGES.0..RANGES.1).contains(range);
    let seen = |range: &f64| is_seen(range).then(|| Length::new::<meter>(*range));
    numbers.iter().map(seen).collect()
}

/// A scan of the lidar, from a line of `scans.csv`: its start, its first angle and the step between two, and how far each beam went.
struct Scan {
    started_at: Micros,
    duration: Micros,
    angles: [f64; 2],
    ranges: Vec<Option<Length>>,
}

impl Scan {
    /// Reads one line.
    fn read(line: &str) -> Result<Self> {
        let numbers = numbers(line)?;
        let [time, first_angle, step, count, seen @ ..] = numbers.as_slice() else {
            return Err("a scan has at least four numbers".into());
        };
        Ok(Self {
            started_at: micros(*time)?,
            duration: micros(count * BEAM_US)?,
            angles: [*first_angle, *step],
            ranges: ranges(seen),
        })
    }

    /// The scan as the mapper takes it.
    fn as_scan(&self) -> LaserScan<'_> {
        let [first_angle, step] = self.angles.map(|angle| Angle::new::<radian>(-angle));
        LaserScan {
            started_at: self.started_at,
            duration: self.duration,
            first_angle,
            angle_step: step,
            smallest_range: Length::new::<meter>(RANGES.0),
            largest_range: Length::new::<meter>(RANGES.1),
            ranges: &self.ranges,
        }
    }
}

/// The mapper, and the wheels that it asks how the robot moved.
struct Run<Wheels> {
    mapper: Mapper,
    wheels: Wheels,
    known_until: Micros,
    history: PoseHistory,
}

impl<Wheels: Iterator<Item = (Micros, PlanarPose)>> Run<Wheels> {
    /// Starts where the recording does.
    fn new(wheels: Wheels) -> Result<Self> {
        let mut config = MapperConfig::default();
        config.odometry.mounting = pose([FORWARD, 0.0, 0.0]);
        let mapper = Mapper::new(&PlanarPose::default(), config)?;
        let history = PoseHistory::new(Micros(1_000_000));
        Ok(Self {
            mapper,
            wheels,
            known_until: Micros(0),
            history,
        })
    }

    /// Hears of the wheels until after a time, because the robot also moved during the scan.
    fn hear_wheels(&mut self, end: Micros) -> Result<()> {
        while self.known_until < end {
            let Some((time, pose)) = self.wheels.next() else { break };
            self.history.push(time, pose)?;
            self.known_until = time;
        }
        Ok(())
    }

    /// Adds a scan, and gives the time of its end.
    fn step(&mut self, scan: &LaserScan<'_>) -> Result<Micros> {
        let end = scan.beams().last().ok_or("an empty scan")?.time;
        self.hear_wheels(end)?;
        let history = &self.history;
        self.mapper.step(scan, |time| history.at(time).unwrap_or_default())?;
        Ok(end)
    }
}

fn main() -> Result<()> {
    let folders: Vec<PathBuf> = std::env::args_os().skip(1).map(PathBuf::from).collect();
    let [from, out] = folders.as_slice() else {
        return Err("which folder has the recording, and where should the ways go?".into());
    };
    let mut run = Run::new(wheels(&from.join("odometry.csv"))?.into_iter())?;
    let (mut live, mut times) = (String::new(), Vec::new());
    for text in BufReader::new(File::open(from.join("scans.csv"))?).lines() {
        let scan = Scan::read(&text?)?;
        if scan.ranges.is_empty() {
            continue;
        }
        let end = run.step(&scan.as_scan())?;
        live.push_str(&line(end, &run.mapper.pose()));
        times.resize(run.mapper.way().count(), end);
    }
    let last: String = times
        .iter()
        .zip(run.mapper.way())
        .map(|(time, pose)| line(*time, &pose))
        .collect();
    fs::create_dir_all(out)?;
    fs::write(out.join("live.csv"), live)?;
    fs::write(out.join("final.csv"), last)?;
    run.mapper.map()?.save(out.join("map.yaml"))?;
    writeln!(
        std::io::stdout(),
        "{} loops, {} corrections",
        run.mapper.loops(),
        run.mapper.corrections()
    )?;
    Ok(())
}
