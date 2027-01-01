//! Brant as the program that drives.

use std::io::{BufRead, Write, stdin, stdout};
use std::path::Path;

use brant::map::{Localizer, LocalizerConfig, OccupancyGrid, PoseHistory, ScanPoints};
use brant::route::{Guide, GuideConfig, Job, JobProgress, Speeds, Stop};
use brant::world::{FloorPlan, LidarRobot};
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::angle::degree;
use strapdown::uom::si::angular_velocity::radian_per_second;
use strapdown::uom::si::f64::{Angle, AngularVelocity, Length, Velocity};
use strapdown::uom::si::length::centimeter;
use strapdown::uom::si::velocity::meter_per_second;
use strapdown::{Micros, PlanarPose};

use crate::Result;
use crate::talk::{Turn, micros, wheel_pose, words};

/// The parts of Brant that take the robot from place to place on a map that it has.
struct Driver {
    map: OccupancyGrid,
    localizer: Localizer,
    history: PoseHistory,
    stops: Vec<Stop>,
    job: Option<Job>,
    /// Whether it may drive.
    is_going: bool,
}

impl Driver {
    fn new(map: OccupancyGrid) -> Result<Self> {
        let mut localizer = Localizer::new(&map, LocalizerConfig::default())?;
        let start = FloorPlan::office()?.start();
        localizer.start_at(&start, Length::new::<centimeter>(10.0), Angle::new::<degree>(3.0))?;
        Ok(Self {
            map,
            localizer,
            history: PoseHistory::new(Micros(500_000)),
            stops: Vec::new(),
            job: None,
            is_going: false,
        })
    }

    /// Takes a line, and says what to answer.
    fn hear(&mut self, line: &str) -> Result<Option<String>> {
        match words(line)? {
            ("goal", numbers) => {
                let [x, y] = numbers.try_into().map_err(|_| "a goal has two numbers")?;
                let place = Vector2::new(y, x);
                self.stops.push(Stop { place, heading: None });
            }
            ("go", numbers) => self.go(numbers.iter().sum())?,
            ("wheels", numbers) => {
                let [time, x, y, heading, ..] = numbers.as_slice() else {
                    return Err("too few numbers for the wheels".into());
                };
                self.history.push(micros(*time)?, wheel_pose(*x, *y, *heading))?;
            }
            ("scan", numbers) => return self.look(&Turn::new(&numbers)?).map(Some),
            _ => {}
        }
        Ok(None)
    }

    /// Sets out for the goal with this number, which is the next one.
    fn go(&mut self, number: f64) -> Result<()> {
        // If it is still on its way to the one before, that one took too long.
        let is_late = std::mem::replace(&mut self.is_going, true);
        if let (Some(job), false) = (&mut self.job, is_late) {
            job.carry_on();
            return Ok(());
        }
        let done = usize::try_from(micros(number)?.0)?;
        let guide = Guide::new(&self.map, GuideConfig::new(LidarRobot::radius()))?;
        self.job = Some(Job::new(guide, self.stops.iter().skip(done).copied().collect())?);
        Ok(())
    }

    /// Looks at a turn of the lidar, and says how to go on.
    fn look(&mut self, turn: &Turn) -> Result<String> {
        let history = &self.history;
        let pose_at = |time| history.at(time).unwrap_or_default();
        let whereabouts = self.localizer.step(&turn.view(), pose_at)?;
        let (Some(job), true) = (&mut self.job, self.is_going) else {
            return Ok(speeds(Speeds::default()));
        };
        let Some(located) = whereabouts.located() else {
            return Ok(speeds(looking_around()));
        };
        let points = ScanPoints::straighten(&turn.view(), &PlanarPose::default(), pose_at)?;
        let progress = job.step(&points, &located.pose)?;
        self.is_going = !matches!(progress, JobProgress::At(_) | JobProgress::GaveUp(..));
        Ok(match progress {
            JobProgress::At(_) => format!("{}\narrived", speeds(Speeds::default())),
            JobProgress::GaveUp(..) => format!("{}\ngave-up", speeds(Speeds::default())),
            _ => speeds(progress.speeds()),
        })
    }
}

/// The robot turns on the spot until it knows for sure where it is, as with `brant drive`.
fn looking_around() -> Speeds {
    Speeds {
        forward: Velocity::default(),
        turn_rate: AngularVelocity::new::<radian_per_second>(0.5),
    }
}

fn speeds(speeds: Speeds) -> String {
    format!(
        "speeds {} {}",
        speeds.forward.get::<meter_per_second>(),
        -speeds.turn_rate.get::<radian_per_second>()
    )
}

/// The processor time in seconds and the most memory in megabytes that this program has used, as Linux tells it.
fn cost() -> Result<(f64, f64)> {
    let stat = std::fs::read_to_string("/proc/self/stat")?;
    // After the name, which may have spaces, these are the 12th and the 13th, in hundredths of a second.
    let times = stat.rsplit(')').next().unwrap_or_default().split_whitespace();
    let times = times.skip(11).take(2).map(str::parse::<f64>);
    let time = times.sum::<std::result::Result<f64, _>>()? / 100.0;
    let status = std::fs::read_to_string("/proc/self/status")?;
    let most = status.lines().find_map(|line| line.strip_prefix("VmHWM:"));
    let most = most
        .and_then(|most| most.split_whitespace().next())
        .ok_or("no memory")?;
    Ok((time, most.parse::<f64>()? * 1.024e-3))
}

/// Does what the simulator says, until it ends.
pub(crate) fn drive(out: &Path) -> Result<()> {
    let mut driver = Driver::new(OccupancyGrid::load(out.join("map.yaml"))?)?;
    let mut said = stdout().lock();
    writeln!(said, "ready")?;
    let mut before = None;
    for line in stdin().lock().lines() {
        if let Some(answer) = driver.hear(&line?)? {
            writeln!(said, "{answer}")?;
        }
        if driver.is_going && before.is_none() {
            before = Some(cost()?.0);
        }
    }
    let (time, memory) = cost()?;
    let time = time - before.unwrap_or_default();
    std::fs::write(
        out.join("cost.json"),
        format!("{{\"processor_s\": {time}, \"memory_mb\": {memory}}}"),
    )?;
    Ok(())
}
