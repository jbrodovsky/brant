//! A lidar that turns and sees a slice of the room.

use std::collections::VecDeque;

use crate::map::LaserScan;
use rand_chacha::ChaCha12Rng;
use rand_core::SeedableRng;
use rand_distr::{Distribution, StandardNormal, StandardUniform};
use strapdown::nalgebra::{Rotation2, Vector2};
use strapdown::uom::si::angle::radian;
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length::{centimeter, meter};
use strapdown::{Micros, NavError, PlanarPose};
use strapdown_physics::Seed;

use crate::world::Scene;
use crate::world::error::{check_not_negative, check_positive};
use crate::world::geometry::{Place, towards};

/// Its number among the streams of random numbers of one seed. The sensors of `strapdown-physics` have those below it.
const LIDAR_STREAM: u64 = 100;

/// The random numbers of a lidar.
fn random_numbers(seed: Seed) -> ChaCha12Rng {
    let mut rng = ChaCha12Rng::seed_from_u64(seed.run);
    rng.set_stream(u64::from(seed.vehicle.0) << 32 | LIDAR_STREAM);
    rng
}

/// What a [`Lidar`] is like.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LidarConfig {
    /// How many beams one turn has.
    pub beams: u32,
    /// How long one turn takes.
    pub turn: Micros,
    /// Where the first beam points, from the forward axis of the sensor towards the right.
    pub first_angle: Angle,
    /// How far one turn goes: positive to the right, and negative to the left. A sensor that doesn't see all around sweeps
    /// less than a whole turn, and is taken to need the full time for it.
    pub sweep: Angle,
    /// It sees nothing nearer than this.
    pub smallest_range: Length,
    /// It sees nothing farther than this.
    pub largest_range: Length,
    /// The standard deviation of the noise of each range.
    pub noise: Length,
    /// How often a beam doesn't come back though something is there: 0.01 is one in a hundred. Black and shiny things do that.
    pub missing: f64,
    /// Where it is on the robot: ahead of the point that the robot's pose describes, to the right of it, and turned.
    pub mounting: PlanarPose,
    /// How long after the end of its turn a scan is available.
    pub delay: Micros,
}

impl LidarConfig {
    /// The kind of lidar that small robots have: 360 beams ten times a second, from 0.15 to 12 m, with 1 cm of noise. One
    /// beam in a hundred is missing, and a scan is available 5 ms after its end. It sits in the middle of the robot.
    ///
    /// These are round numbers for such sensors, and not those of one datasheet.
    pub fn small() -> Self {
        Self {
            beams: 360,
            turn: Micros(100_000),
            first_angle: Angle::new::<radian>(-std::f64::consts::PI),
            sweep: Angle::new::<radian>(std::f64::consts::TAU),
            smallest_range: Length::new::<meter>(0.15),
            largest_range: Length::new::<meter>(12.0),
            noise: Length::new::<centimeter>(1.0),
            missing: 0.01,
            mounting: PlanarPose::default(),
            delay: Micros(5_000),
        }
    }

    /// About what an LD19 does: 450 beams ten times a second, from 0.02 to 12 m, and the first one points ahead. The noise and the
    /// missing beams are those of [`small`](Self::small), and nobody has compared them with a real one yet.
    pub fn ld19() -> Self {
        Self {
            beams: 450,
            first_angle: Angle::new::<radian>(0.0),
            smallest_range: Length::new::<centimeter>(2.0),
            ..Self::small()
        }
    }

    /// About what an RPLIDAR C1 does: 500 beams ten times a second, from 0.05 to 12 m, and the first one points ahead. The noise
    /// and the missing beams are those of [`small`](Self::small), and nobody has compared them with a real one yet.
    pub fn rplidar_c1() -> Self {
        Self {
            beams: 500,
            first_angle: Angle::new::<radian>(0.0),
            smallest_range: Length::new::<centimeter>(5.0),
            ..Self::small()
        }
    }

    fn check(&self) -> Result<(), NavError> {
        if self.beams == 0 || self.turn == Micros(0) {
            return Err(NavError::Invalid {
                what: "lidar: no beams, or a turn without a duration",
            });
        }
        if !Place::new(&self.mounting).is_finite() {
            return Err(NavError::NonFinite { what: "lidar mounting" });
        }
        check_not_negative(self.first_angle.value.abs(), "lidar first angle")?;
        check_positive(self.sweep.value.abs(), "lidar sweep")?;
        check_not_negative(self.smallest_range.value, "lidar smallest range")?;
        check_positive((self.largest_range - self.smallest_range).value, "lidar largest range")?;
        check_not_negative(self.noise.value, "lidar noise")?;
        check_not_negative(self.missing, "lidar missing returns")?;
        if self.missing > 1.0 {
            return Err(NavError::Invalid {
                what: "lidar missing returns: more than 1, which is all of them",
            });
        }
        Ok(())
    }

    fn angle_step(&self) -> Angle {
        self.sweep / f64::from(self.beams)
    }
}

/// How a vehicle in the air carries its [`Lidar`]: not level, and above a floor that is.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Lean {
    /// How far it leans to the right.
    pub roll: Angle,
    /// How far its nose points up.
    pub pitch: Angle,
    /// How high the lidar is above the floor.
    pub height: Length,
}

/// The same in radians and metres.
#[derive(Clone, Copy, Debug)]
struct Leaning {
    roll: f64,
    pitch: f64,
    height: f64,
}

impl Leaning {
    /// Level, and with no floor to be seen.
    const LEVEL: Self = Self {
        roll: 0.0,
        pitch: 0.0,
        height: 0.0,
    };

    fn new(lean: &Lean) -> Result<Self, NavError> {
        let leaning = Self {
            roll: lean.roll.get::<radian>(),
            pitch: lean.pitch.get::<radian>(),
            height: lean.height.get::<meter>(),
        };
        if !(leaning.roll.is_finite() && leaning.pitch.is_finite() && leaning.height.is_finite()) {
            return Err(NavError::NonFinite { what: "lean" });
        }
        if leaning.height < 0.0 {
            return Err(NavError::Invalid { what: "lean" });
        }
        Ok(leaning)
    }

    fn towards(&self, later: &Self, part: f64) -> Self {
        let between = |from: f64, to: f64| from + (to - from) * part;
        Self {
            roll: between(self.roll, later.roll),
            pitch: between(self.pitch, later.pitch),
            height: between(self.height, later.height),
        }
    }

    fn is_level(&self) -> bool {
        self.roll == 0.0 && self.pitch == 0.0
    }

    /// Where something points that is `flat` on a level vehicle, ahead and to the right: these two along the floor, and how far down.
    fn turn(&self, flat: Vector2<f64>) -> (Vector2<f64>, f64) {
        let (right, down) = (flat.y * self.roll.cos(), flat.y * self.roll.sin());
        let ahead = flat.x * self.pitch.cos() + down * self.pitch.sin();
        (
            Vector2::new(ahead, right),
            down * self.pitch.cos() - flat.x * self.pitch.sin(),
        )
    }
}

/// One turn of a [`Lidar`].
#[derive(Clone, Debug, PartialEq)]
pub struct Scan {
    /// When it can first be used.
    pub available_at: Micros,
    started_at: Micros,
    duration: Micros,
    config: LidarConfig,
    ranges: Vec<Option<Length>>,
}

impl Scan {
    /// The scan as whatever uses it takes it.
    pub fn view(&self) -> LaserScan<'_> {
        LaserScan {
            started_at: self.started_at,
            duration: self.duration,
            first_angle: self.config.first_angle,
            angle_step: self.config.angle_step(),
            smallest_range: self.config.smallest_range,
            largest_range: self.config.largest_range,
            ranges: &self.ranges,
        }
    }
}

/// A simulated 2D lidar.
///
/// Its beams go out one after the other, each from where the robot is at that moment. So the scan of a robot that moves is
/// smeared, as a real one is: a robot that turns with 1 rad/s has turned by 6 degrees between the first and the last beam.
///
/// The noise comes from a seed. The same seed, the same way and the same room give the same scans, bit for bit.
///
/// # Examples
///
/// ```
/// use strapdown::Micros;
/// use strapdown_physics::Seed;
/// use brant::world::{FloorPlan, Lidar, LidarConfig, Scene};
///
/// let scene = Scene::new(FloorPlan::office()?);
/// let mut lidar = Lidar::new(LidarConfig::small(), Seed::single(1))?;
/// let pose = scene.plan().start();
/// // A robot that stands still for half a second.
/// let mut scans = 0;
/// for step in 0..=50 {
///     lidar.observe(Micros(step * 10_000), &pose, &scene)?;
///     while let Some(scan) = lidar.next_scan() {
///         assert_eq!(scan.view().ranges.len(), 360);
///         scans += 1;
///     }
/// }
/// // The fifth is over but still on its way.
/// assert_eq!(scans, 4);
/// # Ok::<(), brant::world::WorldError>(())
/// ```
#[derive(Clone, Debug)]
pub struct Lidar {
    config: LidarConfig,
    rng: ChaCha12Rng,
    /// When the robot was last seen, and where.
    seen: Option<(Micros, Place, Leaning)>,
    /// When the present turn began. `None` before the first one, and if the clock can't count as far as the next one.
    started_at: Option<Micros>,
    /// The ranges of the present turn so far.
    ranges: Vec<Option<Length>>,
    /// Scans that haven't been taken, the oldest first.
    ready: VecDeque<Scan>,
}

impl Lidar {
    /// A lidar that begins its first turn when it first [observes](Self::observe).
    ///
    /// # Errors
    ///
    /// Returns [`NavError::NonFinite`] or [`NavError::Invalid`] if a number of `config` can't be used.
    pub fn new(config: LidarConfig, seed: Seed) -> Result<Self, NavError> {
        config.check()?;
        Ok(Self {
            config,
            rng: random_numbers(seed),
            seen: None,
            started_at: None,
            ranges: Vec::new(),
            ready: VecDeque::new(),
        })
    }

    /// Sends out every beam that is due until `now`, when the robot is at `pose`.
    ///
    /// Between two calls the robot is taken to move in a straight line and to turn steadily, and the room to stay as it is
    /// now. So call this after each step of the simulation, such as every 10 ms. The heading must not jump by a whole turn,
    /// and that of a simulated rover doesn't.
    ///
    /// # Errors
    ///
    /// Returns [`NavError::TimeMismatch`] if `now` is before the last call, and [`NavError::NonFinite`] if the pose isn't
    /// finite. Nothing has changed then.
    pub fn observe(&mut self, now: Micros, pose: &PlanarPose, scene: &Scene) -> Result<(), NavError> {
        self.watch(now, pose, Leaning::LEVEL, scene)
    }

    /// The same for a vehicle that leans, as a multirotor does whenever it speeds up or slows down.
    ///
    /// **A beam that doesn't go out level makes a wall seem further away, and may end on the floor.** The scan doesn't say so, as
    /// that of a real lidar doesn't. The floor is level, and all walls reach up to any height.
    ///
    /// # Errors
    ///
    /// Those of [`observe`](Self::observe), also if a number of the `lean` isn't finite.
    pub fn observe_leaning(
        &mut self,
        now: Micros,
        pose: &PlanarPose,
        lean: &Lean,
        scene: &Scene,
    ) -> Result<(), NavError> {
        self.watch(now, pose, Leaning::new(lean)?, scene)
    }

    fn watch(&mut self, now: Micros, pose: &PlanarPose, lean: Leaning, scene: &Scene) -> Result<(), NavError> {
        let place = Place::new(pose);
        if !place.is_finite() {
            return Err(NavError::NonFinite { what: "robot pose" });
        }
        let (before, from, leant) = *self.seen.get_or_insert_with(|| {
            self.started_at = Some(now);
            (now, place, lean)
        });
        let passed = now.since(before).ok_or(NavError::TimeMismatch {
            expected: before,
            found: now,
        })?;
        while let Some(due) = self.next_beam_at().filter(|due| *due <= now) {
            let part = due.since(before).unwrap_or_default().as_seconds() / passed.as_seconds();
            // Not a number if no time has passed.
            let part = if part.is_finite() { part } else { 1.0 };
            self.send_beam(&from.towards(&place, part), &leant.towards(&lean, part), scene);
        }
        self.seen = Some((now, place, lean));
        Ok(())
    }

    /// The next scan that is available, or `None` if there is none for now.
    pub fn next_scan(&mut self) -> Option<Scan> {
        let (now, ..) = self.seen?;
        let is_available = self.ready.front()?.available_at <= now;
        is_available.then(|| self.ready.pop_front()).flatten()
    }

    /// When the next beam goes out, or `None` if that is later than the clock can count.
    fn next_beam_at(&self) -> Option<Micros> {
        // With 128 bits, no turn is too long to be multiplied.
        let turn = u128::from(self.config.turn.0);
        let since_start = turn
            .saturating_mul(self.ranges.len() as u128)
            .checked_div(u128::from(self.config.beams))?;
        let since_start = u64::try_from(since_start).ok()?;
        self.started_at?.0.checked_add(since_start).map(Micros)
    }

    /// Measures one range from where the robot is, and ends the turn if it was the last.
    fn send_beam(&mut self, robot: &Place, lean: &Leaning, scene: &Scene) {
        let config = &self.config;
        let angle = config.first_angle + config.angle_step() * self.ranges.len() as f64;
        // Drawn for every beam, so that a wall more or less changes nothing for the other beams.
        let noise: f64 = StandardNormal.sample(&mut self.rng);
        let luck: f64 = StandardUniform.sample(&mut self.rng);
        let reach = config.largest_range.get::<meter>();
        let mounting = Place::new(&config.mounting);
        let distance = if lean.is_level() {
            let sensor = robot.of_mounted(&mounting);
            scene.cast(sensor.position, towards(sensor.heading + angle.get::<radian>()), reach)
        } else {
            leaning_distance(robot, lean, &mounting, angle.get::<radian>(), reach, scene)
        };
        let range = distance
            .filter(|_| luck >= config.missing)
            .map(|range| Length::new::<meter>(range) + config.noise * noise)
            .filter(|range| (config.smallest_range..=config.largest_range).contains(range));
        self.ranges.push(range);
        if self.ranges.len() as u64 >= u64::from(config.beams) {
            self.end_turn();
        }
    }

    /// Hands over the turn that is over, and begins the next one.
    fn end_turn(&mut self) {
        let ends_at = self.next_beam_at();
        let ranges = std::mem::take(&mut self.ranges);
        if let Some(started_at) = std::mem::replace(&mut self.started_at, ends_at) {
            let ends_at = ends_at.unwrap_or(Micros(u64::MAX));
            self.ready.push_back(Scan {
                available_at: Micros(ends_at.0.saturating_add(self.config.delay.0)),
                started_at,
                duration: self.config.turn,
                config: self.config,
                ranges,
            });
        }
    }
}

/// How far a beam at this `angle` goes to the next wall or to the floor, from a lidar at `mounting` on a robot that leans.
fn leaning_distance(
    robot: &Place,
    lean: &Leaning,
    mounting: &Place,
    angle: f64,
    reach: f64,
    scene: &Scene,
) -> Option<f64> {
    let to_the_room = Rotation2::new(robot.heading);
    let (offset, offset_down) = lean.turn(mounting.position);
    let (ahead, down) = lean.turn(towards(mounting.heading + angle));
    // The part of the beam that runs along the floor.
    let level = ahead.norm();
    let wall = (level > 0.0)
        .then(|| {
            scene
                .cast(
                    robot.position + to_the_room * offset,
                    to_the_room * ahead / level,
                    reach * level,
                )
                .map(|distance| distance / level)
        })
        .flatten();
    let sensor_height = lean.height - offset_down;
    let floor = (down > 0.0 && sensor_height >= 0.0)
        .then(|| sensor_height / down)
        .filter(|distance| *distance <= reach);
    [wall, floor].into_iter().flatten().reduce(f64::min)
}
