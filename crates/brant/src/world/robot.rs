//! A robot with a lidar in a simulated room.

use strapdown::nalgebra::{Rotation2, UnitQuaternion, Vector2};
use strapdown::uom::si::angle::{degree, radian};
use strapdown::uom::si::angular_velocity::radian_per_second;
use strapdown::uom::si::f64::{Angle, AngularVelocity, Length, Velocity};
use strapdown::uom::si::length::meter;
use strapdown::uom::si::velocity::meter_per_second;
use strapdown::{
    DifferentialDrive, GaussMarkov, MagneticField, Micros, NavError, Ned, PlanarConfig, PlanarMagnetometer,
    PlanarNavigator, PlanarPose, PlanarStart, Plant, Rot, SensorEvent, SensorSource, SourceId, TangentPlane, Vec3,
    WheelRates,
};
use strapdown_physics::{
    BodyState, DifferentialRover, GnssErrors, ImuErrors, MagErrors, OdometryErrors, RoverConfig, Seed, SensorErrors,
    SensorSuite, SimulatedPlant,
};

use crate::world::geometry::Place;
use crate::world::{Body, FloorPlan, Footprint, Lidar, LidarConfig, Scan, Scene, Surroundings};

/// How often the simulation looks at the robot.
const TICK: Micros = Micros(10_000);
/// The time from one sample of the IMU to the next.
const IMU_INTERVAL: Micros = Micros(4_000);

/// North and east in metres.
pub fn position(pose: &PlanarPose) -> Vector2<f64> {
    Vector2::new(pose.north.get::<meter>(), pose.east.get::<meter>())
}

/// Checks that a place to go to is finite.
fn check_place(place: Vector2<f64>) -> Result<(), NavError> {
    let is_finite = place.iter().all(|number| number.is_finite());
    is_finite
        .then_some(())
        .ok_or(NavError::NonFinite { what: "place to go to" })
}

/// Which encoder readings are whose, for estimators.
pub const WHEELS: SourceId = SourceId(1);

/// An estimator that knows where the robot starts, to 1 cm and half a degree.
///
/// # Errors
///
/// Returns an error if the pose isn't finite.
pub fn navigator(start: PlanarPose) -> Result<PlanarNavigator, NavError> {
    MotionSensors::wheels().navigator(start)
}

/// A GNSS receiver on a robot.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GnssReceiver {
    /// Its errors, how often it measures, and where its antenna is.
    pub errors: GnssErrors,
    /// How long after it was measured a fix is available.
    pub delay: Micros,
}

/// A magnetometer on a robot.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Magnetometer {
    /// Its errors and how often it measures.
    pub errors: MagErrors,
    /// The Earth's field around the robot, which the estimator knows, too.
    pub field: Vec3<Ned, MagneticField>,
}

/// The part of a receiver's errors that lasts, as the navigator is told of it. It has one number for north and east, so it gets the larger.
fn lasting_error(errors: &GnssErrors) -> Option<GaussMarkov<Length>> {
    let lasting = errors.lasting?;
    let [north, east, _] = lasting.position_ned;
    let deviation = north.max(east);
    (deviation > Length::default()).then_some(GaussMarkov {
        deviation,
        time_constant: lasting.position_time_constant,
    })
}

/// What shows a robot how it moves, with the errors of each: an IMU, up to two odometry sensors, or any mix of them. Outdoors, a GNSS
/// receiver can show it where it is, and a magnetometer where it points.
///
/// # Examples
///
/// A robot whose wheels have an IMU beside them:
///
/// ```
/// use brant::world::MotionSensors;
/// use strapdown::PlanarPose;
/// use strapdown_physics::ImuErrors;
///
/// let sensors = MotionSensors { imu: Some(ImuErrors::bmi088()), ..MotionSensors::wheels() };
/// let navigator = sensors.navigator(PlanarPose::default())?;
/// # Ok::<(), strapdown::NavError>(())
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotionSensors {
    /// The IMU, which measures 250 times a second.
    pub imu: Option<ImuErrors>,
    /// What shows how fast the robot moves and turns.
    pub odometry: [Option<OdometryErrors>; 2],
    /// The GNSS receiver. It says nothing about a place that is nowhere on the Earth, so with one the floor has to be
    /// [there](LidarRobot::on_plane).
    pub gnss: Option<GnssReceiver>,
    /// The magnetometer. Buildings are simulated without steel, so in one it does better than a real one.
    pub mag: Option<Magnetometer>,
}

impl MotionSensors {
    /// Encoders on small wheels, 50 times a second, and nothing else. They were measured a little wrong, differently for
    /// each seed: typically, the distance is off by 0.5% and turns are by 1%.
    pub fn wheels() -> Self {
        Self {
            imu: None,
            odometry: [Some(encoders()), None],
            gnss: None,
            mag: None,
        }
    }

    /// An estimator that is told of these sensors, and that knows where the robot starts, to 1 cm and half a degree.
    ///
    /// # Errors
    ///
    /// Returns an error if the pose isn't finite or the IMU has no noise.
    pub fn navigator(&self, start: PlanarPose) -> Result<PlanarNavigator, NavError> {
        self.navigator_from(PlanarStart {
            time: Micros(0),
            pose: start,
            position_sigma: Length::new::<meter>(0.01),
            heading_sigma: Angle::new::<degree>(0.5),
        })
    }

    /// The same for a robot that knows as much of its start as `start` says.
    ///
    /// # Errors
    ///
    /// Returns an error if a number of the start can't be used or the IMU has no noise.
    pub fn navigator_from(&self, start: PlanarStart) -> Result<PlanarNavigator, NavError> {
        self.navigator_on(TangentPlane::local(), start)
    }

    /// The same for a floor on this `plane`, which can be one on the Earth. The start is north and east of its origin.
    ///
    /// # Errors
    ///
    /// As for [`navigator_from`](Self::navigator_from). It is also an error to have GNSS on a local plane.
    pub fn navigator_on(&self, plane: TangentPlane, start: PlanarStart) -> Result<PlanarNavigator, NavError> {
        self.check_on(&plane)?;
        let lever_arm = self.gnss.map_or_else(Vec3::zeros, |gnss| gnss.errors.lever_arm);
        let config = PlanarConfig {
            gnss_lever_arm: lever_arm,
            gnss_error: self.gnss.and_then(|gnss| lasting_error(&gnss.errors)),
            magnetometer: self.mag.map(|mag| PlanarMagnetometer::new(mag.field)),
            ..PlanarConfig::new(plane)
        };
        let config = self.imu.map_or(config, |imu| PlanarConfig {
            accel_noise: imu.accel_noise,
            gyro_noise: imu.gyro_noise,
            accel_bias_walk: imu.accel_bias_walk,
            gyro_bias_walk: imu.gyro_bias_walk,
            ..config
        });
        PlanarNavigator::new(config, start)
    }

    /// Refuses a GNSS receiver on a plane that is nowhere on the Earth.
    const fn check_on(&self, plane: &TangentPlane) -> Result<(), NavError> {
        if self.gnss.is_some() && plane.is_local() {
            return Err(NavError::Invalid {
                what: "GNSS receiver: the floor is nowhere on the Earth",
            });
        }
        Ok(())
    }

    /// The simulated sensors. Those of a robot without an IMU have one too, which nobody asks.
    fn suite(&self, seed: Seed) -> Result<SensorSuite, NavError> {
        let errors = SensorErrors {
            odometry: self.odometry,
            gnss: self.gnss.map(|gnss| gnss.errors),
            gnss_delay: self.gnss.map_or(Micros(0), |gnss| gnss.delay),
            mag: self.mag.map(|mag| mag.errors),
            ..SensorErrors::new(self.imu.unwrap_or_else(ImuErrors::bmi088))
        };
        SensorSuite::new(errors, seed)
    }
}

/// How many whole ticks there are until `time`, and which part of the next.
fn ticks_until(time: Micros) -> (usize, f64) {
    let ticks = time.0.checked_div(TICK.0).unwrap_or(0);
    let part = time.0.checked_rem(TICK.0).unwrap_or(0) as f64 / TICK.0 as f64;
    (usize::try_from(ticks).unwrap_or(usize::MAX), part)
}

/// How a robot at `to` looks from one at `from`: `north` is forward of it, and `east` is to its right.
pub fn seen_from(from: &PlanarPose, to: &PlanarPose) -> PlanarPose {
    let way = Rotation2::new(-from.heading.get::<radian>()) * (position(to) - position(from));
    PlanarPose {
        north: Length::new::<meter>(way.x),
        east: Length::new::<meter>(way.y),
        heading: to.heading - from.heading,
    }
}

/// How a robot at `pose` drives towards a place: at up to 0.5 m/s, and more slowly the more it has to turn.
fn speeds(pose: &PlanarPose, place: Vector2<f64>) -> (Velocity, AngularVelocity) {
    let way = Rotation2::new(-pose.heading.get::<radian>()) * (place - position(pose));
    let angle = way.y.atan2(way.x);
    (
        Velocity::new::<meter_per_second>(0.5 * (1.0 - angle.abs()).max(0.0)),
        AngularVelocity::new::<radian_per_second>((3.0 * angle).clamp(-1.0, 1.0)),
    )
}

/// Something that a sensor of the robot saw.
#[derive(Clone, Debug)]
pub enum Seen {
    /// A turn of the lidar.
    Scan(Scan),
    /// A reading of what shows how it moves, such as the odometry of its wheels.
    Sensor(SensorEvent),
}

fn encoders() -> OdometryErrors {
    OdometryErrors {
        source: WHEELS,
        forward: Some(Velocity::new::<meter_per_second>(0.01)),
        // The wheels don't slide to the side.
        right: Some(Velocity::new::<meter_per_second>(0.01)),
        turn_rate: Some(AngularVelocity::new::<radian_per_second>(0.05)),
        speed_scale: 0.005,
        turn_scale: 0.01,
        interval: Micros(20_000),
        first_at: Micros(0),
        delay: Micros(0),
    }
}

/// The wheels of the small robot.
fn small_wheels() -> Result<DifferentialDrive, NavError> {
    DifferentialDrive::new(Length::new::<meter>(0.033), Length::new::<meter>(0.16))
}

/// A small round robot on two wheels with encoders and a lidar, in a building.
///
/// It drives as it is told, also through a wall. [`is_at_a_wall`](Self::is_at_a_wall) says whether it touches one.
///
/// # Examples
///
/// ```
/// use brant::world::{FloorPlan, LidarConfig, LidarRobot, Seen};
/// use strapdown::nalgebra::Vector2;
/// use strapdown_physics::Seed;
///
/// let mut robot = LidarRobot::new(FloorPlan::office()?, LidarConfig::small(), Seed::single(1))?;
/// let seen = robot.drive_to(Vector2::new(5.5, 3.0))?;
/// let scans = seen.iter().filter(|seen| matches!(seen, Seen::Scan(_))).count();
/// assert!(scans > 30);
/// assert!(!robot.is_at_a_wall()?);
/// # Ok::<(), brant::world::WorldError>(())
/// ```
#[derive(Debug)]
pub struct LidarRobot {
    scene: Scene,
    rover: DifferentialRover,
    wheels: DifferentialDrive,
    lidar: Lidar,
    /// Where it truly was after each tick.
    poses: Vec<PlanarPose>,
    /// The same in the frame of its plane, and how it moved.
    states: Vec<BodyState>,
}

impl LidarRobot {
    /// A robot that stands at the start of the floor plan. Its lidar begins its first turn with the first tick.
    ///
    /// # Errors
    ///
    /// Returns an error if the simulator refuses a setting.
    pub fn new(plan: FloorPlan, lidar: LidarConfig, seed: Seed) -> Result<Self, NavError> {
        Self::with_sensors(plan, lidar, &MotionSensors::wheels(), seed)
    }

    /// The same, with other sensors that show how it moves.
    ///
    /// # Errors
    ///
    /// Returns an error if the simulator refuses a setting.
    pub fn with_sensors(
        plan: FloorPlan,
        lidar: LidarConfig,
        sensors: &MotionSensors,
        seed: Seed,
    ) -> Result<Self, NavError> {
        Self::on_plane(plan, TangentPlane::local(), lidar, sensors, seed)
    }

    /// The same as [`with_sensors`](Self::with_sensors) in a building whose floor is on this `plane`. On the Earth, the sensors feel how
    /// it turns.
    ///
    /// # Errors
    ///
    /// Returns an error if the simulator refuses a setting.
    pub fn on_plane(
        plan: FloorPlan,
        plane: TangentPlane,
        lidar: LidarConfig,
        sensors: &MotionSensors,
        seed: Seed,
    ) -> Result<Self, NavError> {
        Self::with_base(plan, plane, small_wheels()?, lidar, sensors, seed)
    }

    /// The same as [`new`](Self::new) with other wheels, such as those of a robot base that you have.
    ///
    /// [`radius`](Self::radius) is still that of the small robot.
    ///
    /// # Errors
    ///
    /// As for [`new`](Self::new).
    pub fn with_wheels(
        plan: FloorPlan,
        wheels: DifferentialDrive,
        lidar: LidarConfig,
        seed: Seed,
    ) -> Result<Self, NavError> {
        Self::with_base(
            plan,
            TangentPlane::local(),
            wheels,
            lidar,
            &MotionSensors::wheels(),
            seed,
        )
    }

    fn with_base(
        plan: FloorPlan,
        plane: TangentPlane,
        wheels: DifferentialDrive,
        lidar: LidarConfig,
        sensors: &MotionSensors,
        seed: Seed,
    ) -> Result<Self, NavError> {
        sensors.check_on(&plane)?;
        let config = RoverConfig {
            imu_interval: sensors.imu.map(|_| IMU_INTERVAL),
            magnetic_field: sensors.mag.map(|mag| mag.field),
            ..RoverConfig::new(plane, wheels)
        };
        let sensors = sensors.suite(seed)?;
        let start = plan.start();
        let rover = DifferentialRover::new(config, sensors, Micros(0), start)?;
        Ok(Self {
            states: vec![rover.true_state()],
            rover,
            wheels,
            lidar: Lidar::new(lidar, seed)?,
            poses: vec![start],
            scene: Scene::new(plan),
        })
    }

    /// Puts what is in `surroundings` around it in its building. See [`Scene::among`].
    pub fn put_among(&mut self, surroundings: &Surroundings) {
        self.scene = Self::scene_among(self.scene.plan().clone(), surroundings);
    }

    /// What such a robot would see and touch in this building with what is in `surroundings`. See [`Scene::among`].
    pub fn scene_among(plan: FloorPlan, surroundings: &Surroundings) -> Scene {
        Scene::among(plan, surroundings, Self::lidar_height(), Self::height())
    }

    /// Puts it into another building at the same place, such as one in which somebody has moved a box. Nothing but its walls is there.
    pub fn change_plan(&mut self, plan: FloorPlan) {
        self.scene = Scene::new(plan);
    }

    /// Goes on for 10 ms with these speeds of its wheels, and hands over what its sensors saw.
    ///
    /// # Errors
    ///
    /// Returns an error if the simulator can't go on.
    pub fn tick(&mut self, rates: &WheelRates) -> Result<Vec<Seen>, NavError> {
        let now = Micros(self.now().0.saturating_add(TICK.0));
        self.rover.command(rates)?;
        self.rover.advance(now)?;
        let pose = self.rover.pose();
        self.poses.push(pose);
        self.states.push(self.rover.true_state());
        self.lidar.observe(now, &pose, &self.scene)?;
        let mut seen = Vec::new();
        while let Some(event) = self.rover.next()? {
            seen.push(Seen::Sensor(event));
        }
        seen.extend(std::iter::from_fn(|| self.lidar.next_scan()).map(Seen::Scan));
        Ok(seen)
    }

    /// Goes on for 10 ms with this speed ahead and this turn rate, and hands over what its sensors saw.
    ///
    /// # Errors
    ///
    /// Returns an error if the simulator can't go on.
    pub fn go(&mut self, forward: Velocity, turn_rate: AngularVelocity) -> Result<Vec<Seen>, NavError> {
        self.tick(&self.wheels.wheel_rates(forward, turn_rate))
    }

    /// Stands still for this many ticks of 10 ms, and hands over what its sensors saw.
    ///
    /// # Errors
    ///
    /// Returns an error if the simulator can't go on.
    pub fn wait(&mut self, ticks: u32) -> Result<Vec<Seen>, NavError> {
        let mut seen = Vec::new();
        for _ in 0..ticks {
            seen.extend(self.tick(&WheelRates::default())?);
        }
        Ok(seen)
    }

    /// Turns towards a place, drives there at up to 0.5 m/s, and hands over what its sensors saw on the way. It steers by where
    /// it truly is, so that every estimator can be compared on the same way.
    ///
    /// # Errors
    ///
    /// Returns [`NavError::NonFinite`] if the place isn't finite, and an error if the simulator can't go on.
    pub fn drive_to(&mut self, place: Vector2<f64>) -> Result<Vec<Seen>, NavError> {
        let mut seen = Vec::new();
        while let Some(more) = self.tick_towards(place)? {
            seen.extend(more);
        }
        Ok(seen)
    }

    /// The next 10 ms of [`drive_to`](Self::drive_to), or `None` once it is there: 10 cm from the place, or nearer.
    ///
    /// # Errors
    ///
    /// As for [`drive_to`](Self::drive_to).
    pub fn tick_towards(&mut self, place: Vector2<f64>) -> Result<Option<Vec<Seen>>, NavError> {
        let speeds = self.speeds_towards(place)?;
        speeds
            .map(|(forward, turn_rate)| self.go(forward, turn_rate))
            .transpose()
    }

    /// The speed ahead and the turn rate with which [`drive_to`](Self::drive_to) goes on now, or `None` once it is there. This is for
    /// whoever has the robot steered through something else, such as an autopilot.
    ///
    /// # Errors
    ///
    /// Returns [`NavError::NonFinite`] if the place isn't finite.
    pub fn speeds_towards(&self, place: Vector2<f64>) -> Result<Option<(Velocity, AngularVelocity)>, NavError> {
        check_place(place)?;
        let pose = self.pose();
        let is_far = (place - position(&pose)).norm() > 0.1;
        Ok(is_far.then(|| speeds(&pose, place)))
    }

    /// Goes on for 10 ms towards a place, as if the robot were at `pose`, and hands over what its sensors saw. So it can steer by
    /// what an estimator believes.
    ///
    /// # Errors
    ///
    /// Returns [`NavError::NonFinite`] if the pose or the place isn't finite, and an error if the simulator can't go on.
    pub fn steer(&mut self, pose: &PlanarPose, place: Vector2<f64>) -> Result<Vec<Seen>, NavError> {
        check_place(place)?;
        if !Place::new(pose).is_finite() {
            return Err(NavError::NonFinite { what: "robot pose" });
        }
        let (forward, turn_rate) = speeds(pose, place);
        self.go(forward, turn_rate)
    }

    /// Its wheels, which make a speed and a turn rate of how fast each turns.
    pub const fn wheels(&self) -> DifferentialDrive {
        self.wheels
    }

    /// The time of the simulation.
    pub const fn now(&self) -> Micros {
        let ticks = self.poses.len().saturating_sub(1) as u64;
        Micros(TICK.0.saturating_mul(ticks))
    }

    /// How fast its wheels turn now. They reach what they were told after some tenths of a second.
    pub const fn wheel_rates(&self) -> WheelRates {
        self.rover.wheel_rates()
    }

    /// How high it is.
    pub fn height() -> Length {
        Length::new::<meter>(0.19)
    }

    /// How high above the floor its lidar is.
    pub fn lidar_height() -> Length {
        Length::new::<meter>(0.17)
    }

    /// The room that it takes up above the floor under it.
    pub fn body() -> Body {
        Body {
            footprint: Footprint::Round(Self::radius()),
            below: Length::default(),
            above: Self::height(),
        }
    }

    /// Its radius.
    pub fn radius() -> Length {
        Length::new::<meter>(0.12)
    }

    /// Whether it touches a wall now.
    ///
    /// # Errors
    ///
    /// Returns an error if the simulator lost the robot.
    pub fn is_at_a_wall(&self) -> Result<bool, NavError> {
        self.scene.is_touched_by(Self::radius(), &self.pose())
    }

    /// What is around it.
    pub const fn scene(&self) -> &Scene {
        &self.scene
    }

    /// Where it truly is.
    pub fn pose(&self) -> PlanarPose {
        self.rover.pose()
    }

    /// Where it truly was at a time, and how it moved, on a straight line between two ticks. After the last tick, it is taken to
    /// stay as it is. This is a state in a [local frame](TangentPlane::local), whose origin and axes are those of the floor plan, or one on
    /// the Earth if the robot is [there](Self::on_plane).
    pub fn true_state_at(&self, time: Micros) -> BodyState {
        let (tick, part) = ticks_until(time);
        let state = |tick: usize| {
            self.states
                .get(tick)
                .copied()
                .unwrap_or_else(|| self.rover.true_state())
        };
        let from = state(tick);
        if part <= 0.0 {
            return from;
        }
        let to = state(tick.saturating_add(1));
        let turn = (from.attitude.raw().inverse() * to.attitude.raw()).scaled_axis() * part;
        BodyState {
            position: from.position + (to.position - from.position) * part,
            velocity: from.velocity + (to.velocity - from.velocity) * part,
            attitude: Rot::from_raw(from.attitude.raw() * UnitQuaternion::from_scaled_axis(turn)),
            rate: from.rate + (to.rate - from.rate) * part,
        }
    }

    /// Where it truly was at a time, on a straight line between two ticks.
    pub fn pose_at(&self, time: Micros) -> PlanarPose {
        let (tick, part) = ticks_until(time);
        let pose = |tick: usize| self.poses.get(tick).copied().unwrap_or_else(|| self.pose());
        let (from, to) = (pose(tick), pose(tick.saturating_add(1)));
        PlanarPose {
            north: from.north + (to.north - from.north) * part,
            east: from.east + (to.east - from.east) * part,
            heading: from.heading + (to.heading - from.heading) * part,
        }
    }

    /// Where it has truly been, north and east in metres.
    pub fn way(&self) -> impl Iterator<Item = Vector2<f64>> + '_ {
        self.poses.iter().map(position)
    }
}
