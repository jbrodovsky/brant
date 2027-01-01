//! The simulated x500 in a room, with its commander.

use brant_flight::orientate::vehicle::path::LineOfSight;
use brant_flight::regulate::geometric::AttitudeController;
use brant_flight::{
    Armed, Commander, CommanderConfig, CommanderStatus, Disarmed, LocalAlignment, LocalAlignmentConfig, LocalPose,
    Mission, MissionItem, Mode, Multirotor, MultirotorPilot, NavigationFrame, OutsideLimits, PathFollower, Request,
    indoor_health_limits, indoor_lost_limits, x500,
};
use strapdown::nalgebra::{SVector, Vector3};
use strapdown::uom::si::f64::{Acceleration, AngularVelocity, MagneticFluxDensity, Pressure, Time};
use strapdown::uom::si::{acceleration, angular_velocity, length, pressure, time};
use strapdown::{
    AccelBiasWalk, BaroBiasWalk, BiasSigmas, Covariance, GyroBiasWalk, InsNoise, LocalConfig, LocalNavigator,
    MagBiasWalk, Micros, NavError, Plant, SensorEvent, SensorSample, SensorSource, SourceId, StartState, Vec3,
    WindWalk,
};
use strapdown_physics::{
    BaroErrors, Earth, Environment, FlightDynamics, Ground, ImuErrors, Multirotor as Airframe, PoseErrors, RangeErrors,
    Seed, SensorErrors, SensorSuite, Simulator, SimulatorConfig, StartPlace, Wind,
};

use crate::rover::{degrees, meters};

/// From one IMU sample to the next.
const SAMPLE: Micros = Micros(4_000);

/// How high the centre of mass is while the vehicle stands on the floor, in metres.
pub(crate) const STANDING: f64 = 0.222;

/// What sees the vehicle from outside, or sees something of known place from it.
pub(crate) const EYES: SourceId = SourceId(3);

/// What shows where the vehicle is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Eyes {
    /// Motion capture: good to 2 mm, 25 times a second, also for the height.
    Cameras,
    /// What a lidar that scans level and a map give: a place that is good to 3 cm, five times a second, and no height.
    FlatLidar,
}

/// It stands across the way, as wide as the room.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Table {
    /// Where it begins and ends to the north, in metres.
    pub(crate) from: f64,
    pub(crate) to: f64,
    pub(crate) height: f64,
}

/// A flight in a room, before it begins.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Setup {
    pub(crate) eyes: Eyes,
    pub(crate) has_range_finder: bool,
    pub(crate) has_barometer: bool,
    /// Where the vehicle truly stands: north, east, and where it points, in metres and degrees.
    pub(crate) there: [f64; 3],
    /// Whether the start is told, or found by the eyes. Its height is always told if the eyes find none.
    pub(crate) is_assigned: bool,
    /// How high the floor is above the origin of the frame, in metres.
    pub(crate) floor: f64,
    /// A table that the range finder sees instead of the floor.
    pub(crate) table: Option<Table>,
    /// Whether the navigation is told of the floor. If it isn't, it has no use for the range finder.
    pub(crate) knows_floor: bool,
    /// Whether it may fly though no source shows its place and its height.
    pub(crate) goes_without_sources: bool,
    pub(crate) seed: u64,
}

/// In the middle of a frame whose origin is on the floor.
pub(crate) const WITH_CAMERAS: Setup = Setup {
    eyes: Eyes::Cameras,
    has_range_finder: true,
    has_barometer: true,
    there: [0.0; 3],
    is_assigned: false,
    floor: 0.0,
    table: None,
    knows_floor: true,
    goes_without_sources: false,
    seed: 1,
};

pub(crate) const WITH_LIDAR: Setup = Setup {
    eyes: Eyes::FlatLidar,
    is_assigned: true,
    ..WITH_CAMERAS
};

type MakeNavigator = Box<dyn Fn(&StartState) -> Result<LocalNavigator, NavError>>;
type CopterCommander = Commander<
    LocalNavigator,
    LineOfSight<f64>,
    AttitudeController<f64>,
    MultirotorPilot,
    MakeNavigator,
    LocalAlignment,
>;

fn hours(number: f64) -> Time {
    Time::new::<time::hour>(number)
}

fn biases() -> BiasSigmas {
    BiasSigmas {
        accel: Acceleration::new::<acceleration::meter_per_second_squared>(0.03),
        gyro: AngularVelocity::new::<angular_velocity::radian_per_second>(1e-3),
        baro: meters(42.0),
        mag: MagneticFluxDensity::default(),
    }
}

/// A cheap IMU on a vehicle that shakes it.
fn imu_errors() -> ImuErrors {
    ImuErrors {
        accel_turn_on: biases().accel,
        gyro_turn_on: biases().gyro,
        accel_bias_walk: AccelBiasWalk::per_root_second::<acceleration::meter_per_second_squared>(1e-4),
        gyro_bias_walk: GyroBiasWalk::per_root_second::<angular_velocity::radian_per_second>(1e-6),
        ..ImuErrors::bmi088().with_vibration(5.0)
    }
}

/// The noise of these sensors. The weather moves the barometer by about 2 cm in a second, and 14 cm in a minute.
fn noise() -> InsNoise {
    let imu = imu_errors();
    InsNoise {
        accel: imu.accel_noise,
        gyro: imu.gyro_noise,
        accel_bias: imu.accel_bias_walk,
        gyro_bias: imu.gyro_bias_walk,
        baro_bias: BaroBiasWalk::from_si(0.02),
        mag_bias: MagBiasWalk::from_si(0.0),
        wind: WindWalk::from_si(0.0),
        blocks: strapdown::BlockNoise::DEFAULT,
    }
}

impl Setup {
    fn sensors(&self) -> SensorErrors {
        let pascals = Pressure::new::<pressure::pascal>;
        let baro = BaroErrors {
            noise: pascals(2.0),
            bias: pascals(100.0),
            bias_time_constant: hours(100.0),
            limit: pascals(125_000.0),
            interval: Micros(40_000),
            first_at: Micros(1_000),
            delay: Micros(0),
        };
        let range = RangeErrors {
            noise: meters(0.02),
            bias: meters(0.01),
            bias_time_constant: hours(1.0),
            limit: meters(8.0),
            interval: Micros(50_000),
            first_at: Micros(2_000),
            delay: Micros(20_000),
        };
        let cameras = PoseErrors {
            source: EYES,
            position: meters(0.002),
            heading: Some(degrees(0.3)),
            lever_arm: Vec3::zeros(),
            interval: Micros(40_000),
            first_at: Micros(1_000),
            delay: Micros(12_000),
        };
        let lidar = PoseErrors {
            position: meters(0.03),
            heading: Some(degrees(1.0)),
            interval: Micros(200_000),
            delay: Micros(105_000),
            ..cameras
        };
        SensorErrors {
            baro: self.has_barometer.then_some(baro),
            range: self.has_range_finder.then_some(range),
            pose: Some(match self.eyes {
                Eyes::Cameras => cameras,
                Eyes::FlatLidar => lidar,
            }),
            ..SensorErrors::new(imu_errors())
        }
    }

    fn world(&self) -> Simulator<Airframe, 4> {
        let environment = Environment {
            earth: Earth::local(),
            wind: Wind::Calm,
            magnetic_field: Vec3::zeros(),
        };
        let [north, east, heading] = self.there;
        let place = StartPlace::Local {
            north: meters(north),
            east: meters(east),
        };
        let dynamics = FlightDynamics::on_ground(
            Airframe::x500().unwrap(),
            environment,
            Ground::grass(meters(self.floor)),
            place,
            degrees(heading),
            SVector::zeros(),
            Micros(0),
        );
        let sensors = SensorSuite::new(self.sensors(), Seed::single(self.seed)).unwrap();
        let off = [AngularVelocity::default(); 4];
        Simulator::new(dynamics.unwrap(), sensors, off, SimulatorConfig::default()).unwrap()
    }

    fn alignment(&self) -> LocalAlignmentConfig {
        let [north, east, heading] = self.there;
        let pose = LocalPose {
            position: Vec3::north_east_down::<length::meter>(north, east, -self.floor - STANDING),
            heading: degrees(heading),
            ..LocalPose::default()
        };
        let assigned = LocalAlignmentConfig::spatial(pose, &noise(), biases());
        let source = (!self.is_assigned).then_some(EYES);
        LocalAlignmentConfig {
            position_from: source,
            heading_from: source,
            ..assigned
        }
    }

    fn commander(&self) -> CopterCommander {
        let floor = self.knows_floor.then(|| meters(self.floor));
        let make: MakeNavigator = Box::new(move |start| {
            let config = LocalConfig {
                floor,
                ..LocalConfig::new(noise())
            };
            LocalNavigator::new(config, *start)
        });
        let numbers = x500::indoor_manoeuvres();
        let control = Multirotor::new(&x500::properties(), &x500::response()).unwrap();
        let config = CommanderConfig {
            frame: NavigationFrame::Local,
            actuators_off: [AngularVelocity::default(); 4],
            samples_per_command: 5,
            health_limits: indoor_health_limits(),
            lost_limits: indoor_lost_limits(),
            return_height: meters(1.5),
            outside: OutsideLimits {
                position: meters(0.01),
                ..OutsideLimits::default()
            },
        };
        Commander::new(
            LocalAlignment::new(self.alignment()).unwrap(),
            make,
            PathFollower::new(x500::path_laws(numbers.line_speed).unwrap().line_of_sight),
            x500::geometric().unwrap(),
            MultirotorPilot::new(control, numbers).unwrap(),
            config,
        )
        .unwrap()
    }

    /// The vehicle stands there, disarmed, with a mission of these items.
    pub(crate) fn stand(&self, items: &[MissionItem]) -> Copter {
        let mut commander = self.commander();
        commander.load(Mission::new(items).unwrap()).unwrap();
        commander.go_without_sources(self.goes_without_sources);
        Copter {
            world: self.world(),
            commander,
            setup: *self,
            is_lost: |_| false,
            moments: Vec::new(),
            touched_down_at: None,
        }
    }
}

/// What is true at one moment while the vehicle is armed, and what the commander says about it.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Moment {
    /// In seconds.
    pub(crate) time: f64,
    pub(crate) armed: Armed,
    /// North and east of the origin of the frame, and how high its feet are above the floor, in metres.
    pub(crate) place: Vector3<f64>,
    /// How far the navigation is off along the ground and in height, in metres.
    pub(crate) off: [f64; 2],
}

/// An x500 in a room, and how its flight goes on.
pub(crate) struct Copter {
    world: Simulator<Airframe, 4>,
    pub(crate) commander: CopterCommander,
    setup: Setup,
    /// Says which events never come.
    pub(crate) is_lost: fn(&SensorEvent) -> bool,
    pub(crate) moments: Vec<Moment>,
    /// How fast it came down when it first touched the floor in the air, in m/s.
    pub(crate) touched_down_at: Option<f64>,
}

impl Copter {
    fn sensed(&self, mut event: SensorEvent) -> Option<SensorEvent> {
        if let SensorSample::Position(fix) = &mut event.sample
            && self.setup.eyes == Eyes::FlatLidar
        {
            let [north, east, _] = fix.covariance.standard_deviations::<length::meter>();
            // What it says of the height is a number that means nothing.
            fix.position = fix.position + Vec3::from_si(Vector3::z() * 7.0);
            fix.covariance = Covariance::from_standard_deviations::<length::meter>([north, east, f64::INFINITY]);
        }
        if let SensorSample::Range(range) = &mut event.sample
            && let Some(table) = self.setup.table
        {
            let state = self.world.state();
            if (table.from..table.to).contains(&state.position.get::<length::meter>().x) {
                range.distance -= meters(table.height) / state.attitude.raw().to_rotation_matrix()[(2, 2)];
            }
        }
        (!(self.is_lost)(&event)).then_some(event)
    }

    pub(crate) fn step(&mut self) -> CommanderStatus {
        let now = Micros(self.world.time().0.saturating_add(SAMPLE.0));
        self.world.advance(now).unwrap();
        let mut events = Vec::new();
        while let Some(event) = self.world.next().unwrap() {
            events.extend(self.sensed(event));
        }
        let output = self.commander.step(now, &events, &mut |_| {});
        self.world.command(&output.actuators).unwrap();
        if let CommanderStatus::Armed(armed) = output.status {
            self.note(now, &armed);
        }
        output.status
    }

    fn note(&mut self, now: Micros, armed: &Armed) {
        let state = self.world.state();
        let position = state.position.get::<length::meter>();
        let solution = self.commander.estimator().map(strapdown::Estimator::solution);
        let off = solution.unwrap().position.get::<length::meter>() - position;
        let touchdown = self.world.take_touchdown();
        if armed.stage.mode != Mode::TakeOff && self.touched_down_at.is_none() {
            self.touched_down_at = touchdown.map(|touchdown| touchdown.state.velocity.si().z);
        }
        self.moments.push(Moment {
            time: now.as_seconds(),
            armed: *armed,
            place: Vector3::new(position.x, position.y, -position.z - self.setup.floor - STANDING),
            off: [off.xy().norm(), off.z.abs()],
        });
    }

    /// Arms it as soon as it is ready, and says after how many seconds that was.
    pub(crate) fn arm(&mut self) -> f64 {
        loop {
            let status = self.step();
            let CommanderStatus::Disarmed(Disarmed { ready, .. }) = status else {
                panic!("it is armed")
            };
            if ready.is_ok() {
                self.commander.request(Request::Arm).unwrap();
                return self.world.time().as_seconds();
            }
            assert!(self.world.time() < Micros(40_000_000), "{ready:?}");
        }
    }

    /// In seconds.
    pub(crate) fn time(&self) -> f64 {
        self.world.time().as_seconds()
    }

    /// What keeps it from being armed after so many seconds, as it says it.
    pub(crate) fn not_ready_after(&mut self, seconds: f64) -> String {
        loop {
            let status = self.step();
            let CommanderStatus::Disarmed(Disarmed { ready, .. }) = status else {
                panic!("it is armed")
            };
            if self.time() > seconds {
                return ready.unwrap_err().to_string();
            }
        }
    }

    /// Until this is so. If it is disarmed before that, this gives why.
    pub(crate) fn until(&mut self, is_so: impl Fn(&Moment) -> bool) -> Option<Disarmed> {
        for _ in 0..60_000 {
            if let CommanderStatus::Disarmed(disarmed) = self.step() {
                return Some(disarmed);
            }
            if self.moments.last().is_some_and(&is_so) {
                return None;
            }
        }
        panic!("it goes on and on: {:?}", self.last());
    }

    /// For so many seconds, armed.
    pub(crate) fn go_on(&mut self, seconds: f64) {
        let end = self.last().time + seconds;
        assert!(self.until(|now| now.time >= end).is_none(), "it is disarmed");
    }

    /// Until it is disarmed.
    pub(crate) fn finish(&mut self) -> Disarmed {
        self.until(|_| false).unwrap()
    }

    pub(crate) fn last(&self) -> &Moment {
        self.moments.last().unwrap()
    }

    pub(crate) fn modes(&self) -> Vec<Mode> {
        let mut modes: Vec<_> = self.moments.iter().map(|moment| moment.armed.stage.mode).collect();
        modes.dedup();
        modes
    }

    /// The largest of these numbers since the vehicle was armed.
    pub(crate) fn most(&self, number: impl Fn(&Moment) -> f64) -> f64 {
        self.moments.iter().map(number).fold(f64::MIN, f64::max)
    }

    /// How close it came to a place, in metres from the origin and above the floor.
    pub(crate) fn nearest_to(&self, place: [f64; 3]) -> f64 {
        let ways = self
            .moments
            .iter()
            .map(|moment| (moment.place - Vector3::from(place)).norm());
        ways.fold(f64::INFINITY, f64::min)
    }
}
