//! The simulated Otter in a basin, with its commander.

use brant_flight::orientate::vehicle::path::IntegralLineOfSight;
use brant_flight::{
    Armed, Commander, CommanderConfig, CommanderStatus, Disarmed, LocalAlignment, LocalAlignmentConfig, Mission,
    MissionItem, Mode, NavigationFrame, OutsideLimits, PathFollower, PidSteering, PropellerBoat, PropellerBoatPilot,
    PropellerSpeeds, Request, otter,
};
use strapdown::nalgebra::{SVector, Vector2};
use strapdown::uom::si::f64::{Acceleration, AngularVelocity, Time, Velocity};
use strapdown::uom::si::{acceleration, angular_velocity, length, time, velocity};
use strapdown::{
    HealthLimits, LinearVelocity, Micros, NavError, Ned, PlanarNavigator, PlanarPose, PlanarStart, Plant, SensorEvent,
    SensorSource, SourceId, StartState, TangentPlane, Vec3,
};
use strapdown_physics::{
    Boat as Otter, BoatActuators, Earth, Environment, FlightDynamics, ImuErrors, OdometryErrors, PoseErrors, Seed,
    SensorErrors, SensorSuite, Simulator, SimulatorConfig, StartPlace, Water, Waves, Wind,
};

use crate::rover::{degrees, meters, pose};

/// From one IMU sample to the next.
const SAMPLE: Micros = Micros(4_000);

/// What sees the boat from the shore, or sees something of known place there.
pub(crate) const EYES: SourceId = SourceId(3);

type MakeNavigator = fn(&StartState) -> Result<PlanarNavigator, NavError>;
type BoatCommander = Commander<
    PlanarNavigator,
    IntegralLineOfSight<f64>,
    PidSteering,
    PropellerBoatPilot,
    MakeNavigator,
    LocalAlignment,
>;

/// A trip in a basin, before it begins.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Setup {
    /// Whether a Doppler log shows how it moves over the bottom, beside its IMU.
    pub(crate) has_log: bool,
    /// Whether cameras on the shore see it, ten times a second.
    pub(crate) has_eyes: bool,
    /// Whether its start is told, or found by the cameras.
    pub(crate) is_assigned: bool,
    /// Where it truly is: north, east, and where it points, in metres and degrees.
    pub(crate) there: [f64; 3],
    /// The water flows with so many m/s to the north and to the east.
    pub(crate) current: [f64; 2],
    /// The height of the waves, in metres.
    pub(crate) waves: f64,
    pub(crate) seed: u64,
}

pub(crate) const BY_LOG: Setup = Setup {
    has_log: true,
    has_eyes: false,
    is_assigned: true,
    there: [0.0; 3],
    current: [0.0; 2],
    waves: 0.0,
    seed: 1,
};

pub(crate) const BY_CAMERAS: Setup = Setup {
    has_log: false,
    has_eyes: true,
    is_assigned: false,
    ..BY_LOG
};

fn turning(radians_per_second: f64) -> AngularVelocity {
    AngularVelocity::new::<angular_velocity::radian_per_second>(radians_per_second)
}

fn meters_per_second(number: f64) -> Velocity {
    Velocity::new::<velocity::meter_per_second>(number)
}

/// On the water, with the axes and the origin of the frame.
fn navigator(start: &StartState) -> Result<PlanarNavigator, NavError> {
    let plane = TangentPlane::local();
    let place = plane.to_local(&start.position);
    let attitude = plane.axes().inverse() * start.attitude;
    let start = PlanarStart {
        time: start.time,
        pose: PlanarPose {
            north: meters(place.si().x),
            east: meters(place.si().y),
            heading: attitude.roll_pitch_heading().heading,
        },
        position_sigma: start.sigmas.position,
        heading_sigma: start.sigmas.heading,
    };
    PlanarNavigator::new(otter::planar_config(plane), start)
}

impl Setup {
    fn sensors(&self) -> SensorErrors {
        // It is good to 1 % of the speed, and has a gyroscope of its own whose bias is known.
        let log = OdometryErrors {
            source: SourceId(1),
            forward: Some(meters_per_second(0.02)),
            right: Some(meters_per_second(0.02)),
            turn_rate: Some(turning(0.005)),
            speed_scale: 0.01,
            turn_scale: 0.0,
            interval: Micros(200_000),
            first_at: Micros(0),
            delay: Micros(0),
        };
        let eyes = PoseErrors {
            source: EYES,
            position: meters(0.02),
            heading: Some(degrees(0.5)),
            lever_arm: Vec3::zeros(),
            interval: Micros(100_000),
            first_at: Micros(1_000),
            delay: Micros(30_000),
        };
        let imu = ImuErrors {
            accel_turn_on: Acceleration::new::<acceleration::meter_per_second_squared>(0.03),
            gyro_turn_on: turning(1e-3),
            ..ImuErrors::bmi088()
        };
        SensorErrors {
            odometry: [self.has_log.then_some(log), None],
            pose: self.has_eyes.then_some(eyes),
            ..SensorErrors::new(imu)
        }
    }

    fn water(&self) -> Water {
        let current: Vec3<Ned, LinearVelocity> =
            Vec3::north_east_down::<velocity::meter_per_second>(self.current[0], self.current[1], 0.0);
        let period = Time::new::<time::second>(3.0);
        let waves = (self.waves > 0.0).then(|| {
            let height = meters(self.waves);
            Waves::on_plane(
                TangentPlane::local(),
                degrees(60.0),
                height,
                period,
                Seed::single(self.seed),
            )
            .unwrap()
        });
        Water {
            current,
            waves,
            ..Water::fresh(meters(0.0))
        }
    }

    fn world(&self) -> Simulator<Otter, 2> {
        let calm = Environment {
            earth: Earth::local(),
            wind: Wind::Calm,
            magnetic_field: Vec3::zeros(),
        };
        let [north, east, heading] = self.there;
        let place = StartPlace::Local {
            north: meters(north),
            east: meters(east),
        };
        let (otter, stopped) = (Otter::otter().unwrap(), SVector::zeros());
        let heading = degrees(heading);
        let dynamics = FlightDynamics::afloat(otter, calm, self.water(), place, heading, stopped, Micros(0))
            .unwrap()
            .moored();
        let sensors = SensorSuite::new(self.sensors(), Seed::single(self.seed)).unwrap();
        Simulator::new(dynamics, sensors, BoatActuators::default(), SimulatorConfig::default()).unwrap()
    }

    fn commander(&self) -> BoatCommander {
        let source = (!self.is_assigned).then_some(EYES);
        let alignment = LocalAlignmentConfig {
            position_from: source,
            heading_from: source,
            ..LocalAlignmentConfig::planar(pose(self.there))
        };
        let numbers = otter::harbour_manoeuvres();
        let config = CommanderConfig {
            frame: NavigationFrame::Local,
            actuators_off: PropellerSpeeds::default(),
            samples_per_command: 5,
            health_limits: HealthLimits::default(),
            lost_limits: otter::harbour_lost(),
            return_height: meters(0.0),
            outside: OutsideLimits {
                position: meters(0.02),
                ..OutsideLimits::default()
            },
        };
        let boat = PropellerBoat::new(&otter::properties()).unwrap();
        let laws = otter::path_laws(numbers.line_speed).unwrap();
        Commander::new(
            LocalAlignment::new(alignment).unwrap(),
            navigator as MakeNavigator,
            PathFollower::new(laws.integral_line_of_sight),
            otter::steering().unwrap(),
            PropellerBoatPilot::new(boat, numbers).unwrap(),
            config,
        )
        .unwrap()
    }

    /// The boat is moored there, disarmed, with a mission of these items.
    pub(crate) fn moor(&self, items: &[MissionItem]) -> Trip {
        let mut commander = self.commander();
        commander.load(Mission::new(items).unwrap()).unwrap();
        Trip {
            world: self.world(),
            commander,
            is_lost: |_| false,
            moments: Vec::new(),
        }
    }
}

/// What is true at one moment while the boat is armed, and what the commander says about it.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Moment {
    /// In seconds.
    pub(crate) time: f64,
    pub(crate) armed: Armed,
    /// North and east of the origin of the frame, in metres.
    pub(crate) place: Vector2<f64>,
    /// How far the navigation is off, in metres.
    pub(crate) off: f64,
    pub(crate) propellers: PropellerSpeeds,
}

/// An Otter in a basin, and how its trip goes on.
pub(crate) struct Trip {
    world: Simulator<Otter, 2>,
    pub(crate) commander: BoatCommander,
    /// Says which events never come.
    pub(crate) is_lost: fn(&SensorEvent) -> bool,
    pub(crate) moments: Vec<Moment>,
}

impl Trip {
    pub(crate) fn step(&mut self) -> CommanderStatus {
        let now = Micros(self.world.time().0.saturating_add(SAMPLE.0));
        self.world.advance(now).unwrap();
        let mut events = Vec::new();
        while let Some(event) = self.world.next().unwrap() {
            if !(self.is_lost)(&event) {
                events.push(event);
            }
        }
        let output = self.commander.step(now, &events, &mut |_| {});
        let PropellerSpeeds { left, right } = output.actuators;
        self.world.command(&BoatActuators { left, right }).unwrap();
        if let CommanderStatus::Armed(armed) = output.status {
            let place = self.world.state().position.get::<length::meter>().xy();
            let solution = self.commander.estimator().map(strapdown::Estimator::solution);
            let off = solution.map(|solution| (solution.position.get::<length::meter>().xy() - place).norm());
            self.moments.push(Moment {
                time: now.as_seconds(),
                armed,
                place,
                off: off.unwrap_or(f64::NAN),
                propellers: output.actuators,
            });
        }
        output.status
    }

    /// Arms it as soon as it is ready, lets it loose, and says after how many seconds that was.
    pub(crate) fn cast_off(&mut self) -> f64 {
        loop {
            let status = self.step();
            let CommanderStatus::Disarmed(Disarmed { ready, .. }) = status else {
                panic!("it is armed")
            };
            if ready.is_ok() {
                self.commander.request(Request::Arm).unwrap();
                self.world.launch().unwrap();
                return self.world.time().as_seconds();
            }
            assert!(self.world.time() < Micros(40_000_000), "{ready:?}");
        }
    }

    /// Until this is so. If it is disarmed before that, this gives why.
    pub(crate) fn until(&mut self, is_so: impl Fn(&Moment) -> bool) -> Option<Disarmed> {
        for _ in 0..300_000 {
            if let CommanderStatus::Disarmed(disarmed) = self.step() {
                return Some(disarmed);
            }
            if self.moments.last().is_some_and(&is_so) {
                return None;
            }
        }
        panic!("it goes on and on: {:?}", self.last());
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

    /// How close it came to a place, in metres from the origin.
    pub(crate) fn nearest_to(&self, [north, east]: [f64; 2]) -> f64 {
        let place = Vector2::new(north, east);
        let ways = self.moments.iter().map(|moment| (moment.place - place).norm());
        ways.fold(f64::INFINITY, f64::min)
    }

    /// How far the navigation was off at most, in metres.
    pub(crate) fn most_off(&self) -> f64 {
        self.moments.iter().map(|moment| moment.off).fold(0.0, f64::max)
    }
}
