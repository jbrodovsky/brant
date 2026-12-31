//! An x500 on the floor of a room. A lidar that scans level tells it over the line where it is, and nothing shows its height.

use brant_flight::orientate::vehicle::path::LineOfSight;
use brant_flight::regulate::geometric::AttitudeController;
use brant_flight::{
    Commander, CommanderConfig, CommanderStatus, Disarmed, LocalAlignment, LocalAlignmentConfig, LocalPose, Mission,
    MissionItem, Multirotor, MultirotorPilot, NavigationFrame, OutsideLimits, PathFollower, PositionSource, Request,
    indoor_health_limits, indoor_lost_limits, x500,
};
use brant_msgs::message::{OutsideFix, OutsideMeasurement};
use brant_msgs::{LONGEST_FRAME, Message, Received, ToVehicle, VehicleEnd, write};
use strapdown::uom::si::f64::{Acceleration, AngularVelocity, MagneticFluxDensity};
use strapdown::uom::si::{angular_velocity, length, velocity};
use strapdown::{
    AccelBiasWalk, AccelNoise, BaroBiasWalk, BiasSigmas, Doubt, GyroBiasWalk, GyroNoise, ImuIncrement, InsNoise,
    LocalConfig, LocalNavigator, MagBiasWalk, Micros, NavError, NavQuantity, SensorEvent, SensorSample, SourceId,
    StartState, Vec3, WindWalk,
};

use crate::bench::{SAMPLE, after, meters};

const LIDAR: SourceId = SourceId(3);
/// How high the vehicle is told that it stands, in metres.
const TOLD: f64 = 0.25;

type MakeNavigator = fn(&StartState) -> Result<LocalNavigator, NavError>;
type RoomCommander = Commander<
    LocalNavigator,
    LineOfSight<f64>,
    AttitudeController<f64>,
    MultirotorPilot,
    MakeNavigator,
    LocalAlignment,
>;

fn noise() -> InsNoise {
    InsNoise {
        accel: AccelNoise::from_si(0.01),
        gyro: GyroNoise::from_si(1e-3),
        accel_bias: AccelBiasWalk::from_si(1e-4),
        gyro_bias: GyroBiasWalk::from_si(1e-6),
        baro_bias: BaroBiasWalk::from_si(0.02),
        mag_bias: MagBiasWalk::from_si(0.0),
        wind: WindWalk::from_si(0.0),
        blocks: strapdown::BlockNoise::DEFAULT,
    }
}

/// It starts at a pose that it is told, or where the lidar sees it.
fn commander(is_assigned: bool) -> RoomCommander {
    let pose = LocalPose {
        position: Vec3::north_east_down::<length::meter>(2.0, 1.0, -TOLD),
        ..LocalPose::default()
    };
    let biases = BiasSigmas {
        accel: Acceleration::default(),
        gyro: AngularVelocity::new::<angular_velocity::radian_per_second>(1e-3),
        baro: meters(1.0),
        mag: MagneticFluxDensity::default(),
    };
    let alignment = LocalAlignmentConfig {
        position_from: (!is_assigned).then_some(LIDAR),
        ..LocalAlignmentConfig::spatial(pose, &noise(), biases)
    };
    let make: MakeNavigator = |start| LocalNavigator::new(LocalConfig::new(noise()), *start);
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
        LocalAlignment::new(alignment).unwrap(),
        make,
        PathFollower::new(x500::path_laws(numbers.line_speed).unwrap().line_of_sight),
        x500::geometric().unwrap(),
        MultirotorPilot::new(control, numbers).unwrap(),
        config,
    )
    .unwrap()
}

struct Room {
    commander: RoomCommander,
    vehicle: VehicleEnd,
    time: Micros,
    /// What the lidar says of the uncertainty of its height, which is a number that means nothing.
    sigma_down_m: f32,
    /// The fastest that a rotor was told to turn, in radians per second.
    fastest: f64,
}

impl Room {
    fn new(is_assigned: bool, sigma_down_m: f32) -> Self {
        let mut commander = commander(is_assigned);
        let height = meters(1.0);
        let mission = Mission::new(&[MissionItem::TakeOff { height }, MissionItem::Land]).unwrap();
        commander.load(mission).unwrap();
        Self {
            commander,
            vehicle: VehicleEnd::new(),
            time: Micros(0),
            sigma_down_m,
            fastest: 0.0,
        }
    }

    /// What the vehicle makes of the message of the lidar, once that has gone over the line.
    fn located(&mut self) -> SensorEvent {
        let message = Message::ToVehicle(ToVehicle::Outside(OutsideFix {
            source: LIDAR.0,
            measured_at_us: self.time.0,
            lever_arm_frd_m: [0.0; 3],
            measured: OutsideMeasurement::LocalPosition {
                position_ned_m: [2.0, 1.0, 7.0],
                sigma_ned_m: [0.03, 0.03, self.sigma_down_m],
            },
        }));
        let mut buffer = [0; LONGEST_FRAME];
        let bytes = write(&message, &mut buffer).unwrap();
        let mut received = bytes
            .iter()
            .filter_map(|byte| self.vehicle.receive(*byte, self.time, &mut self.commander).unwrap());
        match received.next() {
            Some(Received::Outside(event)) => event,
            other => panic!("{other:?}"),
        }
    }

    /// The vehicle stands still. The lidar sees it five times a second.
    fn step(&mut self) -> CommanderStatus {
        self.time = after(self.time, SAMPLE);
        let at_rest = SensorSample::Imu(ImuIncrement {
            angle: Vec3::zeros(),
            velocity: Vec3::forward_right_down::<velocity::meter_per_second>(0.0, 0.0, -9.80665 * SAMPLE.as_seconds()),
            interval: SAMPLE,
        });
        let mut events = vec![SensorEvent {
            measured_at: self.time,
            available_at: self.time,
            sample: at_rest,
        }];
        if self.time.0.is_multiple_of(200_000) {
            events.push(self.located());
        }
        let output = self.commander.step(self.time, &events, &mut |_| {});
        for rotor in output.actuators {
            self.fastest = self.fastest.max(rotor.get::<angular_velocity::radian_per_second>());
        }
        output.status
    }

    /// Arms it as soon as it is ready, and goes on for 10 s or until it is disarmed.
    fn arm(&mut self) -> Option<Disarmed> {
        while let CommanderStatus::Disarmed(Disarmed { ready, .. }) = self.step() {
            assert!(self.time < Micros(20_000_000), "{ready:?}");
            if ready.is_ok() {
                // Its height is always what it was told, and never what the lidar says.
                let start = self.commander.start_state().unwrap();
                assert!((start.position.si().z + TOLD).abs() < 1e-9, "{:?}", start.position);
                self.commander.request(Request::Arm).unwrap();
            }
        }
        (0..2_500).find_map(|_| match self.step() {
            CommanderStatus::Disarmed(disarmed) => Some(disarmed),
            CommanderStatus::Armed(_) => None,
        })
    }
}

/// Nothing would show it in the air how high it is.
#[test]
fn a_position_without_a_height_is_no_reason_to_take_off() {
    for is_assigned in [false, true] {
        for sigma_down_m in [f32::INFINITY, 1_000.0] {
            let context = format!("assigned: {is_assigned}, {sigma_down_m} m");
            let mut room = Room::new(is_assigned, sigma_down_m);
            let end = room.arm();
            println!("{context}: up to {:.0} rad/s", room.fastest);
            let end = end.unwrap_or_else(|| panic!("{context}: it took off with {} rad/s", room.fastest));
            let source = (!is_assigned).then_some(PositionSource::Outside(LIDAR));
            assert_eq!(end.starts_from, source, "{context}");
            let doubts = end.gave_up.unwrap();
            let doubted = doubts.iter().next().unwrap();
            assert_eq!(doubted.quantity, NavQuantity::Height, "{context}");
            assert!(
                matches!(doubted.doubt, Doubt::NotMeasured { .. }),
                "{context}: {doubted}"
            );
        }
    }
}
