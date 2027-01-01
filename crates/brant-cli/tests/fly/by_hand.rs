//! Flights of a config beside flights whose parts are put together here, as a program without a config would do it. So
//! a setting that doesn't arrive, or arrives in the wrong place, shows.
//!
//! There are two kinds. In one, the config says no more than it must, and the numbers here are those of the autopilot's
//! own tests in `brant-flight/tests/closed_loop`. In the other, each key has a number that isn't its default.

use std::f64::consts::{FRAC_PI_2, TAU};
use std::fs;

use brant_cli::config::{
    BlocksConfig, ControllerConfig, Date, EstimatorConfig, EstimatorKind, FlightConfig, GnssConfig, GuidanceConfig,
    ImuConfig, LateMeasurements, Scheme, SensorsConfig, VehicleKind,
};
use brant_cli::fly::{self, ActuatorSettings, FlightRecord};
use brant_cli::imu_noise::ImuNoiseRecord;
use brant_cli::scene::SceneRecord;
use brant_flight::orientate::vehicle::path::{IntegralLineOfSight, LineOfSight, PurePursuit, VectorField};
use brant_flight::{
    AttitudeLaw, AttitudeThrust, Autopilot, AutopilotConfig, CourseLaw, FixedWing, FixedWingActuators, FromPath, Leg,
    Multirotor, OutsideLimits, PathFollower, PathPoint, Turn, Vehicle, aerosonde, x500,
};
use brant_msgs::message::OutsideStatus;
use strapdown::nalgebra::{SVector, UnitQuaternion, Vector3};
use strapdown::uom::si::angle::{degree, radian};
use strapdown::uom::si::f64::{
    Acceleration, Angle, AngularVelocity, Length, MagneticFluxDensity, Pressure, Time, Velocity,
};
use strapdown::uom::si::length::meter;
use strapdown::uom::si::magnetic_flux_density::microtesla;
use strapdown::uom::si::pressure::pascal;
use strapdown::uom::si::velocity::meter_per_second;
use strapdown::uom::si::{acceleration, angular_velocity, time};
use strapdown::{
    AccelBiasWalk, AccelNoise, Estimator, Geodetic, GyroBiasWalk, GyroNoise, LatitudeLongitude, LinearVelocity, Ltp,
    Micros, Plant, RollPitchHeading, Rot, SensorSource, StartBiases, StartSigmas, StartState, TangentPlane, Vec3,
    earth_rate,
};
use strapdown_cli::log::{FlightTruth, LogItem};
use strapdown_cli::magnetic_field::earth_magnetic_field;
use strapdown_cli::replay::AnyIns;
use strapdown_physics as physics;
use strapdown_physics::{
    Aerosonde, Airframe, AirspeedErrors, BaroErrors, BodyState, Earth, Environment, FlightDynamics, GnssErrors,
    GnssLastingErrors, GustConditions, Gusts, ImuErrors, ImuModel, MagErrors, Seed, SensorErrors, SensorSuite,
    Simulator, SimulatorConfig, Wind,
};

use crate::common::{folder, one_line, read_log};

/// Everything that a config chooses, made without one.
struct ByHand<F, L, A, V: Vehicle> {
    seed: u64,
    date: Date,
    /// Touches the Earth where the flight starts, so the first leg begins at its origin.
    plane: TangentPlane,
    wind: Wind,
    airframe: F,
    state: BodyState,
    lag: SVector<f64, 4>,
    sensors: SensorErrors,
    estimator: EstimatorConfig,
    path_law: L,
    attitude_law: A,
    vehicle: V,
    actuators: V::Actuators,
    /// Each leg with its speed.
    legs: Vec<(Leg, Velocity)>,
}

fn meters(number: f64) -> Length {
    Length::new::<meter>(number)
}

fn meters_per_second(number: f64) -> Velocity {
    Velocity::new::<meter_per_second>(number)
}

fn pascals(number: f64) -> Pressure {
    Pressure::new::<pascal>(number)
}

/// The plane at the start of all flights here, at a height in metres.
fn plane(height: f64) -> TangentPlane {
    let origin = LatitudeLongitude {
        latitude: Angle::new::<degree>(45.0),
        longitude: Angle::new::<degree>(10.0),
    };
    TangentPlane::new(Geodetic::new(origin, meters(height)).unwrap())
}

/// So many metres to the north and to the east of the start, at a height.
fn point(north: f64, east: f64, height: f64) -> PathPoint {
    PathPoint {
        north: meters(north),
        east: meters(east),
        height: meters(height),
    }
}

/// The state of a vehicle at the origin of `plane`, with its nose up by `pitch`. The heading is in radians.
fn start(plane: &TangentPlane, heading: f64, pitch: Angle, velocity: Vec3<Ltp, LinearVelocity>) -> BodyState {
    let attitude = Rot::from_roll_pitch_heading(RollPitchHeading {
        pitch,
        heading: Angle::new::<radian>(heading),
        ..RollPitchHeading::default()
    });
    let attitude = plane.axes() * attitude;
    BodyState {
        position: plane.to_ecef(&Vec3::zeros()),
        velocity: plane.axes() * velocity,
        attitude,
        rate: attitude.inverse() * earth_rate(),
    }
}

/// The start of the estimator: one standard deviation off in each direction.
fn estimator_start(plane: &TangentPlane, truth: &BodyState) -> StartState {
    let axes = plane.axes();
    let turn = Vector3::new(1.0, -1.0, 2.0).map(f64::to_radians);
    StartState {
        time: Micros(0),
        position: truth.position + axes * Vec3::north_east_down::<meter>(2.0, -2.0, 2.0),
        velocity: truth.velocity + axes * Vec3::north_east_down::<meter_per_second>(-0.2, 0.2, 0.2),
        attitude: Rot::from_raw(UnitQuaternion::from_scaled_axis(axes.raw() * turn) * truth.attitude.raw()),
        biases: StartBiases::default(),
        sigmas: StartSigmas {
            position: Length::new::<meter>(2.0),
            velocity: Velocity::new::<meter_per_second>(0.2),
            tilt: Angle::new::<degree>(1.0),
            heading: Angle::new::<degree>(2.0),
            accel_bias: Acceleration::new::<acceleration::meter_per_second_squared>(0.03),
            gyro_bias: AngularVelocity::new::<angular_velocity::radian_per_second>(1e-3),
            baro_bias: Length::new::<meter>(42.0),
            mag_bias: MagneticFluxDensity::new::<microtesla>(1.0),
        },
    }
}

fn imu_errors(model: ImuModel, vibration: f64) -> ImuErrors {
    ImuErrors {
        accel_turn_on: Acceleration::new::<acceleration::meter_per_second_squared>(0.03),
        gyro_turn_on: AngularVelocity::new::<angular_velocity::radian_per_second>(1e-3),
        accel_bias_walk: AccelBiasWalk::per_root_second::<acceleration::meter_per_second_squared>(1e-4),
        gyro_bias_walk: GyroBiasWalk::per_root_second::<angular_velocity::radian_per_second>(1e-6),
        ..model.errors().with_vibration(vibration)
    }
}

/// The sensors of the autopilot's own tests, without one for the airspeed.
fn sensor_errors() -> SensorErrors {
    SensorErrors {
        gnss: Some(GnssErrors {
            position_ned: [1.5, 1.5, 3.0].map(Length::new::<meter>),
            velocity_ned: [0.1, 0.1, 0.2].map(Velocity::new::<meter_per_second>),
            interval: Micros(1_000_000),
            first_at: Micros(1_002_000),
            lever_arm: Vec3::forward_right_down::<meter>(0.0, 0.0, -0.1),
            lasting: None,
            gaps: None,
            sky: None,
        }),
        baro: Some(BaroErrors {
            noise: pascals(2.0),
            bias: pascals(500.0),
            bias_time_constant: Time::new::<time::hour>(24.0),
            limit: pascals(125_000.0),
            interval: Micros(40_000),
            first_at: Micros(1_000),
            delay: Micros(0),
        }),
        mag: Some(MagErrors {
            noise: MagneticFluxDensity::new::<microtesla>(0.5),
            bias: MagneticFluxDensity::new::<microtesla>(1.0),
            bias_time_constant: Time::new::<time::hour>(1_000.0),
            limit: MagneticFluxDensity::new::<microtesla>(4_900.0),
            interval: Micros(100_000),
            first_at: Micros(3_000),
            delay: Micros(0),
        }),
        ..SensorErrors::new(imu_errors(ImuModel::Bmi088, 5.0))
    }
}

fn airspeed_errors() -> AirspeedErrors {
    AirspeedErrors {
        noise: pascals(3.0),
        bias: pascals(5.0),
        bias_time_constant: Time::new::<time::second>(300.0),
        limit: pascals(4_000.0),
        interval: Micros(20_000),
        first_at: Micros(2_000),
        delay: Micros(0),
    }
}

/// Flies `config` as the command does. Then flies `by_hand`, and checks that the log of the first flight has what
/// happens in this one: the estimate, the truth, the actuators and the path, at each step and to the last bit.
fn check<F, L, A, V>(
    config: &FlightConfig,
    by_hand: ByHand<F, L, A, V>,
    for_airframe: fn(&V::Actuators) -> F::Actuators,
    for_log: fn(&V::Actuators) -> ActuatorSettings,
) where
    F: Airframe<4>,
    L: CourseLaw,
    A: AttitudeLaw,
    V: Vehicle<Command: FromPath, Motion = AttitudeThrust>,
{
    let summary = fly::run(config).unwrap();
    let items = read_log(&config.output.folder.join("flight.mcap"));
    let mut logged = items
        .iter()
        .filter(|item| !matches!(item, LogItem::Start(_) | LogItem::Event(_) | LogItem::Report { .. }))
        // What is there to be drawn. Nothing flies by that.
        .filter(|item| SceneRecord::from_item(item).unwrap().is_none())
        // What the estimators were told, which is as stated here.
        .filter(|item| ImuNoiseRecord::from_item(item).unwrap().is_none());

    let ByHand { plane, state, .. } = by_hand;
    let environment = Environment {
        earth: Earth::wgs84(),
        wind: by_hand.wind,
        magnetic_field: earth_magnetic_field(&state.position, by_hand.date).unwrap(),
    };
    let mut world = Simulator::new(
        FlightDynamics::new(by_hand.airframe, environment, state, by_hand.lag, Micros(0)),
        SensorSuite::new(by_hand.sensors, Seed::single(by_hand.seed)).unwrap(),
        for_airframe(&by_hand.actuators),
        SimulatorConfig::default(),
    )
    .unwrap();
    let estimator_start = estimator_start(&plane, &state);
    let estimator = AnyIns::new(&by_hand.estimator, &estimator_start, Some(by_hand.date)).unwrap();
    let settings = AutopilotConfig {
        plane,
        start_actuators: by_hand.actuators,
        samples_per_command: 5,
        outside: OutsideLimits::default(),
    };
    let (follower, attitude_law) = (PathFollower::new(by_hand.path_law), by_hand.attitude_law);
    let mut autopilot = Autopilot::new(estimator, follower, attitude_law, by_hand.vehicle, settings).unwrap();

    assert_eq!(summary.legs.len(), by_hand.legs.len());
    for ((leg, speed), (flown, number)) in by_hand.legs.into_iter().zip(summary.legs.iter().zip(1..)) {
        autopilot.follow(leg, speed).unwrap();
        let (mut turned, mut last_bearing, mut last_setpoint) = (0.0, None, None);
        while world.time() < flown.end {
            let time = Micros(world.time().0.saturating_add(4_000));
            world.advance(time).unwrap();
            let mut events = Vec::new();
            while let Some(event) = world.next().unwrap() {
                events.push(event);
            }
            let output = autopilot.step(time, &events, &mut |_| {});
            let solution = autopilot.estimator().solution();
            let truth = FlightTruth {
                time,
                state: *world.state(),
                airspeed: world.air().unwrap().velocity.norm(),
            };
            // There is none before the path has been worked out for the first time.
            let setpoint = output.status.setpoint;
            let name = by_hand.estimator.name.clone().unwrap_or_else(|| "ekf".to_owned());
            let settings = for_log(&output.actuators);
            let expected = [
                LogItem::Solution { name, solution },
                LogItem::Truth(truth),
                FlightRecord::Actuators { time, settings }.to_item().unwrap(),
            ];
            let path = setpoint.map(|setpoint| {
                let leg = number;
                FlightRecord::Path { time, leg, setpoint }.to_item().unwrap()
            });
            let sources = FlightRecord::Sources(OutsideStatus::new(time, &output.status));
            for expected in expected.into_iter().chain(path).chain([sources.to_item().unwrap()]) {
                assert_eq!(*logged.next().unwrap(), expected);
            }
            world.command(&for_airframe(&output.actuators)).unwrap();

            // The leg ends in the step in which its end is reached, not before and not after. That is one of the steps in
            // which the path is worked out.
            let is_over = if let Leg::Orbit { center, turns, .. } = leg {
                if setpoint != last_setpoint {
                    let place = plane.to_local(&solution.position).get::<meter>();
                    let bearing = (place.y - center.east.get::<meter>()).atan2(place.x - center.north.get::<meter>());
                    turned += last_bearing.map_or(0.0, |last| (bearing - last + 1.5 * TAU) % TAU - TAU / 2.0) / TAU;
                    last_bearing = Some(bearing);
                }
                f64::abs(turned) >= turns.unwrap()
            } else {
                setpoint.is_some_and(|setpoint| setpoint.remaining.unwrap() <= Length::default())
            };
            last_setpoint = setpoint;
            assert_eq!(is_over, time == flown.end, "leg {number}, {time:?}");
        }
    }
    assert!(logged.next().is_none());
}

/// The level leg to the north for 5 s that [`one_line`] has.
fn leg_to_the_north(speed: Velocity) -> Vec<(Leg, Velocity)> {
    let to = PathPoint {
        north: speed * Time::new::<time::second>(5.0),
        ..point(0.0, 0.0, 250.0)
    };
    let from = point(0.0, 0.0, 250.0);
    vec![(Leg::Line { from, to }, speed)]
}

/// How fast the rotors turn in hover, as the simulator wants it.
fn hover_lag() -> SVector<f64, 4> {
    SVector::repeat(x500::hover_speed().get::<angular_velocity::radian_per_second>())
}

#[test]
fn a_multirotor() {
    let mut config = one_line(VehicleKind::Multirotor, 5.0, &folder("by_hand_multirotor"));
    config.output.solution_interval_s = 0.0;
    let speed = meters_per_second(5.0);
    let vehicle = Multirotor::new(&x500::properties(), &x500::response()).unwrap();
    let law = x500::path_laws(speed).unwrap().line_of_sight;
    let plane = plane(250.0);
    let brant_cli::config::FlightSource::Simulator { seed, date, .. } = config.source else {
        panic!("expected simulator source");
    };
    let by_hand = ByHand {
        seed,
        date: date.unwrap(),
        plane,
        wind: Wind::Calm,
        airframe: physics::Multirotor::x500().unwrap(),
        state: start(&plane, 0.0, Angle::default(), Vec3::zeros()),
        lag: hover_lag(),
        sensors: sensor_errors(),
        estimator: config.estimator.clone(),
        path_law: law,
        attitude_law: x500::geometric().unwrap(),
        vehicle,
        actuators: [x500::hover_speed(); 4],
        legs: leg_to_the_north(speed),
    };
    check(
        &config,
        by_hand,
        |speeds| *speeds,
        |speeds| ActuatorSettings::Multirotor(*speeds),
    );
}

fn for_airframe(actuators: &FixedWingActuators) -> physics::FixedWingActuators {
    physics::FixedWingActuators {
        elevator: actuators.elevator,
        aileron: actuators.aileron,
        rudder: actuators.rudder,
        throttle: actuators.throttle,
    }
}

#[test]
fn a_fixed_wing() {
    let mut config = one_line(VehicleKind::FixedWing, 5.0, &folder("by_hand_fixed_wing"));
    config.output.solution_interval_s = 0.0;
    config.guidance = GuidanceConfig::VectorField {
        approach_angle_deg: None,
        gain_per_m: None,
    };
    config.controller = ControllerConfig::PID;
    let speed = meters_per_second(25.0);
    let vehicle = FixedWing::new(&aerosonde::properties(), &aerosonde::response()).unwrap();
    let law = aerosonde::path_laws(speed).unwrap().vector_field;
    let trim = vehicle.level_flight(speed);
    let actuators = FixedWingActuators {
        elevator: trim.elevator,
        throttle: trim.throttle,
        ..aerosonde::cruise_actuators()
    };
    assert!(trim.pitch.get::<radian>() > 0.0);
    let plane = plane(250.0);
    let to_the_north = Vec3::north_east_down::<meter_per_second>(25.0, 0.0, 0.0);
    let brant_cli::config::FlightSource::Simulator { seed, date, .. } = config.source else {
        panic!("expected simulator source");
    };
    let by_hand = ByHand {
        seed,
        date: date.unwrap(),
        plane,
        wind: Wind::Calm,
        airframe: Aerosonde::new().unwrap(),
        state: start(&plane, 0.0, trim.pitch, to_the_north),
        lag: Aerosonde::settled(&for_airframe(&actuators)),
        sensors: SensorErrors {
            airspeed: Some(airspeed_errors()),
            ..sensor_errors()
        },
        estimator: config.estimator.clone(),
        path_law: law,
        attitude_law: aerosonde::pid().unwrap(),
        vehicle,
        actuators,
        legs: leg_to_the_north(speed),
    };
    check(&config, by_hand, for_airframe, |actuators| {
        ActuatorSettings::FixedWing(*actuators)
    });
}

/// Checks that the sensors of a config have no number that they would have without it. A new key has no place in the
/// pattern, so it can't be forgotten here.
fn assert_no_defaults(config: &FlightConfig) {
    let SensorsConfig {
        imu,
        // What uses these isn't in these flights: see `sensors.rs`.
        odometry: _,
        range: _,
        gnss,
        // One of the two flights has the sensor, and the other one doesn't.
        baro,
        mag,
        airspeed,
        // A flight refuses it.
        lidar: _,
        tags: _,
        camera: _,
    } = config.sensors.clone().unwrap();
    let ImuConfig {
        model,
        noise_scale,
        accel_noise_m_s2_per_sqrt_hz,
        gyro_noise_rad_s_per_sqrt_hz,
        accel_bias_walk_m_s2_per_sqrt_s,
        gyro_bias_walk_rad_s_per_sqrt_s,
        // See `own_parts.rs`.
        estimator: _,
    } = imu[0];
    let default = ImuConfig::default();
    assert_ne!(model, default.model);
    // One flight has the noise of a model, and the other one states it.
    let states_noise = accel_noise_m_s2_per_sqrt_hz.is_some() && gyro_noise_rad_s_per_sqrt_hz.is_some();
    assert_ne!(states_noise, noise_scale.to_bits() != default.noise_scale.to_bits());
    assert!(accel_bias_walk_m_s2_per_sqrt_s.unwrap() > default.accel_bias_walk());
    assert!(gyro_bias_walk_rad_s_per_sqrt_s.unwrap() > default.gyro_bias_walk());
    let GnssConfig {
        model: _,
        position_ned_m,
        velocity_ned_m_s,
        lasting,
        interval_s,
        delay_s,
        lever_arm_m,
        // See `receivers.rs`.
        receivers: _,
    } = gnss.unwrap();
    assert!(position_ned_m.is_some() && velocity_ned_m_s.is_some() && interval_s.is_some());
    let default = GnssConfig::default();
    assert_ne!(delay_s.to_bits(), default.delay_s.to_bits());
    assert_ne!(lever_arm_m, default.lever_arm_m);
    let is_multirotor = config.vehicle.kind() == VehicleKind::Multirotor;
    assert_eq!(lasting.is_some(), is_multirotor);
    assert_eq!(
        (baro.is_some(), mag.is_some(), airspeed.is_some()),
        (is_multirotor, !is_multirotor, is_multirotor)
    );
}

/// The config in `text`, which says nothing of the output.
fn read(text: &str, name: &str) -> FlightConfig {
    let folder = folder(name);
    let path = folder.join("flight.toml");
    let output = format!("[output]\nfolder = '{}'\nsolution_interval_s = 0\n", folder.display());
    fs::write(&path, [text, &output].concat()).unwrap();
    let config = FlightConfig::read(&path).unwrap();
    assert_no_defaults(&config);
    config
}

/// A flight of a multirotor in which no setting has its default: a line, an orbit to the left and one to the right.
const MULTIROTOR: &str = r#"
[source]
kind = "simulator"
seed = 3
date = 2025-03-04

[source.start]
latitude_deg = 45
longitude_deg = 10
height_m = 300
course_deg = 30
speed_m_s = 2

[source.wind]
kind = "gusts"
to_north_m_s = 1.5
to_east_m_s = -2.5
speed_at_20_feet_m_s = 6
height_above_ground_m = 60
airspeed_m_s = 4.5

[sensors.imu]
model = "lsm6dso"
noise_scale = 3
accel_bias_walk_m_s2_per_sqrt_s = 1.5e-4
gyro_bias_walk_rad_s_per_sqrt_s = 2e-6

[sensors.gnss]
interval_s = 0.4
delay_s = 0.12
position_ned_m = [1.1, 1.2, 2.5]
velocity_ned_m_s = [0.11, 0.12, 0.25]
lasting = { position_ned_m = [1.6, 1.7, 3.1], time_constant_s = 250 }
lever_arm_m = [0.05, 0.02, -0.15]

[sensors.baro]
noise_pa = 2.2
interval_s = 0.048

[sensors.airspeed]
noise_pa = 3.3
interval_s = 0.024

[vehicle]
kind = "multirotor"

[estimator]
name = "mine"
kind = "ukf"
accel_noise_m_s2_per_sqrt_hz = 0.02
gyro_noise_rad_s_per_sqrt_hz = 0.002
accel_bias_walk_m_s2_per_sqrt_s = 2e-4
gyro_bias_walk_rad_s_per_sqrt_s = 3e-6
gnss_scale = 1.2
gnss_lasting_error_ned_m = [0, 0, 0]
gnss_lever_arm_m = [0.04, 0.03, -0.16]
gate_probability = 0.99
gate_inflation = 1.5
gate_forced_after = 7
baro = true
baro_bias_walk_m_per_sqrt_h = 11
late_measurements = "rollback"

[guidance]
kind = "integral-line-of-sight"
lookahead_m = 7
integral_gain_m_s = 0.3

[controller]
kind = "pid"

[[leg]]
kind = "line"
north_m = 12
east_m = 8
height_m = 302
speed_m_s = 4

[[leg]]
kind = "orbit"
north_m = 17.5
east_m = 0
height_m = 303
radius_m = 10
direction = "left"
turns = 0.25
speed_m_s = 3

[[leg]]
kind = "orbit"
north_m = 36
east_m = 12
height_m = 301
radius_m = 12
direction = "right"
turns = 0.15
speed_m_s = 2.5
"#;

/// The wind of a file that has gusts.
fn gusts([to_north, to_east]: [f64; 2], at_20_feet: f64, height: f64, airspeed: f64, seed: u64) -> Wind {
    let conditions = GustConditions {
        mean: Vec3::north_east_down::<meter_per_second>(to_north, to_east, 0.0),
        speed_at_20_feet: meters_per_second(at_20_feet),
        height_above_ground: meters(height),
        airspeed: meters_per_second(airspeed),
    };
    Wind::Gusts(Gusts::new(conditions, Seed::single(seed)).unwrap())
}

/// The legs of [`MULTIROTOR`], and how fast it flies them.
fn multirotor_legs() -> Vec<(Leg, Velocity)> {
    let line = Leg::Line {
        from: point(0.0, 0.0, 300.0),
        to: point(12.0, 8.0, 302.0),
    };
    let to_the_left = Leg::Orbit {
        center: point(17.5, 0.0, 303.0),
        radius: meters(10.0),
        direction: Turn::Left,
        turns: Some(0.25),
    };
    let to_the_right = Leg::Orbit {
        center: point(36.0, 12.0, 301.0),
        radius: meters(12.0),
        direction: Turn::Right,
        turns: Some(0.15),
    };
    vec![
        (line, meters_per_second(4.0)),
        (to_the_left, meters_per_second(3.0)),
        (to_the_right, meters_per_second(2.5)),
    ]
}

/// What drifts in the fixes of the multirotor's receiver.
fn lasting_errors() -> GnssLastingErrors {
    GnssLastingErrors {
        position_ned: [1.6, 1.7, 3.1].map(meters),
        position_time_constant: Time::new::<time::second>(250.0),
        velocity_ned: [0.0; 3].map(meters_per_second),
        velocity_time_constant: Time::new::<time::second>(250.0),
    }
}

/// What [`MULTIROTOR`] says, with this path law.
fn multirotor<L: CourseLaw>(law: L) -> ByHand<physics::Multirotor, L, impl AttitudeLaw, Multirotor> {
    let vehicle = Multirotor::new(&x500::properties(), &x500::response()).unwrap();
    let plane = plane(300.0);
    let course = 30_f64.to_radians();
    let velocity = Vec3::north_east_down::<meter_per_second>(2.0 * course.cos(), 2.0 * course.sin(), 0.0);
    let default = sensor_errors();
    let sensors = SensorErrors {
        gnss: Some(GnssErrors {
            position_ned: [1.1, 1.2, 2.5].map(meters),
            velocity_ned: [0.11, 0.12, 0.25].map(meters_per_second),
            interval: Micros(400_000),
            first_at: Micros(402_000),
            lever_arm: Vec3::forward_right_down::<meter>(0.05, 0.02, -0.15),
            lasting: Some(lasting_errors()),
            ..default.gnss.unwrap()
        }),
        gnss_delay: Micros(120_000),
        baro: default.baro.map(|baro| BaroErrors {
            noise: pascals(2.2),
            interval: Micros(48_000),
            ..baro
        }),
        mag: None,
        airspeed: Some(AirspeedErrors {
            noise: pascals(3.3),
            interval: Micros(24_000),
            ..airspeed_errors()
        }),
        imu: ImuErrors {
            accel_bias_walk: AccelBiasWalk::per_root_second::<acceleration::meter_per_second_squared>(1.5e-4),
            gyro_bias_walk: GyroBiasWalk::per_root_second::<angular_velocity::radian_per_second>(2e-6),
            ..imu_errors(ImuModel::Lsm6dso, 3.0)
        },
        ..default
    };
    ByHand {
        seed: 3,
        date: Date {
            year: 2025,
            month: 3,
            day: 4,
        },
        plane,
        wind: gusts([1.5, -2.5], 6.0, 60.0, 4.5, 3),
        airframe: physics::Multirotor::x500().unwrap(),
        state: start(&plane, course, Angle::default(), velocity),
        lag: hover_lag(),
        sensors,
        estimator: EstimatorConfig {
            name: Some("mine".to_owned()),
            kind: EstimatorKind::Ukf,
            own_states: None,
            imu: None,
            imu_noise_scale: None,
            accel_noise_m_s2_per_sqrt_hz: Some(0.02),
            gyro_noise_rad_s_per_sqrt_hz: Some(0.002),
            accel_bias_walk_m_s2_per_sqrt_s: Some(2e-4),
            gyro_bias_walk_rad_s_per_sqrt_s: Some(3e-6),
            gnss_scale: 1.2,
            gnss_lasting_error_ned_m: Some([0.0; 3]),
            gnss_timing_error_s: 0.0,
            gnss_unmodeled_velocity_m_s: 0.0,
            unaided_acceleration_m_s2: None,
            moves_nose_first: false,
            imu_calibration: false,
            gnss_lever_arm_m: [0.04, 0.03, -0.16],
            gate: true,
            gate_probability: Some(0.99),
            gate_inflation: Some(1.5),
            gate_forced_after: Some(7),
            baro: true,
            baro_bias_walk_m_per_sqrt_h: Some(11.0),
            mag: false,
            mag_bias_walk_ut_per_sqrt_h: None,
            unmodeled_magnetic_field_ut: None,
            airspeed: false,
            least_airspeed_m_s: None,
            wind_walk_m_s_per_sqrt_s: None,
            sideslip_deg: None,
            standstill: false,
            standstill_accel_noise_m_s2_per_sqrt_hz: None,
            standstill_gyro_noise_rad_s_per_sqrt_hz: None,
            late_measurements: LateMeasurements::Rollback,
            heading_search: true,
            scheme: Scheme::Single,
            blocks: BlocksConfig::NONE,
        },
        path_law: law,
        attitude_law: x500::pid().unwrap(),
        vehicle,
        actuators: [x500::hover_speed(); 4],
        legs: multirotor_legs(),
    }
}

#[test]
fn every_key_of_a_multirotor_arrives() {
    let config = read(MULTIROTOR, "every_key_multirotor");
    let law = IntegralLineOfSight::new(7.0, 0.3).unwrap();
    check(
        &config,
        multirotor(law),
        |speeds| *speeds,
        |speeds| ActuatorSettings::Multirotor(*speeds),
    );
}

/// The laws that the two files with every key don't have.
#[test]
fn the_lookahead_of_the_other_laws_arrives() {
    let with = |law: &str| {
        let its_own = "kind = \"integral-line-of-sight\"\nlookahead_m = 7\nintegral_gain_m_s = 0.3";
        assert!(MULTIROTOR.contains(its_own));
        read(&MULTIROTOR.replace(its_own, law), "every_law")
    };
    check(
        &with("kind = \"line-of-sight\"\nlookahead_m = 9"),
        multirotor(LineOfSight::new(9.0).unwrap()),
        |speeds| *speeds,
        |speeds| ActuatorSettings::Multirotor(*speeds),
    );
    check(
        &with("kind = \"pure-pursuit\"\nlookahead_m = 8"),
        multirotor(PurePursuit::new(8.0).unwrap()),
        |speeds| *speeds,
        |speeds| ActuatorSettings::Multirotor(*speeds),
    );
}

/// A flight of an aircraft in which no setting has its default. The estimator uses the sensor that [`MULTIROTOR`]
/// switches off, and has no gate.
const FIXED_WING: &str = r#"
[source]
kind = "simulator"
seed = 4
date = 2027-08-09

[source.start]
latitude_deg = 45
longitude_deg = 10
height_m = 350
course_deg = 200
speed_m_s = 27

[source.wind]
kind = "gusts"
to_north_m_s = 3
to_east_m_s = -4
speed_at_20_feet_m_s = 7
height_above_ground_m = 80
airspeed_m_s = 26.5

[sensors.imu]
model = "icm42688p"
accel_noise_m_s2_per_sqrt_hz = 7e-3
gyro_noise_rad_s_per_sqrt_hz = 9e-4
accel_bias_walk_m_s2_per_sqrt_s = 2.5e-4
gyro_bias_walk_rad_s_per_sqrt_s = 3e-6

[sensors.gnss]
interval_s = 0.6
delay_s = 0.18
position_ned_m = [1.3, 1.4, 2.7]
velocity_ned_m_s = [0.13, 0.14, 0.27]
lever_arm_m = [0.3, 0.01, -0.12]

[sensors.mag]
noise_ut = 0.6
interval_s = 0.12

[vehicle]
kind = "fixed-wing"

[estimator]
name = "mine"
kind = "ukf"
accel_noise_m_s2_per_sqrt_hz = 0.03
gyro_noise_rad_s_per_sqrt_hz = 0.003
accel_bias_walk_m_s2_per_sqrt_s = 3e-4
gyro_bias_walk_rad_s_per_sqrt_s = 4e-6
gnss_scale = 1.3
gnss_lasting_error_ned_m = [0, 0, 0]
gnss_lever_arm_m = [0.31, 0.02, -0.13]
gate = false
mag = true
mag_bias_walk_ut_per_sqrt_h = 0.7
unmodeled_magnetic_field_ut = 2.5
late_measurements = "delayed_horizon"

[guidance]
kind = "vector-field"
approach_angle_deg = 40
gain_per_m = 0.03

[controller]
kind = "geometric"

[[leg]]
kind = "line"
north_m = -150
east_m = -60
height_m = 353
speed_m_s = 26

[[leg]]
kind = "orbit"
north_m = -210
east_m = 100
height_m = 351
radius_m = 170
direction = "left"
turns = 0.1
speed_m_s = 25.5
"#;

/// The sensors of [`FIXED_WING`].
fn fixed_wing_sensors() -> SensorErrors {
    let default = sensor_errors();
    SensorErrors {
        gnss: Some(GnssErrors {
            position_ned: [1.3, 1.4, 2.7].map(meters),
            velocity_ned: [0.13, 0.14, 0.27].map(meters_per_second),
            interval: Micros(600_000),
            first_at: Micros(602_000),
            lever_arm: Vec3::forward_right_down::<meter>(0.3, 0.01, -0.12),
            lasting: None,
            gaps: None,
            sky: None,
        }),
        gnss_delay: Micros(180_000),
        baro: None,
        mag: default.mag.map(|mag| MagErrors {
            noise: MagneticFluxDensity::new::<microtesla>(0.6),
            interval: Micros(120_000),
            ..mag
        }),
        imu: ImuErrors {
            accel_noise: AccelNoise::per_root_hertz::<acceleration::meter_per_second_squared>(7e-3),
            gyro_noise: GyroNoise::per_root_hertz::<angular_velocity::radian_per_second>(9e-4),
            accel_bias_walk: AccelBiasWalk::per_root_second::<acceleration::meter_per_second_squared>(2.5e-4),
            gyro_bias_walk: GyroBiasWalk::per_root_second::<angular_velocity::radian_per_second>(3e-6),
            ..imu_errors(ImuModel::Icm42688p, 1.0)
        },
        ..default
    }
}

#[test]
fn every_key_of_a_fixed_wing_arrives() {
    let vehicle = FixedWing::new(&aerosonde::properties(), &aerosonde::response()).unwrap();
    let plane = plane(350.0);
    // Its nose points into the wind, by the angle at which the wind doesn't carry it to the side.
    let course = 200_f64.to_radians();
    let (airspeed, to_north, to_east) = (27.0, 3.0, -4.0);
    let to_the_right = course + FRAC_PI_2;
    let wind_to_the_right = to_north * to_the_right.cos() + to_east * to_the_right.sin();
    let heading = course + (-wind_to_the_right / airspeed).asin();
    let velocity = Vec3::north_east_down::<meter_per_second>(
        airspeed * heading.cos() + to_north,
        airspeed * heading.sin() + to_east,
        0.0,
    );
    let trim = vehicle.level_flight(meters_per_second(airspeed));
    let actuators = FixedWingActuators {
        elevator: trim.elevator,
        throttle: trim.throttle,
        ..aerosonde::cruise_actuators()
    };
    let line = Leg::Line {
        from: point(0.0, 0.0, 350.0),
        to: point(-150.0, -60.0, 353.0),
    };
    let orbit = Leg::Orbit {
        center: point(-210.0, 100.0, 351.0),
        radius: meters(170.0),
        direction: Turn::Left,
        turns: Some(0.1),
    };
    let law = VectorField::new(40_f64.to_radians(), 0.03).unwrap();
    let by_hand = ByHand {
        seed: 4,
        date: Date {
            year: 2027,
            month: 8,
            day: 9,
        },
        plane,
        wind: gusts([to_north, to_east], 7.0, 80.0, 26.5, 4),
        airframe: Aerosonde::new().unwrap(),
        state: start(&plane, heading, trim.pitch, velocity),
        lag: Aerosonde::settled(&for_airframe(&actuators)),
        sensors: fixed_wing_sensors(),
        estimator: EstimatorConfig {
            name: Some("mine".to_owned()),
            kind: EstimatorKind::Ukf,
            own_states: None,
            imu: None,
            imu_noise_scale: None,
            accel_noise_m_s2_per_sqrt_hz: Some(0.03),
            gyro_noise_rad_s_per_sqrt_hz: Some(0.003),
            accel_bias_walk_m_s2_per_sqrt_s: Some(3e-4),
            gyro_bias_walk_rad_s_per_sqrt_s: Some(4e-6),
            gnss_scale: 1.3,
            gnss_lasting_error_ned_m: Some([0.0; 3]),
            gnss_timing_error_s: 0.0,
            gnss_unmodeled_velocity_m_s: 0.0,
            unaided_acceleration_m_s2: None,
            moves_nose_first: false,
            imu_calibration: false,
            gnss_lever_arm_m: [0.31, 0.02, -0.13],
            gate: false,
            gate_probability: None,
            gate_inflation: None,
            gate_forced_after: None,
            baro: false,
            baro_bias_walk_m_per_sqrt_h: None,
            mag: true,
            mag_bias_walk_ut_per_sqrt_h: Some(0.7),
            unmodeled_magnetic_field_ut: Some(2.5),
            airspeed: false,
            least_airspeed_m_s: None,
            wind_walk_m_s_per_sqrt_s: None,
            sideslip_deg: None,
            standstill: false,
            standstill_accel_noise_m_s2_per_sqrt_hz: None,
            standstill_gyro_noise_rad_s_per_sqrt_hz: None,
            late_measurements: LateMeasurements::DelayedHorizon,
            heading_search: true,
            scheme: Scheme::Single,
            blocks: BlocksConfig::NONE,
        },
        path_law: law,
        attitude_law: aerosonde::geometric().unwrap(),
        vehicle,
        actuators,
        legs: vec![(line, meters_per_second(26.0)), (orbit, meters_per_second(25.5))],
    };
    let config = read(FIXED_WING, "every_key_fixed_wing");
    check(&config, by_hand, for_airframe, |actuators| {
        ActuatorSettings::FixedWing(*actuators)
    });
}
