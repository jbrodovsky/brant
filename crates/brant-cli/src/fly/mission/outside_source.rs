//! Flights with a source of positions that speaks MAVLink. It sees the true place of the vehicle, with errors.
//!
//! The plots of the tracks, which are left in the temporary folder, are those of the guide.

use std::collections::VecDeque;
use std::net::{SocketAddr, UdpSocket};
use std::path::Path;

use brant::mavlink::mavlink::dialects::common::{
    COMMAND_LONG_DATA, MISSION_COUNT_DATA, MISSION_ITEM_INT_DATA, MavCmd, MavFrame, MavMessage, MavMissionResult,
    MavMissionType, ODOMETRY_DATA, TIMESYNC_DATA,
};
use brant::mavlink::mavlink::{MAVLinkV2MessageRaw, MavHeader, MavlinkVersion, Message as _};
use num_traits::AsPrimitive;
use rand_chacha::ChaCha8Rng;
use rand_core::SeedableRng;
use rand_distr::{Distribution, StandardNormal};
use strapdown::nalgebra::{Quaternion, UnitQuaternion, Vector3};
use strapdown_physics::BodyState;

use super::*;
use crate::config::{
    AxisDirection, FlightConfig, OdometryConfig, OdometryMountingConfig, OdometryStartConfig, OutageConfig,
};
use crate::fly::made_up::scratch;
use crate::fly::mission_setup;
use crate::fly::vehicle::X500;

/// The errors of the source, in metres and in m/s. It says the truth about them.
const POSITION_SIGMA: f64 = 0.1;
const VELOCITY_SIGMA: f64 = 0.05;
/// The source sends this often.
const SOURCE_INTERVAL: Micros = Micros(100_000);
/// The component id of the source, which is that of a visual odometry.
const SOURCE: u8 = 197;

/// A ground station and a source of positions, on one socket. They take their turns with the vehicle, so that the
/// flight doesn't depend on how fast the computer is.
struct Others {
    socket: UdpSocket,
    vehicle: SocketAddr,
    items: Vec<MISSION_ITEM_INT_DATA>,
    noise: ChaCha8Rng,
    /// How far the vehicle's clock is ahead of the source's, once `TIMESYNC` has said it.
    ahead: Option<u64>,
    /// The camera, if the source counts from its own start.
    camera: Option<Camera>,
    /// Its poses that are still being worked out, each with the time when it comes.
    coming: VecDeque<(Micros, ODOMETRY_DATA)>,
    has_planned: bool,
    texts: Vec<String>,
}

impl Others {
    fn send(&self, component_id: u8, message: &MavMessage) {
        let mut frame = MAVLinkV2MessageRaw::new();
        let header = MavHeader {
            system_id: 1,
            component_id,
            sequence: 0,
        };
        frame.serialize_message(header, message);
        self.socket.send_to(frame.raw_bytes(), self.vehicle).unwrap();
    }

    /// Hears and answers what the vehicle has said.
    fn answer(&mut self) {
        let mut frame = MAVLinkV2MessageRaw::new();
        while self.socket.recv(frame.as_mut_slice()).is_ok() {
            let message = MavMessage::parse(MavlinkVersion::V2, frame.message_id(), frame.payload()).unwrap();
            self.answer_to(&message);
        }
    }

    fn answer_to(&mut self, message: &MavMessage) {
        match message {
            MavMessage::STATUSTEXT(text) => self.texts.push(text.text.to_str().unwrap().to_owned()),
            MavMessage::TIMESYNC(answer) if answer.tc1 != 0 => {
                self.ahead = Some(u64::try_from(answer.tc1.saturating_sub(answer.ts1) / 1_000).unwrap());
            }
            MavMessage::GLOBAL_POSITION_INT(_) | MavMessage::LOCAL_POSITION_NED(_) if !self.has_planned => {
                self.has_planned = true;
                let count = MISSION_COUNT_DATA {
                    count: u16::try_from(self.items.len()).unwrap(),
                    target_system: 1,
                    target_component: 1,
                    ..MISSION_COUNT_DATA::default()
                };
                self.send(190, &MavMessage::MISSION_COUNT(count));
            }
            MavMessage::MISSION_REQUEST_INT(request) => {
                let item = self.items[usize::from(request.seq)].clone();
                self.send(190, &MavMessage::MISSION_ITEM_INT(item));
            }
            MavMessage::MISSION_ACK(answer) => {
                assert_eq!(
                    answer.mavtype,
                    MavMissionResult::MAV_MISSION_ACCEPTED,
                    "{:?}",
                    self.texts
                );
            }
            _ => {}
        }
    }

    fn arm(&self) {
        let arm = COMMAND_LONG_DATA {
            command: MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
            param1: 1.0,
            target_system: 1,
            target_component: 1,
            ..COMMAND_LONG_DATA::default()
        };
        self.send(190, &MavMessage::COMMAND_LONG(arm));
    }

    /// The source sees the vehicle at the time `now`. Its own clock is 5 s behind.
    fn see(&mut self, now: Micros, state: &BodyState, plane: &TangentPlane) {
        let own_time = now.0.saturating_sub(5_000_000);
        let question = TIMESYNC_DATA {
            ts1: i64::try_from(own_time.saturating_mul(1_000)).unwrap(),
            target_system: 1,
            target_component: 1,
            ..TIMESYNC_DATA::default()
        };
        self.send(SOURCE, &MavMessage::TIMESYNC(question));
        let Some(ahead) = self.ahead else { return };
        let to_plane = plane.axes().inverse();
        let place = *plane.to_local(&state.position).si();
        let attitude = to_plane.raw() * state.attitude.raw();
        let velocity = state.attitude.inverse().raw() * state.velocity.si();
        if let Some(camera) = &mut self.camera {
            let message = camera.see(own_time.saturating_add(ahead), now, &place, &attitude);
            if camera.drift.in_corridor == InCorridor::IsSilent && camera.drift.is_in_corridor(&place) {
                camera.drift.restart = Some(now);
                return;
            }
            let ready_at = Micros(now.0.saturating_add(camera.drift.late.0));
            self.coming.push_back((ready_at, message));
            while let Some((_, message)) = self.coming.pop_front_if(|(ready_at, _)| *ready_at <= now) {
                self.send(SOURCE, &MavMessage::ODOMETRY(message));
            }
            return;
        }
        let [x, y, z] = self.with_errors(place, POSITION_SIGMA);
        let [vx, vy, vz] = self.with_errors(velocity, VELOCITY_SIGMA);
        let message = ODOMETRY_DATA {
            time_usec: own_time.saturating_add(ahead),
            x,
            y,
            z,
            q: [attitude.w, attitude.i, attitude.j, attitude.k].map(AsPrimitive::as_),
            vx,
            vy,
            vz,
            pose_covariance: covariance(POSITION_SIGMA),
            velocity_covariance: covariance(VELOCITY_SIGMA),
            frame_id: MavFrame::MAV_FRAME_LOCAL_NED,
            child_frame_id: MavFrame::MAV_FRAME_BODY_FRD,
            ..ODOMETRY_DATA::default()
        };
        self.send(SOURCE, &MavMessage::ODOMETRY(message));
    }

    fn with_errors(&mut self, vector: Vector3<f64>, sigma: f64) -> [f32; 3] {
        let error = Vector3::from_fn(|_, _| -> f64 { StandardNormal.sample(&mut self.noise) });
        (vector + sigma * error).map(AsPrimitive::as_).into()
    }
}

/// Take-off, three places in the hall of the example, and back.
fn items_in_a_room() -> Vec<MISSION_ITEM_INT_DATA> {
    // North and east in 0.1 mm, as MAVLink has them.
    let ways = [
        (MavCmd::MAV_CMD_NAV_TAKEOFF, 20_000, 20_000),
        (MavCmd::MAV_CMD_NAV_WAYPOINT, 60_000, 20_000),
        (MavCmd::MAV_CMD_NAV_WAYPOINT, 60_000, 60_000),
        (MavCmd::MAV_CMD_NAV_WAYPOINT, 20_000, 60_000),
        (MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0),
    ];
    let mut all = items((0, 0));
    let template = all.swap_remove(0);
    let item = |(seq, (command, north, east)): (u16, (MavCmd, i32, i32))| MISSION_ITEM_INT_DATA {
        x: north,
        y: east,
        z: -1.5,
        seq,
        command,
        frame: MavFrame::MAV_FRAME_LOCAL_NED,
        ..template.clone()
    };
    (0..).zip(ways).map(item).collect()
}

/// What odometry does in a corridor. That begins 40 m north of the start, where the first leg and the way home go through it.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
enum InCorridor {
    /// It isn't misled.
    #[default]
    Goes,
    /// It misses this share of each step along the corridor, and doesn't notice.
    Misses(f64),
    /// It notices, says nothing, and begins anew behind it.
    IsSilent,
}

/// How visual or lidar odometry goes wrong.
#[derive(Clone, Copy, Debug, Default)]
struct Drift {
    /// By how much each step is too long, as a share of it.
    scale: f64,
    /// How far it turns away from the true heading on each metre, in radians.
    turn_per_m: f64,
    /// When it loses its track and begins anew.
    restart: Option<Micros>,
    /// How long it takes to work a pose out.
    late: Micros,
    /// Whether it doesn't know which way is down, and so counts along the axes that the sensor had at first.
    is_without_imu: bool,
    /// What it does in a corridor, along which everything looks the same.
    in_corridor: InCorridor,
    /// How long that is.
    corridor_m: f64,
}

impl Drift {
    fn is_in_corridor(&self, place: &Vector3<f64>) -> bool {
        (40.0..40.0 + self.corridor_m).contains(&place.x) && place.y.abs() < 3.0
    }
}

/// Visual odometry that counts from where it was started, with z up, from the pose of a lens. It states no errors.
///
/// The lens is 20 cm ahead of the vehicle's middle and 5 cm above it, and looks down by 30 degrees: see [`mounting`].
#[derive(Clone, Debug)]
struct Camera {
    drift: Drift,
    /// Where it was last, truly and as it believes. `None` at the start.
    last: Option<(Vector3<f64>, Vector3<f64>)>,
    /// How far it has turned away from north.
    turned: f64,
    /// The axes along which it counts, if that isn't up and level.
    first: Option<UnitQuaternion<f64>>,
    reset_counter: u8,
}

impl Camera {
    /// Which way its own x axis points at the start, from north.
    const HEADING: f64 = 1.9;

    const fn new(drift: Drift) -> Self {
        Self {
            drift,
            last: None,
            turned: Self::HEADING,
            first: None,
            reset_counter: 0,
        }
    }

    fn see(
        &mut self,
        time_usec: u64,
        now: Micros,
        vehicle: &Vector3<f64>,
        attitude: &UnitQuaternion<f64>,
    ) -> ODOMETRY_DATA {
        if self.drift.restart.is_some_and(|restart| now >= restart) {
            self.drift.restart = None;
            self.last = None;
            self.turned = -0.7;
            self.reset_counter = self.reset_counter.wrapping_add(1);
        }
        let place = vehicle + attitude * Vector3::new(0.2, 0.0, -0.05);
        let (before, believed) = self.last.unwrap_or_else(|| (place, Vector3::zeros()));
        let mut step = place - before;
        if let InCorridor::Misses(share) = self.drift.in_corridor
            && self.drift.is_in_corridor(&place)
        {
            step.x *= 1.0 - share;
        }
        self.turned += self.drift.turn_per_m * step.norm();
        let to_own = UnitQuaternion::from_euler_angles(0.0, 0.0, self.turned).inverse();
        let believed = believed + to_own * step * (1.0 + self.drift.scale);
        self.last = Some((place, believed));

        let up = UnitQuaternion::from_euler_angles(std::f64::consts::PI, 0.0, 0.0);
        let looks_down = UnitQuaternion::from_euler_angles(0.0, -30_f64.to_radians(), 0.0);
        // The lens has x to the right, y down and z ahead.
        let axes = UnitQuaternion::from_quaternion(Quaternion::new(0.5, 0.5, 0.5, 0.5));
        let mut turn = up * to_own * attitude * looks_down * axes;
        let mut place = up * believed;
        if self.drift.is_without_imu {
            let to_first = self.first.get_or_insert(turn).inverse();
            (turn, place) = (to_first * turn, to_first * place);
        }
        let [x, y, z] = place.map(AsPrimitive::as_).into();
        ODOMETRY_DATA {
            time_usec,
            x,
            y,
            z,
            q: [turn.w, turn.i, turn.j, turn.k].map(AsPrimitive::as_),
            vx: f32::NAN,
            vy: f32::NAN,
            vz: f32::NAN,
            pose_covariance: [f32::NAN; 21],
            velocity_covariance: [f32::NAN; 21],
            frame_id: MavFrame::MAV_FRAME_LOCAL_FLU,
            child_frame_id: MavFrame::MAV_FRAME_BODY_FRD,
            reset_counter: self.reset_counter,
            ..ODOMETRY_DATA::default()
        }
    }
}

/// What the config says of the [`Camera`].
fn of_the_camera(origin: OdometryConfig, drift: Drift) -> OdometryConfig {
    OdometryConfig {
        position_sigma_m: Some(0.05),
        attitude_sigma_deg: Some(1.0),
        // Nobody knows it better than this.
        drift_percent: if drift.scale == 0.0 { 0.0 } else { 1.0 },
        gravity_aligned: !drift.is_without_imu,
        // In a room, the vehicle knows it already.
        start: origin.latitude_deg.map(|_| OdometryStartConfig {
            north_m: 0.0,
            east_m: 0.0,
            up_m: 0.0,
            heading_deg: 0.0,
        }),
        sensor: OdometryMountingConfig {
            forward_m: 0.2,
            down_m: -0.05,
            x_axis: AxisDirection::Right,
            z_axis: AxisDirection::Ahead,
            pitch_deg: -30.0,
            ..OdometryMountingConfig::default()
        },
        ..origin
    }
}

/// The upper triangle of a covariance of six numbers: three with this standard deviation, and three small angles.
fn covariance(sigma: f64) -> [f32; 21] {
    let mut covariance = [0.0; 21];
    for place in [0, 6, 11] {
        covariance[place] = (sigma * sigma).as_();
    }
    for place in [15, 18, 20] {
        covariance[place] = 1e-6;
    }
    covariance
}

/// Take-off, two places, and back. They are north and east of the start, in 1e-7 degrees.
fn items(start: (i32, i32)) -> Vec<MISSION_ITEM_INT_DATA> {
    let ways = [
        (MavCmd::MAV_CMD_NAV_TAKEOFF, 0, 0),
        (MavCmd::MAV_CMD_NAV_WAYPOINT, 10_800, 0),
        (MavCmd::MAV_CMD_NAV_WAYPOINT, 10_800, 13_300),
        (MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0),
    ];
    let item = |(seq, (command, north, east)): (u16, (MavCmd, i32, i32))| MISSION_ITEM_INT_DATA {
        param1: 0.0,
        param2: 0.0,
        param3: 0.0,
        param4: f32::NAN,
        x: start.0.saturating_add(north),
        y: start.1.saturating_add(east),
        z: 30.0,
        seq,
        command,
        target_system: 1,
        target_component: 1,
        frame: MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT,
        current: 0,
        autocontinue: 1,
        mission_type: MavMissionType::MAV_MISSION_TYPE_MISSION,
    };
    (0..).zip(ways).map(item).collect()
}

/// How a flight went.
struct Flown {
    /// The largest error of the position while there was no GNSS, in metres.
    worst: f64,
    /// What the vehicle has told the ground station.
    texts: Vec<String>,
    end: Result<(), String>,
}

/// The positions from outside on a flight.
#[derive(Clone, Copy, Debug)]
enum Source {
    Nothing,
    /// It knows the place on the Earth.
    Placed,
    /// It counts from its own start.
    Camera(Drift),
}

/// Flies the mission without GNSS from the 60th second on.
fn fly_through_an_outage(name: &str, source: Source) -> Flown {
    let example = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/qgroundcontrol.toml");
    let mut config = FlightConfig::read(&example).unwrap();
    config.output.folder = scratch(name);
    if let crate::config::FlightSource::Simulator { gnss_outage, .. } = &mut config.source {
        *gnss_outage = Some(OutageConfig {
            begin_s: 60.0,
            duration_s: 3_000.0,
        });
    }
    fly(config, source)
}

/// The same flight of a vehicle that never had a receiver.
fn fly_without_a_receiver(name: &str, source: Source) -> Flown {
    let example = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/qgroundcontrol.toml");
    let mut config = FlightConfig::read(&example).unwrap();
    config.output.folder = scratch(name);
    let mut sensors = config.sensors_on_board();
    sensors.gnss = None;
    config.sensors = Some(sensors);
    fly(config, source)
}

fn fly(mut config: FlightConfig, source: Source) -> Flown {
    let start = crate::fly::world::simulator_source(&config.source).unwrap().start;
    let socket = UdpSocket::bind("127.0.0.1:0").unwrap();
    socket.set_nonblocking(true).unwrap();
    let listen = UdpSocket::bind("127.0.0.1:0").unwrap().local_addr().unwrap();
    let origin = OdometryConfig {
        latitude_deg: start.map(|start| start.latitude_deg),
        longitude_deg: start.map(|start| start.longitude_deg),
        height_m: start.map(|start| start.height_m),
        ..OdometryConfig::default()
    };
    let (camera, odometry) = match source {
        Source::Camera(drift) => (Some(Camera::new(drift)), of_the_camera(origin, drift)),
        Source::Nothing | Source::Placed => (None, origin),
    };
    let mavlink = MavlinkConfig {
        address: socket.local_addr().unwrap().to_string(),
        listen: listen.to_string(),
        speed: 1e6,
        odometry: Some(odometry),
        ..config.mavlink.clone().unwrap_or_default()
    };
    config.mavlink = Some(mavlink.clone());
    let setup = if let Some(frame) = &config.local_frame {
        crate::fly::room::setup(&config, frame)
    } else {
        let simulated = crate::fly::world::simulator_source(&config.source).unwrap();
        mission_setup(&config, &simulated, Sources::All)
    };
    let orders = Orders::GroundStation(&mavlink, VehicleKind::Multirotor);
    let mut flight = MissionFlight::<X500>::prepare(setup.unwrap(), orders).unwrap();
    let mut others = Others {
        socket,
        vehicle: listen,
        items: start.map_or_else(items_in_a_room, |start| {
            items(((start.latitude_deg * 1e7).as_(), (start.longitude_deg * 1e7).as_()))
        }),
        noise: ChaCha8Rng::seed_from_u64(7),
        ahead: None,
        camera,
        coming: VecDeque::new(),
        has_planned: false,
        texts: Vec::new(),
    };
    let plane = flight.plane;
    let mut flown = Flown {
        worst: 0.0,
        texts: Vec::new(),
        end: Err("It never landed.".to_owned()),
    };
    let mut was_armed = false;
    while flight.world.time() < Micros(400_000_000) {
        let status = match flight.step() {
            Ok(status) => status,
            Err(error) => {
                flown.end = Err(error.to_string());
                break;
            }
        };
        let now = flight.world.time();
        others.answer();
        if !matches!(source, Source::Nothing) && now.0.is_multiple_of(SOURCE_INTERVAL.0) {
            others.see(now, flight.world.state(), &plane);
        }
        match status {
            CommanderStatus::Disarmed(disarmed) if was_armed => {
                flown.end = how_it_ended(&disarmed).map_err(|error| error.to_string());
                break;
            }
            CommanderStatus::Disarmed(_) if now.0.is_multiple_of(1_000_000) => others.arm(),
            CommanderStatus::Disarmed(_) => {}
            CommanderStatus::Armed(_) => {
                if !was_armed {
                    flight.begin_log().unwrap();
                }
                was_armed = true;
                if now >= Micros(65_000_000) || start.is_none() {
                    let believed = flight.commander.estimator().unwrap().solution().position;
                    let error = (believed - flight.world.state().position).si().norm();
                    flown.worst = flown.worst.max(error);
                }
            }
        }
    }
    flown.texts = others.texts;
    flight.recorder.finish().unwrap();
    flown
}

#[test]
fn a_source_that_speaks_mavlink_carries_the_vehicle_home_without_gnss() {
    let flown = fly_through_an_outage("odometry", Source::Placed);
    assert_eq!(flown.end, Ok(()), "{:?}", flown.texts);
    let says = |words: &str| flown.texts.iter().any(|text| text.contains(words));
    assert!(says("197"), "{:?}", flown.texts);
    // GNSS is good to 1.5 m, and the source to 0.1 m.
    assert!(flown.worst < 0.5, "{} m, {:?}", flown.worst, flown.texts);
}

#[test]
fn without_that_source_the_vehicle_loses_its_place() {
    let flown = fly_through_an_outage("no_odometry", Source::Nothing);
    assert!(flown.worst > 5.0, "{} m, {:?}", flown.worst, flown.texts);
}

/// 0.6 % too long, and 0.5 degrees off after 100 m, which is about 1 % of a way like this one.
const TYPICAL: Drift = Drift {
    scale: 0.006,
    turn_per_m: 0.5 * std::f64::consts::PI / 180.0 / 100.0,
    restart: None,
    late: Micros(0),
    is_without_imu: false,
    in_corridor: InCorridor::Goes,
    corridor_m: 0.0,
};

/// Odometry of a lidar ten times a second, without an IMU: the scan takes 0.1 s, and matching it another 0.1 s.
const LIDAR: Drift = Drift {
    late: Micros(200_000),
    is_without_imu: true,
    ..TYPICAL
};

/// So whatever is off on the other flights comes from the drift.
#[test]
fn visual_odometry_without_drift_is_as_good_as_a_source_that_knows_the_place() {
    let flown = fly_without_a_receiver("camera_without_drift", Source::Camera(Drift::default()));
    assert_eq!(flown.end, Ok(()), "{:?}", flown.texts);
    assert!(flown.worst < 0.5, "{} m, {:?}", flown.worst, flown.texts);
}

#[test]
fn visual_odometry_from_a_camera_that_looks_down_carries_a_vehicle_without_a_receiver() {
    let flown = fly_without_a_receiver("camera", Source::Camera(TYPICAL));
    assert_eq!(flown.end, Ok(()), "{:?}", flown.texts);
    assert!(flown.worst < 5.0, "{} m, {:?}", flown.worst, flown.texts);
}

#[test]
fn visual_odometry_that_begins_anew_in_flight_does_no_harm() {
    let drift = Drift {
        restart: Some(Micros(90_000_000)),
        ..TYPICAL
    };
    let flown = fly_without_a_receiver("camera_restart", Source::Camera(drift));
    assert_eq!(flown.end, Ok(()), "{:?}", flown.texts);
    assert!(flown.worst < 5.0, "{} m, {:?}", flown.worst, flown.texts);
    let news = flown.texts.iter().filter(|text| text.contains("began anew")).count();
    assert_eq!(news, 1, "{:?}", flown.texts);
}

/// The poses are 0.2 s old when they come, have no velocities, and count from a sensor that looks down by 30 degrees.
#[test]
fn late_poses_of_a_lidar_that_knows_no_down_carry_a_vehicle_without_a_receiver() {
    let flown = fly_without_a_receiver("lidar", Source::Camera(LIDAR));
    assert_eq!(flown.end, Ok(()), "{:?}", flown.texts);
    assert!(flown.worst < 5.5, "{} m, {:?}", flown.worst, flown.texts);
}

/// Flies through a corridor of this length with the poses of a lidar.
fn fly_through_a_corridor(name: &str, corridor_m: f64, in_corridor: InCorridor) -> Flown {
    let drift = Drift {
        in_corridor,
        corridor_m,
        ..LIDAR
    };
    let flown = fly_without_a_receiver(name, Source::Camera(drift));
    assert_eq!(flown.end, Ok(()), "{:?}", flown.texts);
    flown
}

fn warnings_of_a_contradiction(flown: &Flown) -> usize {
    flown
        .texts
        .iter()
        .filter(|text| text.contains("as the IMU says"))
        .count()
}

/// The lidar misses 10 m, or 20 m, on the way there and again on the way home. Without the IMU's word, the vehicle would be off by that.
#[test]
fn a_lidar_that_misses_a_part_of_a_corridor_is_noticed_by_the_imu() {
    for (name, corridor_m, share, most) in [("corridor", 20.0, 0.5, 5.5), ("long_corridor", 40.0, 0.5, 6.5)] {
        let flown = fly_through_a_corridor(name, corridor_m, InCorridor::Misses(share));
        assert!(flown.worst < most, "{} m, {:?}", flown.worst, flown.texts);
        assert!(warnings_of_a_contradiction(&flown) >= 1, "{:?}", flown.texts);
    }
}

/// The IMU can hardly tell this from its own errors. The vehicle may be off by the 2 m that the lidar misses, beside the drift.
#[test]
fn a_lidar_that_misses_little_of_a_corridor_does_no_more_harm_than_that() {
    let flown = fly_through_a_corridor("corridor_with_a_little_missing", 20.0, InCorridor::Misses(0.1));
    assert!(flown.worst < 7.0, "{} m, {:?}", flown.worst, flown.texts);
}

#[test]
fn a_lidar_that_is_silent_in_a_corridor_and_then_begins_anew_does_no_harm() {
    let flown = fly_through_a_corridor("silent_in_corridor", 20.0, InCorridor::IsSilent);
    assert!(flown.worst < 5.5, "{} m, {:?}", flown.worst, flown.texts);
}

/// Nothing but the camera and the IMU, and the vehicle is told where it starts. The camera is lined up with that.
#[test]
fn visual_odometry_carries_a_vehicle_through_a_room() {
    let example = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/room.toml");
    let mut config = FlightConfig::read(&example).unwrap();
    config.output.folder = scratch("camera_in_a_room");
    if let crate::config::FlightSource::Simulator { surroundings, .. } = &mut config.source {
        *surroundings = Some(example.with_file_name("hall.toml"));
    }
    config.mission = None;
    let frame = config.local_frame.as_mut().unwrap();
    (frame.pose, frame.pose_outage, frame.is_assigned) = (None, None, true);
    let mut sensors = config.sensors_on_board();
    (sensors.range, sensors.baro) = (None, None);
    config.sensors = Some(sensors);
    let flown = fly(config, Source::Camera(TYPICAL));
    assert_eq!(flown.end, Ok(()), "{:?}", flown.texts);
    assert!(flown.worst < 0.3, "{} m, {:?}", flown.worst, flown.texts);
}
