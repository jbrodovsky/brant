//! The connection over which PX4 gets its measurements and says what the motors should do.

use std::io::{self, ErrorKind, Write};
use std::iter;
use std::net::{Ipv4Addr, TcpListener, TcpStream};
use std::thread;
use std::time::{Duration, Instant};

use mavlink::dialects::common::{
    DISTANCE_SENSOR_DATA, HIL_ACTUATOR_CONTROLS_DATA, HIL_GPS_DATA, HIL_SENSOR_DATA, HilSensorUpdatedFlags,
    MavDistanceSensor, MavMessage, MavModeFlag, MavSensorOrientation,
};
use num_traits::ToPrimitive;
use strapdown::uom::si::f64::AngularVelocity;
use strapdown::uom::si::magnetic_flux_density::gauss;
use strapdown::uom::si::{angle, angular_velocity, length, pressure, velocity};
use strapdown::{FixVelocity, Geodetic, GnssFix, ImuId, ImuIncrement, Micros, SensorEvent, SensorSample};

use super::PATIENCE;
use super::frames::{Frames, Writer};
use super::process::Process;
use super::settings::ROTOR_SPEEDS;
use crate::CompareError;

/// The port of the first PX4. Each further one has the next.
const PORT: u16 = 4560;
/// How long to wait for the motors while PX4 is still starting, and doesn't answer.
const WHILE_STARTING: Duration = Duration::from_millis(2);
/// How long to wait for the motors when the first IMU sends nothing. PX4 doesn't answer until it goes by another IMU, and
/// only each 20 ms of the simulation from then on. An answer takes less than a millisecond, and one that comes later than
/// this counts from the next sample on.
const WHILE_THE_FIRST_IMU_IS_SILENT: Duration = Duration::from_millis(10);
/// The satellites that the receiver says it sees. PX4 wants some before it flies.
const SATELLITES: u8 = 16;
/// The standard temperature, in degrees Celsius. PX4 wants one with the pressure.
const TEMPERATURE: f32 = 15.0;

/// Waits for PX4.
#[derive(Debug)]
pub(super) struct Listener(TcpListener);

/// PX4's side of the simulation.
#[derive(Debug)]
pub(super) struct SimulatorLink {
    stream: TcpStream,
    frames: Frames,
    writer: Writer,
    /// What came since the last sample of the IMUs, and goes with the next one.
    pending: HIL_SENSOR_DATA,
    /// The samples of the IMUs themselves, each with its number.
    imus: Vec<(ImuId, ImuIncrement)>,
    /// Whether the first IMU had nothing to send the last time.
    first_is_silent: bool,
    /// Whether PX4 has answered a sample yet. From then on, it answers each one.
    answers: bool,
    rotors: [AngularVelocity; 4],
}

impl SimulatorLink {
    /// Opens the port of this `instance` of PX4.
    pub(super) fn listen(instance: u8) -> io::Result<Listener> {
        let port = PORT.saturating_add(u16::from(instance));
        let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, port))?;
        listener.set_nonblocking(true)?;
        Ok(Listener(listener))
    }

    /// Sends what a sensor has measured, or keeps it for [`send_imus`](Self::send_imus), because PX4 takes its time from
    /// that.
    pub(super) fn send(&mut self, event: &SensorEvent) -> Result<(), CompareError> {
        let now = event.available_at;
        match &event.sample {
            SensorSample::Imu(increment) => self.imus.push((ImuId::FIRST, *increment)),
            SensorSample::SpareImu(spare) => self.imus.push((spare.imu, spare.increment)),
            SensorSample::Baro(sample) => {
                self.pending.abs_pressure = single(sample.pressure.get::<pressure::hectopascal>());
                self.pending.temperature = TEMPERATURE;
                // PX4 only takes the pressure together with the other two, although it doesn't use this altitude.
                self.pending.fields_updated |= HilSensorUpdatedFlags::HIL_SENSOR_UPDATED_ABS_PRESSURE
                    | HilSensorUpdatedFlags::HIL_SENSOR_UPDATED_PRESSURE_ALT
                    | HilSensorUpdatedFlags::HIL_SENSOR_UPDATED_TEMPERATURE;
            }
            SensorSample::Mag(sample) => {
                let field = sample.field.get::<gauss>().map(single);
                [self.pending.xmag, self.pending.ymag, self.pending.zmag] = field.into();
                self.pending.fields_updated |= HilSensorUpdatedFlags::HIL_SENSOR_UPDATED_XMAG
                    | HilSensorUpdatedFlags::HIL_SENSOR_UPDATED_YMAG
                    | HilSensorUpdatedFlags::HIL_SENSOR_UPDATED_ZMAG;
            }
            SensorSample::Gnss(fix) => {
                let message = MavMessage::HIL_GPS(gnss_message(event.measured_at, fix)?);
                self.write(&message)?;
            }
            SensorSample::Range(sample) => {
                let message = MavMessage::DISTANCE_SENSOR(DISTANCE_SENSOR_DATA {
                    time_boot_ms: whole(now.as_seconds() * 1e3),
                    min_distance: 10,
                    max_distance: 4_000,
                    current_distance: whole(sample.distance.get::<length::centimeter>()),
                    mavtype: MavDistanceSensor::MAV_DISTANCE_SENSOR_LASER,
                    orientation: MavSensorOrientation::MAV_SENSOR_ROTATION_PITCH_270,
                    covariance: whole(sample.sigma.get::<length::centimeter>().powi(2)),
                    signal_quality: 100,
                    ..DISTANCE_SENSOR_DATA::default()
                });
                self.write(&message)?;
            }
            _ => {}
        }
        Ok(())
    }

    /// Sends what the IMUs measured up to `now`, with whatever else has come.
    ///
    /// The message of the first IMU carries the rest, and comes first and always, also if that IMU has failed: PX4 waits for
    /// it. Those of the others come directly after it.
    pub(super) fn send_imus(&mut self, now: Micros) -> io::Result<()> {
        let mut first = std::mem::replace(&mut self.pending, nothing_new());
        first.time_usec = now.0;
        let mut spares = Vec::new();
        self.first_is_silent = !self.imus.iter().any(|(imu, _)| *imu == ImuId::FIRST);
        for (imu, increment) in self.imus.drain(..) {
            if imu == ImuId::FIRST {
                add_imu(&mut first, &increment);
            } else {
                let mut spare = HIL_SENSOR_DATA {
                    time_usec: now.0,
                    id: imu.0,
                    ..nothing_new()
                };
                add_imu(&mut spare, &increment);
                spares.push(spare);
            }
        }
        let bytes: Vec<u8> = iter::once(first)
            .chain(spares)
            .flat_map(|message| self.writer.write(&MavMessage::HIL_SENSOR(message)))
            .collect();
        self.stream.write_all(&bytes)
    }

    fn write(&mut self, message: &MavMessage) -> io::Result<()> {
        let bytes = self.writer.write(message);
        self.stream.write_all(&bytes)
    }

    /// What the rotors should do after the sample of the time `now`. While PX4 starts, that is nothing. If it lacks the
    /// first IMU and doesn't answer, they go on as they were.
    pub(super) fn rotors(&mut self, now: Micros, process: &mut Process) -> Result<[AngularVelocity; 4], CompareError> {
        let begin = Instant::now();
        loop {
            while let Some(message) = self.frames.next() {
                if let MavMessage::HIL_ACTUATOR_CONTROLS(controls) = message {
                    self.rotors = rotor_speeds(&controls);
                    self.answers = true;
                    if controls.time_usec >= now.0 {
                        return Ok(self.rotors);
                    }
                }
            }
            if !self.frames.read(&mut self.stream)? {
                let is_without_imu = self.first_is_silent && begin.elapsed() > WHILE_THE_FIRST_IMU_IS_SILENT;
                if !self.answers || (is_without_imu && !process.has_stopped()) {
                    return Ok(self.rotors);
                }
                if process.has_stopped() || begin.elapsed() > PATIENCE {
                    return Err(io::Error::new(ErrorKind::TimedOut, "PX4 doesn't answer any more").into());
                }
            }
        }
    }
}

impl Listener {
    /// Waits until PX4 connects.
    pub(super) fn accept(self, process: &mut Process) -> Result<SimulatorLink, CompareError> {
        let begin = Instant::now();
        loop {
            match self.0.accept() {
                Ok((stream, _)) => {
                    stream.set_nonblocking(false)?;
                    stream.set_nodelay(true)?;
                    stream.set_read_timeout(Some(WHILE_STARTING))?;
                    return Ok(SimulatorLink {
                        stream,
                        frames: Frames::default(),
                        writer: Writer::new(1, 200),
                        pending: nothing_new(),
                        imus: Vec::new(),
                        first_is_silent: false,
                        answers: false,
                        rotors: [AngularVelocity::default(); 4],
                    });
                }
                Err(error) if error.kind() != ErrorKind::WouldBlock => return Err(error.into()),
                Err(_) if process.has_stopped() => {
                    return Err(io::Error::other("PX4 has stopped before it connected").into());
                }
                Err(_) if begin.elapsed() > PATIENCE => {
                    return Err(io::Error::new(ErrorKind::TimedOut, "PX4 doesn't connect").into());
                }
                Err(_) => thread::sleep(WHILE_STARTING),
            }
        }
    }
}

/// Puts the mean rate and the mean specific force over the interval of `increment` into `message`.
fn add_imu(message: &mut HIL_SENSOR_DATA, increment: &ImuIncrement) {
    let interval = increment.interval.as_seconds();
    [message.xgyro, message.ygyro, message.zgyro] = (increment.angle.si() / interval).map(single).into();
    [message.xacc, message.yacc, message.zacc] = (increment.velocity.si() / interval).map(single).into();
    message.fields_updated |= HilSensorUpdatedFlags::HIL_SENSOR_UPDATED_XACC
        | HilSensorUpdatedFlags::HIL_SENSOR_UPDATED_YACC
        | HilSensorUpdatedFlags::HIL_SENSOR_UPDATED_ZACC
        | HilSensorUpdatedFlags::HIL_SENSOR_UPDATED_XGYRO
        | HilSensorUpdatedFlags::HIL_SENSOR_UPDATED_YGYRO
        | HilSensorUpdatedFlags::HIL_SENSOR_UPDATED_ZGYRO;
}

/// A message that says of no sensor that it has measured. The default of the flags isn't that.
fn nothing_new() -> HIL_SENSOR_DATA {
    HIL_SENSOR_DATA {
        fields_updated: HilSensorUpdatedFlags::empty(),
        ..HIL_SENSOR_DATA::default()
    }
}

/// PX4 says from 0 to 1 how fast each rotor should be. A vehicle that isn't armed has its rotors off.
fn rotor_speeds(message: &HIL_ACTUATOR_CONTROLS_DATA) -> [AngularVelocity; 4] {
    if !message.mode.contains(MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED) {
        return [AngularVelocity::default(); 4];
    }
    let [slowest, fastest] = ROTOR_SPEEDS;
    let [first, second, third, fourth, ..] = message.controls;
    [first, second, third, fourth].map(|control| {
        let speed = slowest + (fastest - slowest) * f64::from(control);
        AngularVelocity::new::<angular_velocity::radian_per_second>(speed)
    })
}

/// The fix as a receiver would give it to PX4. MAVLink calls the first two uncertainties a dilution of precision, and
/// PX4 reads them as standard deviations in centimetres.
fn gnss_message(measured_at: Micros, fix: &GnssFix) -> Result<HIL_GPS_DATA, CompareError> {
    let place = Geodetic::from_ecef(&fix.position)?;
    let [north, east, down] = fix.position_covariance.standard_deviations::<length::centimeter>();
    let velocity = match &fix.velocity {
        FixVelocity::Full { velocity, .. } => place.ned_to_ecef().inverse() * *velocity,
        _ => strapdown::Vec3::zeros(),
    };
    let velocity = velocity.get::<velocity::centimeter_per_second>();
    let course = velocity.y.atan2(velocity.x).to_degrees().rem_euclid(360.0);
    Ok(HIL_GPS_DATA {
        time_usec: measured_at.0,
        fix_type: 3,
        lat: whole(place.latitude().get::<angle::degree>() * 1e7),
        lon: whole(place.longitude().get::<angle::degree>() * 1e7),
        alt: whole(place.height().get::<length::millimeter>()),
        eph: whole(north.max(east)),
        epv: whole(down),
        vel: whole(velocity.xy().norm()),
        vn: whole(velocity.x),
        ve: whole(velocity.y),
        vd: whole(velocity.z),
        cog: whole(course * 100.0),
        satellites_visible: SATELLITES,
        ..HIL_GPS_DATA::default()
    })
}

/// The whole number closest to `number`, or 0 if the message has no room for it.
fn whole<T: num_traits::NumCast + Default>(number: f64) -> T {
    T::from(number.round()).unwrap_or_default()
}

fn single(number: f64) -> f32 {
    number.to_f32().unwrap_or(f32::NAN)
}
