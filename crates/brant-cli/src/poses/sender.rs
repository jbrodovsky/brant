//! Sends poses over MAVLink, with their times on the vehicle's clock.

use std::net::{Ipv4Addr, Ipv6Addr, SocketAddr, UdpSocket};
use std::thread;
use std::time::{Duration, Instant};

use brant::mavlink::mavlink::dialects::common::{MavEstimatorType, MavFrame, MavMessage, ODOMETRY_DATA, TIMESYNC_DATA};
use brant::mavlink::mavlink::{MAVLinkV2MessageRaw, MavHeader, MavlinkVersion, Message as _};
use num_traits::AsPrimitive;

use super::line::Pose;
use super::{PoseAxes, PoseTiming, PosesConfig, PosesError, PosesSummary};

/// How often the vehicle is asked for its clock, before and after its first answer.
const FIRST_QUESTIONS: Duration = Duration::from_millis(100);
const LATER_QUESTIONS: Duration = Duration::from_secs(1);
/// An answer counts for this long, even if a later one took longer on its way.
const LONGEST_USE: Duration = Duration::from_secs(10);
/// How long the vehicle has for its first answer, once the poses are there.
const LONGEST_WAIT: Duration = Duration::from_secs(5);
/// A time that is further back than this is that of a program which has begun anew, in seconds.
const RESTART: f64 = 1.0;
/// Two clocks don't run equally fast. How much later the next pose may be than the quickest one, in seconds for each second.
const CLOCK_DRIFT: f64 = 1e-3;

/// How far the vehicle's clock is ahead of ours.
#[derive(Clone, Copy, Debug)]
struct Ahead {
    seconds: f64,
    round_trip: Duration,
    found: Instant,
}

/// How the times of the poses lie on our clock.
#[derive(Clone, Copy, Debug)]
struct Stamps {
    last_s: f64,
    /// How far our clock is ahead of that of the poses.
    ahead_s: f64,
}

pub(super) struct Sender {
    socket: UdpSocket,
    config: PosesConfig,
    begun: Instant,
    asked: Option<Instant>,
    vehicle: Option<Ahead>,
    stamps: Option<Stamps>,
    reset_counter: u8,
    sequence: u8,
    pub(super) summary: PosesSummary,
}

impl Sender {
    pub(super) fn open(config: &PosesConfig) -> Result<Self, PosesError> {
        if let PoseTiming::Live { delay_s } = config.timing
            && !(delay_s.is_finite() && delay_s >= 0.0)
        {
            return Err(PosesError::Delay);
        }
        let own: SocketAddr = match config.vehicle {
            SocketAddr::V4(_) => (Ipv4Addr::UNSPECIFIED, 0).into(),
            SocketAddr::V6(_) => (Ipv6Addr::UNSPECIFIED, 0).into(),
        };
        let socket = UdpSocket::bind(own).map_err(PosesError::Socket)?;
        socket.set_nonblocking(true).map_err(PosesError::Socket)?;
        Ok(Self {
            socket,
            config: *config,
            begun: Instant::now(),
            asked: None,
            vehicle: None,
            stamps: None,
            reset_counter: 0,
            sequence: 0,
            summary: PosesSummary::default(),
        })
    }

    /// Asks the vehicle for its clock now and then, and hears what it says.
    pub(super) fn look_after_clock(&mut self) {
        let interval = if self.vehicle.is_some() {
            LATER_QUESTIONS
        } else {
            FIRST_QUESTIONS
        };
        if self.asked.is_none_or(|asked| asked.elapsed() >= interval) {
            self.asked = Some(Instant::now());
            let question = TIMESYNC_DATA {
                ts1: self.own_nanoseconds(),
                target_system: self.config.system_id,
                ..TIMESYNC_DATA::default()
            };
            self.say(&MavMessage::TIMESYNC(question));
        }
        let mut frame = MAVLinkV2MessageRaw::new();
        // Whatever can't be received is no answer, such as the note of the system that nobody listens there yet.
        while self.socket.recv(frame.as_mut_slice()).is_ok() {
            if frame.has_valid_crc::<MavMessage>()
                && let Ok(MavMessage::TIMESYNC(answer)) =
                    MavMessage::parse(MavlinkVersion::V2, frame.message_id(), frame.payload())
            {
                self.hear(&answer);
            }
        }
    }

    /// The quickest answer is the best: the vehicle's clock was between our question and now.
    fn hear(&mut self, answer: &TIMESYNC_DATA) {
        let Ok(round_trip) = u64::try_from(self.own_nanoseconds().saturating_sub(answer.ts1)) else {
            return;
        };
        // What the vehicle asks itself, or what has been on its way for too long.
        if answer.tc1 == 0 || round_trip > 1_000_000_000 {
            return;
        }
        let ahead: f64 = answer.tc1.saturating_sub(answer.ts1).as_();
        let half_way: f64 = round_trip.as_();
        let new = Ahead {
            seconds: (ahead - half_way / 2.0) * 1e-9,
            round_trip: Duration::from_nanos(round_trip),
            found: Instant::now(),
        };
        let is_better = |old: Ahead| new.round_trip <= old.round_trip || old.found.elapsed() > LONGEST_USE;
        if self.vehicle.is_none_or(is_better) {
            self.vehicle = Some(new);
        }
    }

    pub(super) const fn begin_anew(&mut self) {
        self.reset_counter = self.reset_counter.wrapping_add(1);
        self.summary.resets = self.summary.resets.saturating_add(1);
        self.stamps = None;
    }

    /// Sends one pose. It fails only if a recording finds no vehicle.
    pub(super) fn send(&mut self, pose: &Pose, tell: &mut impl FnMut(&str)) -> Result<(), PosesError> {
        if let Some(stamps) = self.stamps
            && pose.time_s <= stamps.last_s
        {
            if stamps.last_s - pose.time_s <= RESTART {
                self.leave_out();
                return Ok(());
            }
            tell("the times went back, so the program has begun anew");
            self.begin_anew();
        }
        if self.vehicle.is_none() && self.config.timing == PoseTiming::Recording {
            self.wait_for_vehicle()?;
        }
        let own_time_s = self.time_of(pose);
        let Some(vehicle) = self.vehicle else {
            self.leave_out();
            return Ok(());
        };
        let time_us: Option<u64> = num_traits::cast((own_time_s + vehicle.seconds) * 1e6);
        let Some(time_usec) = time_us else {
            self.leave_out();
            return Ok(());
        };
        self.say(&MavMessage::ODOMETRY(self.message(pose, time_usec)));
        self.summary.sent = self.summary.sent.saturating_add(1);
        Ok(())
    }

    pub(super) fn finish(self) -> Result<PosesSummary, PosesError> {
        self.check_vehicle()?;
        Ok(self.summary)
    }

    const fn leave_out(&mut self) {
        self.summary.left_out = self.summary.left_out.saturating_add(1);
    }

    /// A recording doesn't go on without the vehicle, or its beginning would be lost.
    fn wait_for_vehicle(&mut self) -> Result<(), PosesError> {
        let begun = Instant::now();
        while self.vehicle.is_none() && begun.elapsed() < LONGEST_WAIT {
            self.look_after_clock();
            thread::sleep(Duration::from_millis(5));
        }
        self.check_vehicle()
    }

    const fn check_vehicle(&self) -> Result<(), PosesError> {
        if self.vehicle.is_none() {
            return Err(PosesError::NoVehicle(self.config.vehicle));
        }
        Ok(())
    }

    /// When the pose was measured, on our clock. If it is from a recording, this waits until then.
    fn time_of(&mut self, pose: &Pose) -> f64 {
        let now = self.begun.elapsed().as_secs_f64();
        let ahead_s = match (self.config.timing, self.stamps) {
            (PoseTiming::Recording, Some(stamps)) => stamps.ahead_s,
            (PoseTiming::Recording, None) => now - pose.time_s,
            (PoseTiming::Live { .. }, stamps) => {
                // The pose that took the shortest says how the clocks lie. All others are only late.
                let this = now - pose.time_s;
                stamps.map_or(this, |stamps| {
                    let crept = CLOCK_DRIFT * (pose.time_s - stamps.last_s);
                    this.min(stamps.ahead_s + crept)
                })
            }
        };
        self.stamps = Some(Stamps {
            last_s: pose.time_s,
            ahead_s,
        });
        let time_s = pose.time_s + ahead_s;
        match self.config.timing {
            PoseTiming::Live { delay_s } => time_s - delay_s,
            PoseTiming::Recording => {
                self.wait_until(time_s);
                time_s
            }
        }
    }

    fn wait_until(&mut self, time_s: f64) {
        loop {
            self.look_after_clock();
            let left = time_s - self.begun.elapsed().as_secs_f64();
            if left <= 0.0 {
                return;
            }
            thread::sleep(Duration::from_secs_f64(left.min(0.02)));
        }
    }

    fn message(&self, pose: &Pose, time_usec: u64) -> ODOMETRY_DATA {
        let [x, y, z] = pose.position_m.map(AsPrimitive::as_);
        let [i, j, k, w] = pose.turn.map(AsPrimitive::as_);
        ODOMETRY_DATA {
            time_usec,
            x,
            y,
            z,
            q: [w, i, j, k],
            // Nothing is known of the velocity, nor of any error.
            vx: f32::NAN,
            vy: f32::NAN,
            vz: f32::NAN,
            pose_covariance: [f32::NAN; 21],
            velocity_covariance: [f32::NAN; 21],
            frame_id: match self.config.axes {
                PoseAxes::ZUp => MavFrame::MAV_FRAME_LOCAL_FLU,
                PoseAxes::ZDown => MavFrame::MAV_FRAME_LOCAL_FRD,
                PoseAxes::NorthEastDown => MavFrame::MAV_FRAME_LOCAL_NED,
            },
            child_frame_id: MavFrame::MAV_FRAME_BODY_FRD,
            reset_counter: self.reset_counter,
            estimator_type: MavEstimatorType::MAV_ESTIMATOR_TYPE_VISION,
            ..ODOMETRY_DATA::default()
        }
    }

    /// A lost packet is what the vehicle can bear.
    fn say(&mut self, message: &MavMessage) {
        let mut frame = MAVLinkV2MessageRaw::new();
        let header = MavHeader {
            system_id: u32::from(self.config.system_id),
            component_id: self.config.source,
            sequence: self.sequence,
        };
        self.sequence = self.sequence.wrapping_add(1);
        frame.serialize_message(header, message);
        drop(self.socket.send_to(frame.raw_bytes(), self.config.vehicle));
    }

    fn own_nanoseconds(&self) -> i64 {
        // Zero would make an answer of the question.
        i64::try_from(self.begun.elapsed().as_nanos())
            .unwrap_or(i64::MAX)
            .saturating_add(1)
    }
}
