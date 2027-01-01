//! What is known of the vehicle, all of it from its own messages, and how MAVLink says that.

use brant_msgs::message::{
    Armed, CommanderStatus, Disarmed, Failsafe, Mode, NotReady, OutsideStatus, Place, Solution, Status,
};
use mavlink::dialects::common::{
    ATTITUDE_DATA, AUTOPILOT_VERSION_DATA, CURRENT_MODE_DATA, ESTIMATOR_STATUS_DATA, EXTENDED_SYS_STATE_DATA,
    EstimatorStatusFlags, GLOBAL_POSITION_INT_DATA, HEARTBEAT_DATA, HOME_POSITION_DATA, LOCAL_POSITION_NED_DATA,
    MavAutopilot, MavLandedState, MavMessage, MavModeFlag, MavProtocolCapability, MavState, MavSysStatusSensor,
    MavType, MavVtolState, SYS_STATUS_DATA, VFR_HUD_DATA,
};
use num_traits::ToPrimitive as _;
use strapdown::Micros;

use crate::mavlink::mission::StartPlace;
use crate::mavlink::modes::{mode_of, number_of, standard_of};
use crate::mavlink::settings::{Origin, Settings, VehicleKind};

/// How old the last status of the vehicle can be. It sends ten a second.
const LONGEST_SILENCE: Micros = Micros(1_500_000);
/// The same for the place where a disarmed vehicle stands, when that has to be right.
const FRESH: Micros = Micros(500_000);
/// This version of MAVLink, as a heartbeat has it.
const MAVLINK_VERSION: u8 = 3;

/// `number` as an integer, or `None` if there is no such one.
pub(super) fn whole<Number: num_traits::NumCast>(number: f64) -> Option<Number> {
    num_traits::cast(libm::round(number))
}

/// `number` as an integer, or zero.
fn whole_or_zero<Number: num_traits::NumCast + Default>(number: f64) -> Number {
    whole(number).unwrap_or_default()
}

/// Seven digits are enough for whatever MAVLink has as an `f32`.
fn single(number: f64) -> f32 {
    strapdown::nalgebra::convert(number)
}

/// What the vehicle's clock says.
///
/// A message is a little old when it comes, never too new. So the clock is right by the message that took the shortest.
/// Two clocks don't run equally fast, so what an older message says counts a little less every second.
#[derive(Debug, Clone, Copy, Default)]
struct Clock {
    /// How far the vehicle's clock is ahead of ours, in microseconds, and when that was found.
    ahead: Option<(i64, Micros)>,
}

impl Clock {
    fn hear(&mut self, now: Micros, vehicle_time_us: u64) {
        /// One part in this many is how much faster than ours the clock of the vehicle can be. That is ten bad crystals.
        const DRIFT: u64 = 1_000;
        /// If the clock is further back than this, it has begun anew.
        const RESTART: i64 = 1_000_000;
        let ahead = signed(vehicle_time_us).saturating_sub(signed(now.0));
        let ahead = match self.ahead {
            Some((before, at)) => {
                let age = now.since(at).unwrap_or(Micros(0));
                let least = before.saturating_sub(signed(age.0.div_euclid(DRIFT)));
                let has_restarted = ahead < least.saturating_sub(RESTART);
                if has_restarted { ahead } else { ahead.max(least) }
            }
            None => ahead,
        };
        self.ahead = Some((ahead, now));
    }

    fn at(&self, now: Micros) -> Option<u64> {
        let (ahead, _) = self.ahead?;
        u64::try_from(signed(now.0).saturating_add(ahead)).ok()
    }
}

/// These clocks take 292,000 years to a time that has no sign bit free.
fn signed(time: u64) -> i64 {
    i64::try_from(time).unwrap_or(i64::MAX)
}

/// All that the vehicle has said.
#[derive(Debug, Clone, Copy, Default)]
pub(super) struct Vehicle {
    clock: Clock,
    /// The last status, and when it came.
    status: Option<(Status, Micros)>,
    pub(super) solution: Option<Solution>,
    pub(super) outside: Option<OutsideStatus>,
    /// Where the vehicle starts, or has started, and when it said so last.
    start: Option<(Place, Micros)>,
    /// Whether it has been armed since it was heard first.
    pub(super) has_been_armed: bool,
}

impl Vehicle {
    /// Takes in a status, and gives the one before.
    pub(super) fn hear_status(&mut self, now: Micros, status: &Status) -> Option<Status> {
        self.clock.hear(now, status.time_us);
        let before = self.status.replace((*status, now)).map(|(before, _)| before);
        self.has_been_armed |= is_armed(status);
        let has_landed = before.is_some_and(|before| is_armed(&before)) && !is_armed(status);
        if has_landed {
            // The next flight starts here, and not where this one did.
            self.start = None;
            self.solution = None;
            self.outside = None;
        }
        before
    }

    pub(super) fn hear_solution(&mut self, now: Micros, solution: &Solution) {
        self.solution = Some(*solution);
        if self.armed().is_none() && self.status.is_some() {
            self.start = Some((solution.place, now));
        }
    }

    /// Whether the vehicle is there.
    pub(super) fn is_heard(&self, now: Micros) -> bool {
        self.status
            .is_some_and(|(_, at)| now.since(at).is_none_or(|age| age < LONGEST_SILENCE))
    }

    /// What the vehicle's clock says now. `None` if the vehicle hasn't been heard.
    pub(super) fn clock(&self, now: Micros) -> Option<u64> {
        self.clock.at(now)
    }

    pub(super) fn armed(&self) -> Option<&Armed> {
        match self.status.as_ref()? {
            (
                Status {
                    commander: CommanderStatus::Armed(armed),
                    ..
                },
                _,
            ) => Some(armed),
            _ => None,
        }
    }

    fn disarmed(&self) -> Option<&Disarmed> {
        match self.status.as_ref()? {
            (
                Status {
                    commander: CommanderStatus::Disarmed(disarmed),
                    ..
                },
                _,
            ) => Some(disarmed),
            _ => None,
        }
    }

    /// What keeps the vehicle from being armed, by its last status.
    pub(super) fn not_ready(&self) -> Option<&NotReady> {
        self.disarmed()?.ready.as_ref().err()
    }

    pub(super) fn mode(&self) -> Option<Mode> {
        mode_of(&self.status.as_ref()?.0.commander)
    }

    /// Where the flight has started, or would start. `None` if that isn't known.
    pub(super) fn start(&self) -> Option<StartPlace> {
        self.start.map(|(start, _)| StartPlace::from(&start))
    }

    /// The same, if that is on the Earth.
    fn start_on_the_earth(&self) -> Option<Origin> {
        self.start.and_then(|(start, _)| on_the_earth(&start))
    }

    /// Whether the vehicle has said that it navigates in a local frame, nowhere on the Earth.
    pub(super) fn is_local(&self) -> bool {
        self.known_local().unwrap_or(false)
    }

    /// Whether the vehicle navigates in a local frame, once it has said where it is.
    pub(super) fn known_local(&self) -> Option<bool> {
        self.solution
            .map(|solution| matches!(solution.place, Place::Local { .. }))
    }

    /// Whether the start is that of just now. A vehicle that has been moved says for some seconds that it knows none.
    pub(super) fn has_fresh_start(&self, now: Micros) -> bool {
        self.start
            .is_some_and(|(_, at)| now.since(at).is_none_or(|age| age < FRESH))
    }
}

/// The `place`, if it is on the Earth.
fn on_the_earth(place: &Place) -> Option<Origin> {
    match *place {
        Place::Geodetic {
            latitude_deg,
            longitude_deg,
            height_m,
        } => Some(Origin {
            latitude_deg,
            longitude_deg,
            height_m: f64::from(height_m),
        }),
        Place::Local { .. } => None,
    }
}

/// Whether the vehicle of this `status` is armed.
pub(super) const fn is_armed(status: &Status) -> bool {
    matches!(status.commander, CommanderStatus::Armed(_))
}

// ---- What MAVLink says ----

impl Vehicle {
    pub(super) fn heartbeat(&self, settings: &Settings) -> MavMessage {
        let armed = self.armed();
        let mut base_mode = MavModeFlag::MAV_MODE_FLAG_CUSTOM_MODE_ENABLED;
        if armed.is_some() {
            base_mode |= MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED
                | MavModeFlag::MAV_MODE_FLAG_STABILIZE_ENABLED
                | MavModeFlag::MAV_MODE_FLAG_GUIDED_ENABLED
                | MavModeFlag::MAV_MODE_FLAG_AUTO_ENABLED;
        }
        let system_status = match armed.map(|armed| armed.failsafe) {
            None => MavState::MAV_STATE_STANDBY,
            Some(None) => MavState::MAV_STATE_ACTIVE,
            Some(Some(Failsafe::PartFails(_))) => MavState::MAV_STATE_EMERGENCY,
            Some(Some(_)) => MavState::MAV_STATE_CRITICAL,
        };
        MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            custom_mode: number_of(self.mode()),
            mavtype: match settings.vehicle {
                VehicleKind::Multirotor => MavType::MAV_TYPE_QUADROTOR,
                VehicleKind::FixedWing => MavType::MAV_TYPE_FIXED_WING,
                VehicleKind::Boat => MavType::MAV_TYPE_SURFACE_BOAT,
                VehicleKind::Rover => MavType::MAV_TYPE_GROUND_ROVER,
            },
            autopilot: MavAutopilot::MAV_AUTOPILOT_GENERIC,
            base_mode,
            system_status,
            mavlink_version: MAVLINK_VERSION,
        })
    }

    pub(super) fn current_mode(&self) -> MavMessage {
        let mode = self.mode();
        MavMessage::CURRENT_MODE(CURRENT_MODE_DATA {
            custom_mode: number_of(mode),
            // Zero says that the vehicle does what it was asked to.
            intended_custom_mode: 0,
            standard_mode: standard_of(mode),
        })
    }

    /// Whether the vehicle can be armed, and whether it trusts its navigation. It says nothing of its battery. The
    /// adapter has reasons of its own not to arm it, so it says here whether it `would_arm` one that is ready.
    pub(super) fn health(&self, would_arm: bool) -> MavMessage {
        let navigation = MavSysStatusSensor::MAV_SYS_STATUS_AHRS;
        let readiness = MavSysStatusSensor::MAV_SYS_STATUS_PREARM_CHECK;
        let (trusts_navigation, is_ready) = match (self.armed(), self.disarmed()) {
            (Some(armed), _) => (armed.doubts == brant_msgs::message::Doubts::default(), true),
            (_, Some(disarmed)) => (self.start.is_some(), would_arm && disarmed.ready.is_ok()),
            _ => (false, false),
        };
        let mut health = MavSysStatusSensor::empty();
        health.set(navigation, trusts_navigation);
        health.set(readiness, is_ready);
        MavMessage::SYS_STATUS(SYS_STATUS_DATA {
            onboard_control_sensors_present: navigation | readiness,
            onboard_control_sensors_enabled: navigation | readiness,
            onboard_control_sensors_health: health,
            // These three mean that it isn't known.
            voltage_battery: u16::MAX,
            current_battery: -1,
            battery_remaining: -1,
            ..SYS_STATUS_DATA::default()
        })
    }

    pub(super) fn whereabouts(&self) -> MavMessage {
        let landed_state = match self.armed() {
            None => MavLandedState::MAV_LANDED_STATE_ON_GROUND,
            Some(armed) if armed.is_on_the_ground => MavLandedState::MAV_LANDED_STATE_ON_GROUND,
            Some(armed) => match armed.stage.mode {
                Mode::TakeOff => MavLandedState::MAV_LANDED_STATE_TAKEOFF,
                Mode::Land | Mode::Descend => MavLandedState::MAV_LANDED_STATE_LANDING,
                Mode::Mission | Mode::Hold | Mode::Return => MavLandedState::MAV_LANDED_STATE_IN_AIR,
            },
        };
        MavMessage::EXTENDED_SYS_STATE(EXTENDED_SYS_STATE_DATA {
            vtol_state: MavVtolState::MAV_VTOL_STATE_UNDEFINED,
            landed_state,
        })
    }

    /// The place where the vehicle starts, if that is known.
    pub(super) fn home(&self, settings: &Settings) -> Option<MavMessage> {
        let start = self.start_on_the_earth()?;
        Some(MavMessage::HOME_POSITION(HOME_POSITION_DATA {
            latitude: whole(start.latitude_deg * 1e7)?,
            longitude: whole(start.longitude_deg * 1e7)?,
            altitude: whole((start.height_m - settings.geoid_height_m) * 1e3)?,
            q: [1.0, 0.0, 0.0, 0.0],
            time_usec: self.solution.map_or(0, |solution| solution.time_us),
            ..HOME_POSITION_DATA::default()
        }))
    }

    /// The position and the velocity, if the vehicle knows them and is on the Earth.
    pub(super) fn position(&self, settings: &Settings) -> Option<MavMessage> {
        let solution = self.solution.as_ref()?;
        let place = on_the_earth(&solution.place)?;
        let height = place.height_m;
        let start = self
            .start_on_the_earth()
            .map_or(settings.geoid_height_m, |start| start.height_m);
        let [north, east, down] = solution
            .velocity_ned_m_s
            .map(|speed| whole_or_zero(f64::from(speed) * 100.0));
        Some(MavMessage::GLOBAL_POSITION_INT(GLOBAL_POSITION_INT_DATA {
            time_boot_ms: milliseconds(solution.time_us),
            lat: whole(place.latitude_deg * 1e7)?,
            lon: whole(place.longitude_deg * 1e7)?,
            alt: whole((height - settings.geoid_height_m) * 1e3)?,
            relative_alt: whole((height - start) * 1e3)?,
            vx: north,
            vy: east,
            vz: down,
            hdg: whole_or_zero::<u16>(f64::from(heading_of(solution)) * 100.0) % 36_000,
        }))
    }

    /// The same for a vehicle that is nowhere on the Earth. It counts from the origin of its frame.
    pub(super) fn local_position(&self) -> Option<MavMessage> {
        let solution = self.solution.as_ref()?;
        let Place::Local {
            position_ned_m: [x, y, z],
        } = solution.place
        else {
            return None;
        };
        let [vx, vy, vz] = solution.velocity_ned_m_s;
        Some(MavMessage::LOCAL_POSITION_NED(LOCAL_POSITION_NED_DATA {
            time_boot_ms: milliseconds(solution.time_us),
            x,
            y,
            z,
            vx,
            vy,
            vz,
        }))
    }

    pub(super) fn attitude(&self) -> Option<MavMessage> {
        let solution = self.solution.as_ref()?;
        let heading = heading_of(solution);
        Some(MavMessage::ATTITUDE(ATTITUDE_DATA {
            time_boot_ms: milliseconds(solution.time_us),
            roll: solution.roll_deg.to_radians(),
            pitch: solution.pitch_deg.to_radians(),
            yaw: if heading > 180.0 { heading - 360.0 } else { heading }.to_radians(),
            // The vehicle doesn't say how fast it turns.
            rollspeed: f32::NAN,
            pitchspeed: f32::NAN,
            yawspeed: f32::NAN,
        }))
    }

    pub(super) fn instruments(&self, settings: &Settings) -> Option<MavMessage> {
        let solution = self.solution.as_ref()?;
        let [north, east, down] = solution.velocity_ned_m_s;
        // A place that is nowhere on the Earth isn't above the sea.
        let height = on_the_earth(&solution.place).map(|place| single(place.height_m - settings.geoid_height_m));
        Some(MavMessage::VFR_HUD(VFR_HUD_DATA {
            // The vehicle doesn't say these two.
            airspeed: f32::NAN,
            throttle: 0,
            groundspeed: libm::hypotf(north, east),
            alt: height.unwrap_or(f32::NAN),
            climb: -down,
            heading: whole_or_zero::<i16>(f64::from(heading_of(solution))) % 360,
        }))
    }

    /// How sure the vehicle is of its navigation.
    pub(super) fn certainty(&self) -> Option<MavMessage> {
        let solution = self.solution.as_ref()?;
        let doubts = self.armed().map_or_else(Default::default, |armed| armed.doubts);
        let is_trusted = |doubt: Option<_>| doubt.is_none();
        let mut flags = EstimatorStatusFlags::empty();
        flags.set(
            EstimatorStatusFlags::ESTIMATOR_ATTITUDE,
            is_trusted(doubts.tilt) && is_trusted(doubts.heading),
        );
        let velocity = EstimatorStatusFlags::ESTIMATOR_VELOCITY_HORIZ | EstimatorStatusFlags::ESTIMATOR_VELOCITY_VERT;
        flags.set(velocity, is_trusted(doubts.velocity));
        flags.set(
            EstimatorStatusFlags::ESTIMATOR_POS_HORIZ_REL,
            is_trusted(doubts.position),
        );
        let is_absolute = !self.is_local();
        flags.set(
            EstimatorStatusFlags::ESTIMATOR_POS_HORIZ_ABS,
            is_absolute && is_trusted(doubts.position),
        );
        flags.set(
            EstimatorStatusFlags::ESTIMATOR_POS_VERT_ABS,
            is_absolute && is_trusted(doubts.height),
        );
        let [north, east, down] = solution.position_sigma_ned_m;
        Some(MavMessage::ESTIMATOR_STATUS(ESTIMATOR_STATUS_DATA {
            time_usec: solution.time_us,
            // The vehicle says of each measurement whether it was used, but not how close that was.
            vel_ratio: f32::NAN,
            pos_horiz_ratio: f32::NAN,
            pos_vert_ratio: f32::NAN,
            mag_ratio: f32::NAN,
            hagl_ratio: f32::NAN,
            tas_ratio: f32::NAN,
            pos_horiz_accuracy: libm::hypotf(north, east),
            pos_vert_accuracy: down,
            flags,
        }))
    }
}

/// What the adapter can do, and its version.
pub(super) fn version() -> MavMessage {
    let part = |number: &str| number.parse::<u8>().unwrap_or(0);
    let flight_sw_version = u32::from_be_bytes([
        part(env!("CARGO_PKG_VERSION_MAJOR")),
        part(env!("CARGO_PKG_VERSION_MINOR")),
        part(env!("CARGO_PKG_VERSION_PATCH")),
        // A development version.
        0,
    ]);
    MavMessage::AUTOPILOT_VERSION(AUTOPILOT_VERSION_DATA {
        capabilities: MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_MISSION_INT
            | MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_COMMAND_INT
            | MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_MAVLINK2
            | MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_SET_POSITION_TARGET_LOCAL_NED,
        flight_sw_version,
        ..AUTOPILOT_VERSION_DATA::default()
    })
}

/// The heading, from 0 up to 360 degrees.
fn heading_of(solution: &Solution) -> f32 {
    let heading = libm::fmodf(solution.heading_deg, 360.0);
    if heading < 0.0 { heading + 360.0 } else { heading }
}

/// MAVLink counts milliseconds, and begins anew after 50 days.
fn milliseconds(time_us: u64) -> u32 {
    const ROUND: u64 = 1 << 32;
    time_us.div_euclid(1_000).rem_euclid(ROUND).to_u32().unwrap_or(0)
}
