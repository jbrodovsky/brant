//! Stands between the line to the vehicle and everybody who speaks MAVLink.

use brant_msgs::message::{
    Aid, CommanderStatus, Mode, NotReady, Obstacle, OutsideAid, OutsideStatus, OutsideTrouble, Refusal, Request,
    RequestAnswer, Solution, Status, Stick,
};
use brant_msgs::{FromVehicle, ToVehicle};
use mavlink::dialects::common::{
    MANUAL_CONTROL_DATA, MISSION_ACK_DATA, MISSION_COUNT_DATA, MISSION_CURRENT_DATA, MISSION_ITEM_INT_DATA,
    MISSION_ITEM_REACHED_DATA, MISSION_REQUEST_INT_DATA, MavCmd, MavMessage, MavMissionResult, MavMissionType,
    MavParamError, MavParamType, MavResult, MavSeverity, MissionState, ODOMETRY_DATA, PARAM_ERROR_DATA, PARAM_SET_DATA,
    PARAM_VALUE_DATA, SET_POSITION_TARGET_LOCAL_NED_DATA, TIMESYNC_DATA,
};
use mavlink::types::CharArray;
use mavlink::{Message as _, MessageData as _};
use strapdown::{Micros, TangentPlane};

use crate::mavlink::by_hand::{Hand, Moved, NoVelocity, wanted_velocity};
use crate::mavlink::commands::{Command, Decision, decide, result_of};
use crate::mavlink::hangar::{Hangar, Loading};
use crate::mavlink::mission::{Next, Refused, Transfer};
use crate::mavlink::modes::{listed, mode_of};
use crate::mavlink::news;
use crate::mavlink::odometry::{Fixes, KnownPose, LineUps, Turned, Useless, check, fixes};
use crate::mavlink::parameters::{Parameter, ParameterRefusal, ParameterWish, Parameters, ParametersError, SYSTEM_ID};
use crate::mavlink::reader::{Content, Heard, Peer};
use crate::mavlink::settings::{Settings, SettingsError};
use crate::mavlink::vehicle::{Vehicle, version};
use crate::mavlink::voice::{AUTOPILOT, Lately, Output, Voice};

/// The time from one heartbeat to the next, in both directions, and that between two reports of what changes slowly.
const HEARTBEAT_INTERVAL: Micros = Micros(1_000_000);
/// How long the vehicle has for its answer to a request.
const PATIENCE: Micros = Micros(1_000_000);

/// A request of a ground station that the vehicle hasn't answered yet.
#[derive(Debug, Clone, Copy)]
struct Asked {
    request: Request,
    command: MavCmd,
    by: Peer,
    at: Micros,
}

/// Lets everybody who speaks MAVLink watch one vehicle, plan for it and command it.
///
/// It has no part in the flight. All that it knows is what came over the line to the vehicle, and all that it can do is
/// what a [`ToVehicle`] asks for. The vehicle is free to refuse that. So it works the same with a simulated vehicle and
/// a real one, and none of it is on the microcontroller.
///
/// Every `now` is the time of any clock that never goes back. It has nothing to do with the vehicle's, which the adapter
/// learns from the vehicle's messages. The [crate](crate) has an example.
#[derive(Debug, Clone)]
pub struct Adapter {
    settings: Settings,
    /// Touches the Earth at the origin of the `ODOMETRY` messages.
    odometry_plane: Option<TangentPlane>,
    line_ups: LineUps,
    voice: Voice,
    lately: Lately,
    vehicle: Vehicle,
    hangar: Hangar,
    transfer: Option<Transfer>,
    asked: Option<Asked>,
    hand: Hand,
    parameters: Parameters,
    next_heartbeat: Micros,
    /// The last item that the vehicle has flown to, counted from 0, and whether it has flown since it got its mission.
    current_item: u16,
    has_flown: bool,
}

impl Adapter {
    /// One that hasn't heard of its vehicle yet.
    ///
    /// # Errors
    ///
    /// Returns a [`SettingsError`] if one of the `settings` can't be used.
    pub fn new(settings: Settings) -> Result<Self, SettingsError> {
        settings.check()?;
        let plane = settings.odometry.map(|odometry| odometry.origin.to_plane()).transpose();
        Ok(Self {
            settings,
            odometry_plane: plane.map_err(SettingsError::OdometryOrigin)?,
            line_ups: LineUps::default(),
            voice: Voice::new(settings.system_id),
            lately: Lately::default(),
            vehicle: Vehicle::default(),
            hangar: Hangar::new(settings.loiter_radius_m),
            transfer: None,
            asked: None,
            hand: Hand::default(),
            parameters: Parameters::none(),
            next_heartbeat: Micros(0),
            current_item: 0,
            has_flown: false,
        })
    }

    /// Takes the settings that a ground station can read, in the place of those before. They come after `MAV_SYS_ID` in
    /// its list, in this order.
    ///
    /// # Errors
    ///
    /// Returns a [`ParametersError`] if there are too many, or if MAVLink can't say one of them.
    pub fn set_parameters(&mut self, parameters: &[Parameter]) -> Result<(), ParametersError> {
        self.parameters = Parameters::new(parameters)?;
        Ok(())
    }

    /// The vehicle has taken what `wish` asked for, and the parameter is `value` now: the ground station hears that, and
    /// so does everybody who asks later. Nothing happens if there is no such parameter any more, or if `value` isn't
    /// finite.
    pub fn accept_parameter(&mut self, wish: &ParameterWish, value: f32, out: &mut impl FnMut(Output)) {
        if let Some((place, parameter)) = self.parameters.set(wish.name, value) {
            self.tell_parameter(place, parameter, out);
        }
    }

    /// The vehicle hasn't taken what `wish` asked for: the ground station hears that the value is out of range, or that
    /// it isn't allowed now.
    pub fn refuse_parameter(&mut self, wish: &ParameterWish, why: ParameterRefusal, out: &mut impl FnMut(Output)) {
        let error = match why {
            ParameterRefusal::Value => MavParamError::MAV_PARAM_ERROR_VALUE_OUT_OF_RANGE,
            ParameterRefusal::NotNow => MavParamError::MAV_PARAM_ERROR_PERMISSION_DENIED,
        };
        self.say_parameter_error(wish.from, -1, wish.name.into(), error, out);
    }

    /// Does what the time asks for: heartbeats, and asking again for what hasn't come. Call it ten times a second or
    /// more often.
    pub fn step(&mut self, now: Micros, out: &mut impl FnMut(Output)) {
        if now >= self.next_heartbeat {
            self.next_heartbeat = Micros(now.0.saturating_add(HEARTBEAT_INTERVAL.0));
            out(Output::Vehicle(ToVehicle::Heartbeat));
            if self.vehicle.is_heard(now) {
                self.report(now, out);
            }
        }
        if let Some(asked) = self.asked.filter(|asked| is_over(asked.at, now)) {
            self.asked = None;
            self.refuse(
                asked.command,
                MavResult::MAV_RESULT_FAILED,
                asked.by,
                &"the vehicle doesn't answer",
                out,
            );
        }
        if let Some(transfer) = &mut self.transfer {
            let (from, next) = (transfer.from, transfer.step(now));
            self.go_on(now, from, next, out);
        }
        if let Some(by) = self.hangar.step(now, out) {
            let reason = "the vehicle doesn't answer";
            self.refuse_mission(by, &Refused::whole(MavMissionResult::MAV_MISSION_ERROR, reason), out);
        }
    }

    /// Everything that a ground station needs to hear once a second.
    fn report(&mut self, now: Micros, out: &mut impl FnMut(Output)) {
        let messages = [
            Some(self.vehicle.heartbeat(&self.settings)),
            Some(self.health(now)),
            Some(self.vehicle.whereabouts()),
            Some(self.vehicle.current_mode()),
            Some(self.mission_state()),
            self.vehicle.home(&self.settings),
            self.vehicle.certainty(),
        ];
        for message in messages.iter().flatten() {
            self.voice.say(message, out);
        }
    }

    fn health(&self, now: Micros) -> MavMessage {
        self.vehicle.health(self.why_not_armed(now).is_none())
    }

    // ---- The vehicle ----

    /// Takes in what the vehicle has said.
    pub fn hear_vehicle(&mut self, now: Micros, message: &FromVehicle, out: &mut impl FnMut(Output)) {
        match message {
            FromVehicle::Status(status) => self.hear_status(now, &self.renumbered(status), out),
            FromVehicle::Solution(solution) => self.hear_solution(now, solution, out),
            FromVehicle::Outside(status) => {
                let before = self.vehicle.outside.replace(*status);
                for source in before.iter().flat_map(|before| agreeing_again(before, status)) {
                    self.line_ups.begin_anew(source);
                }
                news::tell_sources(&mut self.voice, &mut self.lately, now, before.as_ref(), status, out);
            }
            FromVehicle::RequestAnswer(answer) => self.hear_answer(answer, out),
            FromVehicle::MissionAnswer(answer) => match self.hangar.hear(now, answer, out) {
                Loading::Done(by) => {
                    self.current_item = 0;
                    self.has_flown = false;
                    self.answer_mission(by, MavMissionResult::MAV_MISSION_ACCEPTED, out);
                }
                Loading::Refused(by, refusal) => {
                    self.answer_mission(by, MavMissionResult::MAV_MISSION_ERROR, out);
                    self.tell_no_mission(&refusal, out);
                }
                Loading::Nothing => {}
            },
        }
    }

    /// The same status, with the numbers that the ground station gives the items of the mission.
    fn renumbered(&self, status: &Status) -> Status {
        let mut status = *status;
        match &mut status.commander {
            CommanderStatus::Armed(armed) => {
                armed.stage.item = self.hangar.number_of(armed.stage.item);
            }
            CommanderStatus::Disarmed(disarmed) => {
                if let Err(reasons) = &mut disarmed.ready {
                    self.renumber(reasons);
                }
            }
        }
        status
    }

    fn renumber(&self, reasons: &mut NotReady) {
        for reason in reasons.0.iter_mut().flatten() {
            match reason {
                Obstacle::CannotFly { stage, .. } => stage.item = self.hangar.number_of(stage.item),
                Obstacle::CrossesFence { item, .. }
                | Obstacle::BelowFloor { item }
                | Obstacle::AboveCeiling { item }
                | Obstacle::ReturnsAcrossFence { item, .. } => *item = self.hangar.number_of(*item),
                Obstacle::Alignment(_)
                | Obstacle::NoMission
                | Obstacle::FencesInOtherFrame
                | Obstacle::StartInOtherFrame
                | Obstacle::StartUnknown
                | Obstacle::HeadingTooUncertain { .. }
                | Obstacle::ReturnsAboveCeiling => {}
            }
        }
    }

    fn hear_status(&mut self, now: Micros, status: &Status, out: &mut impl FnMut(Output)) {
        let was_there = self.vehicle.is_heard(now);
        let before = self.vehicle.hear_status(now, status);
        news::tell_status(&mut self.voice, before.as_ref(), status, out);
        let mode = |status: &Status| mode_of(&status.commander);
        if !was_there || before.as_ref().map(mode) != Some(mode(status)) {
            self.voice.say(&self.vehicle.heartbeat(&self.settings), out);
            self.voice.say(&self.vehicle.current_mode(), out);
        }
        match &status.commander {
            CommanderStatus::Armed(armed) => {
                self.has_flown = true;
                if matches!(armed.stage.mode, Mode::TakeOff | Mode::Mission) {
                    self.come_to(u16::from(armed.stage.item.saturating_sub(1)), out);
                }
            }
            CommanderStatus::Disarmed(disarmed) => {
                news::tell_noisy_imu(&mut self.voice, &mut self.lately, now, disarmed, out);
                let has_no_mission = disarmed
                    .ready
                    .as_ref()
                    .is_err_and(|reasons| reasons.reasons().any(|reason| *reason == Obstacle::NoMission));
                if has_no_mission {
                    // The vehicle has been switched off and on again.
                    self.hangar.load_again(now, out);
                }
            }
        }
    }

    /// The vehicle flies to the item with this `sequence`.
    fn come_to(&mut self, sequence: u16, out: &mut impl FnMut(Output)) {
        if sequence == self.current_item {
            return;
        }
        if sequence > self.current_item {
            let reached = MISSION_ITEM_REACHED_DATA { seq: self.current_item };
            self.voice.say(&MavMessage::MISSION_ITEM_REACHED(reached), out);
        }
        self.current_item = sequence;
        self.voice.say(&self.mission_state(), out);
    }

    /// How far the mission is.
    fn mission_state(&self) -> MavMessage {
        let mission_state = match self.vehicle.mode() {
            _ if self.hangar.items().is_empty() => MissionState::MISSION_STATE_NO_MISSION,
            None if self.has_flown => MissionState::MISSION_STATE_COMPLETE,
            None => MissionState::MISSION_STATE_NOT_STARTED,
            Some(Mode::Hold) => MissionState::MISSION_STATE_PAUSED,
            Some(_) => MissionState::MISSION_STATE_ACTIVE,
        };
        MavMessage::MISSION_CURRENT(MISSION_CURRENT_DATA {
            seq: self.current_item,
            total: self.hangar.items().count(),
            mission_state,
            ..MISSION_CURRENT_DATA::default()
        })
    }

    fn hear_solution(&mut self, now: Micros, solution: &Solution, out: &mut impl FnMut(Output)) {
        self.vehicle.hear_solution(now, solution);
        if self.vehicle.armed().is_none()
            && let Some(start) = self.vehicle.start()
            && let Err(refused) = self.hangar.follow(now, start, out)
        {
            self.tell_no_mission(&refused, out);
        }
        let messages = [
            self.vehicle.position(&self.settings),
            self.vehicle.local_position(),
            self.vehicle.attitude(),
            self.vehicle.instruments(&self.settings),
        ];
        for message in messages.iter().flatten() {
            self.voice.say(message, out);
        }
    }

    fn hear_answer(&mut self, answer: &RequestAnswer, out: &mut impl FnMut(Output)) {
        let Some(asked) = self.asked.take_if(|asked| asked.request == answer.request) else {
            return;
        };
        let mut result = answer.result;
        if let Err(Refusal::NotReady(reasons)) = &mut result {
            self.renumber(reasons);
        }
        let mavlink_result = result_of(asked.request, &result);
        match result {
            Err(refusal) if mavlink_result != MavResult::MAV_RESULT_ACCEPTED => {
                self.refuse(asked.command, mavlink_result, asked.by, &refusal, out);
            }
            _ => self.answer(asked.command, mavlink_result, asked.by, out),
        }
    }

    // ---- The ground station ----

    /// Takes in what somebody has said who speaks MAVLink.
    pub fn hear_ground(&mut self, now: Micros, heard: &Heard, out: &mut impl FnMut(Output)) {
        let from = heard.from;
        // A link can bring back what was sent on it.
        if from.system == self.settings.system_id && from.component == AUTOPILOT {
            return;
        }
        match &heard.content {
            Content::Message(message) => {
                let system = message.target_system_id().unwrap_or(0);
                let component = message.target_component_id().unwrap_or(0);
                if self.is_for_us(Peer { system, component }) {
                    self.hear_message(now, from, message, out);
                }
            }
            Content::UnknownCommand { number, target } if self.is_for_us(*target) => {
                self.voice.answer(*number, MavResult::MAV_RESULT_UNSUPPORTED, from, out);
            }
            Content::UnknownItem { sequence, target, .. } if self.is_for_us(*target) => {
                self.transfer = self.transfer.filter(|transfer| transfer.from != from);
                let reason = "Brant doesn't know this command";
                let refused = Refused::item(*sequence, MavMissionResult::MAV_MISSION_UNSUPPORTED, reason);
                self.refuse_mission(from, &refused, out);
            }
            Content::UnknownCommand { .. } | Content::UnknownItem { .. } => {}
            Content::Unreadable { message } => {
                let words = format_args!("Message {message} has a number that means nothing");
                self.complain(now, *message, words, out);
            }
            Content::Version1 => {
                self.complain(
                    now,
                    u32::MAX,
                    format_args!("Brant speaks MAVLink 2, and hears MAVLink 1"),
                    out,
                );
            }
        }
    }

    /// Whether something with this target is meant for the vehicle. Zero is everybody.
    const fn is_for_us(&self, target: Peer) -> bool {
        (target.system == 0 || target.system == self.voice.system())
            && (target.component == 0 || target.component == AUTOPILOT)
    }

    fn hear_message(&mut self, now: Micros, from: Peer, message: &MavMessage, out: &mut impl FnMut(Output)) {
        match message {
            MavMessage::COMMAND_LONG(command) => self.hear_command(now, from, &command.into(), out),
            MavMessage::COMMAND_INT(command) => self.hear_command(now, from, &command.into(), out),
            MavMessage::MISSION_COUNT(count) => self.begin_transfer(now, from, count, out),
            MavMessage::MISSION_ITEM_INT(item) => self.hear_item(now, from, item, out),
            MavMessage::MISSION_REQUEST_LIST(request) => self.send_count(from, request.mission_type, out),
            MavMessage::MISSION_REQUEST_INT(request) => self.send_item(from, request.seq, request.mission_type, out),
            MavMessage::MISSION_CLEAR_ALL(request) => self.clear(from, request.mission_type, out),
            MavMessage::PARAM_REQUEST_READ(wish) => self.read_parameter(from, wish.param_index, wish.param_id, out),
            MavMessage::PARAM_REQUEST_LIST(_) => self.tell_parameters(out),
            MavMessage::PARAM_SET(wish) => self.set_parameter(now, from, wish, out),
            MavMessage::TIMESYNC(question) => self.tell_time(now, from, question, out),
            MavMessage::ODOMETRY(odometry) => self.hear_odometry(now, from, odometry, out),
            MavMessage::MANUAL_CONTROL(control) => {
                // The other messages have their target in a field that is known by its name.
                if control.target == 0 || control.target == self.settings.system_id {
                    self.hear_sticks(now, control, out);
                }
            }
            MavMessage::SET_POSITION_TARGET_LOCAL_NED(target) => self.hear_velocity(now, target, out),
            other if WISHES.contains(&other.message_name()) => {
                let words = format_args!("Brant doesn't take {}", other.message_name());
                self.complain(now, other.message_id(), words, out);
            }
            _ => {}
        }
    }

    /// Says something about a message that can come many times a second. It isn't repeated for a while.
    fn complain(&mut self, now: Micros, number: u32, words: core::fmt::Arguments<'_>, out: &mut impl FnMut(Output)) {
        if self.lately.is_news(number, now) {
            self.voice.tell(MavSeverity::MAV_SEVERITY_WARNING, words, out);
        }
    }

    // ---- Commands ----

    fn hear_command(&mut self, now: Micros, from: Peer, command: &Command, out: &mut impl FnMut(Output)) {
        let decision = decide(command, self.vehicle.mode());
        self.do_as(now, from, command.kind, decision, out);
    }

    fn do_as(&mut self, now: Micros, from: Peer, command: MavCmd, decision: Decision, out: &mut impl FnMut(Output)) {
        match decision {
            Decision::NotSupported => self.answer(command, MavResult::MAV_RESULT_UNSUPPORTED, from, out),
            Decision::Refuse(result, reason) => self.refuse(command, result, from, &reason, out),
            Decision::Accept => self.answer(command, MavResult::MAV_RESULT_ACCEPTED, from, out),
            Decision::Show(message, index) => {
                let result = self.show(now, message, index, out);
                self.answer(command, result, from, out);
            }
            Decision::Ask(request) => {
                let asked = Asked {
                    request,
                    command,
                    by: from,
                    at: now,
                };
                self.ask(now, asked, out);
            }
        }
    }

    /// Asks the vehicle. Its answer comes later.
    fn ask(&mut self, now: Micros, asked: Asked, out: &mut impl FnMut(Output)) {
        let is_repeated =
            |before: &Asked| (before.command, before.by, before.request) == (asked.command, asked.by, asked.request);
        if self.asked.as_ref().is_some_and(is_repeated) {
            return;
        }
        if let Some(reason) = self.why_not_now(now, asked.request) {
            let result = MavResult::MAV_RESULT_TEMPORARILY_REJECTED;
            return self.refuse(asked.command, result, asked.by, &reason, out);
        }
        if let Some(reasons) = self.vehicle.not_ready().filter(|_| asked.request == Request::Arm) {
            let refusal = Refusal::NotReady(*reasons);
            let result = MavResult::MAV_RESULT_TEMPORARILY_REJECTED;
            return self.refuse(asked.command, result, asked.by, &refusal, out);
        }
        self.asked = Some(asked);
        out(Output::Vehicle(ToVehicle::Request(asked.request)));
    }

    /// What keeps the adapter from asking the vehicle for this.
    fn why_not_now(&self, now: Micros, request: Request) -> Option<&'static str> {
        if !self.vehicle.is_heard(now) {
            return Some("the vehicle isn't heard");
        }
        if self.asked.is_some() {
            return Some("the vehicle hasn't answered the command before");
        }
        if request != Request::Arm || self.vehicle.armed().is_some() {
            return None;
        }
        self.why_not_armed(now)
    }

    /// What keeps the adapter from arming a vehicle that is ready itself. It would fly what it has, so that has to be
    /// what the ground station shows.
    fn why_not_armed(&self, now: Micros) -> Option<&'static str> {
        if self.transfer.is_some() {
            return Some("another mission is just coming");
        }
        if let Some(reason) = self.hangar.why_not_ready() {
            return Some(reason);
        }
        (!self.vehicle.has_fresh_start(now)).then_some("the vehicle doesn't know yet where it is")
    }

    fn answer(&mut self, command: MavCmd, result: MavResult, to: Peer, out: &mut impl FnMut(Output)) {
        // All of them fit: MAVLink sends them as this.
        let command = u16::try_from(command as u32).unwrap_or(u16::MAX);
        self.voice.answer(command, result, to, out);
    }

    fn refuse(
        &mut self,
        command: MavCmd,
        result: MavResult,
        to: Peer,
        reason: &dyn core::fmt::Display,
        out: &mut impl FnMut(Output),
    ) {
        self.answer(command, result, to, out);
        let words = format_args!("Refused: {reason}");
        self.voice.tell(MavSeverity::MAV_SEVERITY_WARNING, words, out);
    }

    /// Sends the message with this number.
    fn show(&mut self, now: Micros, number: u32, index: u8, out: &mut impl FnMut(Output)) -> MavResult {
        use mavlink::dialects::common as is;
        let settings = &self.settings;
        let is_local = self.vehicle.is_local();
        let message = match number {
            is::AVAILABLE_MODES_DATA::ID => {
                let mut result = MavResult::MAV_RESULT_DENIED;
                for mode in listed(index) {
                    self.voice.say(&mode, out);
                    result = MavResult::MAV_RESULT_ACCEPTED;
                }
                return result;
            }
            is::AUTOPILOT_VERSION_DATA::ID => Some(version()),
            is::HEARTBEAT_DATA::ID => Some(self.vehicle.heartbeat(settings)),
            is::SYS_STATUS_DATA::ID => Some(self.health(now)),
            is::EXTENDED_SYS_STATE_DATA::ID => Some(self.vehicle.whereabouts()),
            is::CURRENT_MODE_DATA::ID => Some(self.vehicle.current_mode()),
            is::MISSION_CURRENT_DATA::ID => Some(self.mission_state()),
            is::LOCAL_POSITION_NED_DATA::ID if is_local => self.vehicle.local_position(),
            // It will never have these.
            is::HOME_POSITION_DATA::ID | is::GLOBAL_POSITION_INT_DATA::ID if is_local => {
                return MavResult::MAV_RESULT_UNSUPPORTED;
            }
            is::HOME_POSITION_DATA::ID => self.vehicle.home(settings),
            is::ESTIMATOR_STATUS_DATA::ID => self.vehicle.certainty(),
            is::GLOBAL_POSITION_INT_DATA::ID => self.vehicle.position(settings),
            is::ATTITUDE_DATA::ID => self.vehicle.attitude(),
            is::VFR_HUD_DATA::ID => self.vehicle.instruments(settings),
            _ => return MavResult::MAV_RESULT_UNSUPPORTED,
        };
        let Some(message) = message else {
            // The vehicle hasn't said it yet.
            return MavResult::MAV_RESULT_TEMPORARILY_REJECTED;
        };
        self.voice.say(&message, out);
        MavResult::MAV_RESULT_ACCEPTED
    }

    // ---- Parameters ----

    /// Says every parameter: the system id first, and then those that the adapter was given.
    fn tell_parameters(&mut self, out: &mut impl FnMut(Output)) {
        self.tell_system_id(out);
        let parameters = self.parameters;
        for (place, parameter) in parameters.all() {
            self.tell_parameter(place, parameter, out);
        }
    }

    fn tell_system_id(&mut self, out: &mut impl FnMut(Output)) {
        let value = f32::from(self.voice.system());
        self.say_parameter(0, SYSTEM_ID, value, out);
    }

    fn tell_parameter(&mut self, place: usize, parameter: Parameter, out: &mut impl FnMut(Output)) {
        self.say_parameter(place.saturating_add(1), parameter.name, parameter.value, out);
    }

    /// Says a parameter with this index, at which the system id has 0.
    fn say_parameter(&mut self, index: usize, name: &str, param_value: f32, out: &mut impl FnMut(Output)) {
        let count = self.parameters.count().saturating_add(1);
        let value = PARAM_VALUE_DATA {
            param_value,
            param_count: u16::try_from(count).unwrap_or(u16::MAX),
            param_index: u16::try_from(index).unwrap_or(u16::MAX),
            param_id: name.into(),
            param_type: MavParamType::MAV_PARAM_TYPE_REAL32,
        };
        self.voice.say(&MavMessage::PARAM_VALUE(value), out);
    }

    /// Somebody wants to know a parameter by its index, or by its name if the index is negative.
    fn read_parameter(&mut self, from: Peer, index: i16, name: CharArray<16>, out: &mut impl FnMut(Output)) {
        let found = match usize::try_from(index) {
            Ok(0) => return self.tell_system_id(out),
            Ok(index) => {
                let place = index.saturating_sub(1);
                self.parameters.at(place).map(|parameter| (place, parameter))
            }
            Err(_) if name.to_str() == Ok(SYSTEM_ID) => return self.tell_system_id(out),
            Err(_) => name.to_str().ok().and_then(|name| self.parameters.named(name)),
        };
        match found {
            Some((place, parameter)) => self.tell_parameter(place, parameter, out),
            None => self.say_parameter_error(from, index, name, MavParamError::MAV_PARAM_ERROR_DOES_NOT_EXIST, out),
        }
    }

    /// Somebody wants a parameter to have another value. Whoever has the vehicle is asked, if it can be at all.
    fn set_parameter(&mut self, now: Micros, from: Peer, message: &PARAM_SET_DATA, out: &mut impl FnMut(Output)) {
        let (name, value) = (message.param_id, message.param_value);
        let found = name.to_str().ok().and_then(|name| self.parameters.named(name));
        let error = match found {
            None if name.to_str() == Ok(SYSTEM_ID) => MavParamError::MAV_PARAM_ERROR_READ_ONLY,
            None => MavParamError::MAV_PARAM_ERROR_DOES_NOT_EXIST,
            Some((_, parameter)) if !parameter.can_be_set => MavParamError::MAV_PARAM_ERROR_READ_ONLY,
            Some(_) if !value.is_finite() => MavParamError::MAV_PARAM_ERROR_VALUE_OUT_OF_RANGE,
            // A law that changes under a vehicle that flies by it is another thing to get right.
            // One that isn't heard may fly.
            Some(_) if self.vehicle.armed().is_some() || !self.vehicle.is_heard(now) => {
                MavParamError::MAV_PARAM_ERROR_PERMISSION_DENIED
            }
            Some((_, parameter)) => {
                let name = parameter.name;
                return out(Output::Parameter(ParameterWish { name, value, from }));
            }
        };
        self.say_parameter_error(from, -1, name, error, out);
    }

    fn say_parameter_error(
        &mut self,
        from: Peer,
        param_index: i16,
        param_id: CharArray<16>,
        error: MavParamError,
        out: &mut impl FnMut(Output),
    ) {
        let answer = PARAM_ERROR_DATA {
            param_index,
            target_system: from.system,
            target_component: from.component,
            param_id,
            error,
        };
        self.voice.say(&MavMessage::PARAM_ERROR(answer), out);
    }

    // ---- Missions ----

    fn begin_transfer(&mut self, now: Micros, from: Peer, message: &MISSION_COUNT_DATA, out: &mut impl FnMut(Output)) {
        if message.mission_type != MavMissionType::MAV_MISSION_TYPE_MISSION {
            return self.answer_no_such_type(from, message.mission_type, out);
        }
        if message.count == 0 {
            return self.clear(from, message.mission_type, out);
        }
        if let Some(refused) = self.why_no_mission_now(now, from) {
            return self.refuse_mission(from, &refused, out);
        }
        self.transfer = Transfer::new(from, message.count, now);
        if self.transfer.is_none() {
            let refused = Refused::whole(MavMissionResult::MAV_MISSION_NO_SPACE, "Brant takes 32 items at most");
            return self.refuse_mission(from, &refused, out);
        }
        self.ask_for_item(from, 0, out);
    }

    fn why_no_mission_now(&self, now: Micros, from: Peer) -> Option<Refused> {
        let refused = |reason| Some(Refused::whole(MavMissionResult::MAV_MISSION_DENIED, reason));
        if !self.vehicle.is_heard(now) {
            return refused("the vehicle isn't heard");
        }
        if self.vehicle.armed().is_some() {
            return refused("it is armed, and takes a mission only when it is disarmed");
        }
        if !self.vehicle.has_fresh_start(now) {
            return refused("the vehicle doesn't know yet where it is, and measures its mission from there");
        }
        let is_busy = self.transfer.is_some_and(|transfer| transfer.from != from);
        if is_busy || self.hangar.is_loading_for_somebody() {
            return refused("another mission is just coming");
        }
        None
    }

    fn hear_item(&mut self, now: Micros, from: Peer, item: &MISSION_ITEM_INT_DATA, out: &mut impl FnMut(Output)) {
        if item.mission_type != MavMissionType::MAV_MISSION_TYPE_MISSION {
            return self.answer_no_such_type(from, item.mission_type, out);
        }
        if let Some(transfer) = self.transfer.as_mut().filter(|transfer| transfer.from == from) {
            let next = transfer.hear(now, item);
            self.go_on(now, from, next, out);
        }
    }

    /// Does the `next` step of a transfer.
    fn go_on(&mut self, now: Micros, from: Peer, next: Next, out: &mut impl FnMut(Output)) {
        match next {
            Next::Nothing => {}
            Next::Ask(sequence) => self.ask_for_item(from, sequence, out),
            Next::GivenUp => {
                self.transfer = None;
                let reason = "the items didn't come";
                let result = MavMissionResult::MAV_MISSION_OPERATION_CANCELLED;
                self.refuse_mission(from, &Refused::whole(result, reason), out);
            }
            Next::Complete => {
                let transfer = self.transfer.take();
                let refused = match (self.why_no_mission_now(now, from), self.vehicle.start(), transfer) {
                    (None, Some(start), Some(transfer)) => {
                        self.hangar.load(now, from, &transfer.items, start, out).err()
                    }
                    (refused, ..) => refused,
                };
                if let Some(refused) = refused {
                    self.refuse_mission(from, &refused, out);
                }
            }
        }
    }

    fn ask_for_item(&mut self, from: Peer, seq: u16, out: &mut impl FnMut(Output)) {
        let request = MISSION_REQUEST_INT_DATA {
            seq,
            target_system: from.system,
            target_component: from.component,
            mission_type: MavMissionType::MAV_MISSION_TYPE_MISSION,
        };
        self.voice.say(&MavMessage::MISSION_REQUEST_INT(request), out);
    }

    fn answer_mission(&mut self, to: Peer, result: MavMissionResult, out: &mut impl FnMut(Output)) {
        self.acknowledge(to, result, MavMissionType::MAV_MISSION_TYPE_MISSION, out);
    }

    fn acknowledge(
        &mut self,
        to: Peer,
        result: MavMissionResult,
        mission_type: MavMissionType,
        out: &mut impl FnMut(Output),
    ) {
        let answer = MISSION_ACK_DATA {
            target_system: to.system,
            target_component: to.component,
            mavtype: result,
            mission_type,
            opaque_id: 0,
        };
        self.voice.say(&MavMessage::MISSION_ACK(answer), out);
    }

    fn refuse_mission(&mut self, to: Peer, refused: &Refused, out: &mut impl FnMut(Output)) {
        self.answer_mission(to, refused.result, out);
        self.tell_no_mission(refused, out);
    }

    fn tell_no_mission(&mut self, reason: &dyn core::fmt::Display, out: &mut impl FnMut(Output)) {
        let words = format_args!("Mission refused: {reason}");
        self.voice.tell(MavSeverity::MAV_SEVERITY_WARNING, words, out);
    }

    /// Fences and rally points aren't supported, and their protocol has an answer for that.
    fn answer_no_such_type(&mut self, to: Peer, mission_type: MavMissionType, out: &mut impl FnMut(Output)) {
        self.acknowledge(to, MavMissionResult::MAV_MISSION_UNSUPPORTED, mission_type, out);
    }

    fn send_count(&mut self, to: Peer, mission_type: MavMissionType, out: &mut impl FnMut(Output)) {
        if mission_type != MavMissionType::MAV_MISSION_TYPE_MISSION {
            return self.answer_no_such_type(to, mission_type, out);
        }
        let count = MISSION_COUNT_DATA {
            count: self.hangar.items().count(),
            target_system: to.system,
            target_component: to.component,
            mission_type,
            opaque_id: 0,
        };
        self.voice.say(&MavMessage::MISSION_COUNT(count), out);
    }

    fn send_item(&mut self, to: Peer, sequence: u16, mission_type: MavMissionType, out: &mut impl FnMut(Output)) {
        if mission_type != MavMissionType::MAV_MISSION_TYPE_MISSION {
            return self.answer_no_such_type(to, mission_type, out);
        }
        match self.hangar.items().get(sequence).copied() {
            Some(item) => {
                let item = item.to_message(sequence, to);
                self.voice.say(&MavMessage::MISSION_ITEM_INT(item), out);
            }
            None => self.answer_mission(to, MavMissionResult::MAV_MISSION_INVALID_SEQUENCE, out),
        }
    }

    /// Forgets the mission. The vehicle keeps its own, but the adapter doesn't arm it for one that nobody sees.
    fn clear(&mut self, from: Peer, mission_type: MavMissionType, out: &mut impl FnMut(Output)) {
        let is_ours = matches!(
            mission_type,
            MavMissionType::MAV_MISSION_TYPE_MISSION | MavMissionType::MAV_MISSION_TYPE_ALL
        );
        if !is_ours {
            return self.answer_no_such_type(from, mission_type, out);
        }
        if self.vehicle.armed().is_some() {
            let refused = Refused::whole(
                MavMissionResult::MAV_MISSION_DENIED,
                "it is armed, and flies its mission",
            );
            self.acknowledge(from, refused.result, mission_type, out);
            return self.tell_no_mission(&refused, out);
        }
        self.transfer = None;
        self.hangar = Hangar::new(self.settings.loiter_radius_m);
        self.current_item = 0;
        self.has_flown = false;
        self.acknowledge(from, MavMissionResult::MAV_MISSION_ACCEPTED, mission_type, out);
    }

    // ---- By hand ----

    /// Somebody at the ground station has a joystick. It says how it stands many times a second, also if nobody touches it.
    fn hear_sticks(&mut self, now: Micros, control: &MANUAL_CONTROL_DATA, out: &mut impl FnMut(Output)) {
        let Settings {
            vehicle, full_stick, ..
        } = &self.settings;
        let moved = self.hand.hear(now, *vehicle, full_stick, control);
        let trouble = self.hand.trouble_with_thrust(*vehicle, control);
        if let Some(words) = trouble.filter(|_| self.vehicle.mode() == Some(Mode::Hold)) {
            self.complain(now, MANUAL_CONTROL_DATA::ID, format_args!("{words}"), out);
        }
        if let Moved::To(stick) = moved {
            self.move_by_hand(now, stick, MANUAL_CONTROL_DATA::ID, out);
        }
    }

    /// A program says how fast to go.
    fn hear_velocity(
        &mut self,
        now: Micros,
        target: &SET_POSITION_TARGET_LOCAL_NED_DATA,
        out: &mut impl FnMut(Output),
    ) {
        const NUMBER: u32 = SET_POSITION_TARGET_LOCAL_NED_DATA::ID;
        let heading = self.vehicle.solution.map(|solution| solution.heading_deg);
        let stick = match wanted_velocity(target, heading) {
            Ok(stick) => stick,
            // It comes soon.
            Err(NoVelocity::NoHeading) => return,
            Err(NoVelocity::NotFinite) => {
                let words = format_args!("A velocity of SET_POSITION_TARGET_LOCAL_NED isn't finite");
                return self.complain(now, NUMBER, words, out);
            }
            Err(NoVelocity::SomethingElse) => {
                let words = format_args!(
                    "Brant takes only a velocity, with or without a yaw rate, from SET_POSITION_TARGET_LOCAL_NED"
                );
                return self.complain(now, NUMBER, words, out);
            }
        };
        self.move_by_hand(now, stick, NUMBER, out);
    }

    /// Passes on how a person wants the vehicle to move, if it holds. The `number` is that of the message that said so.
    fn move_by_hand(&mut self, now: Micros, stick: Stick, number: u32, out: &mut impl FnMut(Output)) {
        /// The numbers of these texts begin here, so that no other trouble with the same message keeps them back.
        const NOT_IN_HOLD: u32 = 1 << 26;
        match self.vehicle.mode() {
            Some(Mode::Hold) => out(Output::Vehicle(ToVehicle::Stick(stick))),
            None => {}
            Some(_) => {
                let words = format_args!("It can be flown by hand only in Hold");
                self.complain(now, number.saturating_add(NOT_IN_HOLD), words, out);
            }
        }
    }

    // ---- Times and positions ----

    /// Answers with the time of the vehicle's clock, on which the times of all `ODOMETRY` have to be.
    fn tell_time(&mut self, now: Micros, from: Peer, question: &TIMESYNC_DATA, out: &mut impl FnMut(Output)) {
        // Otherwise it is an answer.
        if question.tc1 != 0 {
            return;
        }
        let Some(clock) = self.vehicle.clock(now) else {
            return;
        };
        let answer = TIMESYNC_DATA {
            tc1: i64::try_from(clock.saturating_mul(1_000)).unwrap_or(i64::MAX),
            ts1: question.ts1,
            target_system: from.system,
            target_component: from.component,
        };
        self.voice.say(&MavMessage::TIMESYNC(answer), out);
    }

    /// Passes a position, a velocity and a heading on. The number of the source is the component id of the sender.
    fn hear_odometry(&mut self, now: Micros, from: Peer, odometry: &ODOMETRY_DATA, out: &mut impl FnMut(Output)) {
        /// The numbers of these texts begin here. Those of MAVLink's messages end before.
        const ODOMETRY: u32 = 1 << 25;
        let Some(clock) = self.vehicle.clock(now) else {
            return;
        };
        let source = from.component;
        let fixes = match self.line_up(clock, source, odometry) {
            Ok((fixes, is_after_reset)) => {
                if is_after_reset {
                    let words = format_args!("ODOMETRY from {source} began anew: lined up with the vehicle again");
                    self.voice.tell(MavSeverity::MAV_SEVERITY_NOTICE, words, out);
                }
                fixes
            }
            Err(useless) => Fixes::none(useless),
        };
        for fix in [fixes.position, fixes.velocity, fixes.heading].into_iter().flatten() {
            out(Output::Vehicle(ToVehicle::Outside(fix)));
        }
        if let Some(useless) = fixes.useless {
            let number = u32::from_be_bytes([0, 0, source, useless as u8]).saturating_add(ODOMETRY);
            let is_partly_used = fixes.position.or(fixes.velocity).is_some();
            let what = if is_partly_used {
                "A part of ODOMETRY"
            } else {
                "ODOMETRY"
            };
            let words = format_args!("{what} from {source} isn't used: {useless}");
            self.complain(now, number, words, out);
        }
    }

    /// Turns a message of odometry into what the vehicle can use, and says whether its program has begun anew.
    fn line_up(&mut self, clock: u64, source: u8, odometry: &ODOMETRY_DATA) -> Result<(Fixes, bool), Useless> {
        let (Some(settings), Some(plane)) = (&self.settings.odometry, &self.odometry_plane) else {
            return Err(Useless::NoOrigin);
        };
        let odometry = &ODOMETRY_DATA {
            time_usec: later(odometry.time_usec, settings.later_s),
            ..odometry.clone()
        };
        check(odometry, clock, plane, self.vehicle.known_local())?;
        let vehicle = &self.vehicle;
        let known = || {
            let start = settings.start.filter(|_| !vehicle.has_been_armed);
            let solution = vehicle.solution.as_ref();
            let believed = solution.and_then(|solution| KnownPose::of_the_vehicle(solution, odometry.time_usec, plane));
            let Some(start) = start.map(KnownPose::from) else {
                return believed;
            };
            // Nobody has said how it leans.
            let lean_rad = believed.map_or(start.lean_rad, |believed| believed.lean_rad);
            Some(KnownPose { lean_rad, ..start })
        };
        let Turned {
            odometry,
            is_after_reset,
        } = self.line_ups.turn(odometry, source, settings, known)?;
        Ok((fixes(&odometry, source, plane, &settings.sensor), is_after_reset))
    }
}

/// The sources whose positions have contradicted the IMU `before`, and are only compared now because they agree again. What they
/// have missed in between stays missing in their own frame. If the vehicle uses one again at once, it is because the IMU alone has
/// become worse than that.
fn agreeing_again<'a>(before: &'a OutsideStatus, status: &'a OutsideStatus) -> impl Iterator<Item = u8> + 'a {
    let contradicts = |aid: &OutsideAid| aid.trouble == Some(OutsideTrouble::ContradictsImu);
    let positions = |status: &'a OutsideStatus| {
        let aids = status.aids.iter().flatten();
        aids.filter(|aid| aid.aid == Aid::Position)
    };
    let have_contradicted = positions(before).filter(move |aid| contradicts(aid));
    let is_compared = move |aid: &OutsideAid| aid.is_in_reserve && !contradicts(aid);
    let agrees = move |source: u8| positions(status).any(|aid| aid.source == source && is_compared(aid));
    have_contradicted
        .map(|aid| aid.source)
        .filter(move |source| agrees(*source))
}

/// A time in microseconds that is so many seconds later, or earlier if they are negative.
fn later(time_us: u64, seconds: f64) -> u64 {
    let more = num_traits::cast(seconds * 1e6).unwrap_or(0_i64);
    time_us.saturating_add_signed(more)
}

fn is_over(since: Micros, now: Micros) -> bool {
    now.since(since).is_some_and(|age| age >= PATIENCE)
}

/// The messages that ask for something, and for which MAVLink has no answer. Whoever sends one of these believes that it
/// does something. Some are deprecated, and still sent.
const WISHES: [&str; 28] = [
    "ATT_POS_MOCAP",
    "GLOBAL_VISION_POSITION_ESTIMATE",
    "GPS_INJECT_DATA",
    "GPS_INPUT",
    "GPS_RTCM_DATA",
    "HIL_GPS",
    "HIL_SENSOR",
    "HIL_STATE_QUATERNION",
    "LANDING_TARGET",
    "MISSION_ITEM",
    "MISSION_REQUEST",
    "MISSION_SET_CURRENT",
    "MISSION_WRITE_PARTIAL_LIST",
    "OBSTACLE_DISTANCE",
    "PARAM_EXT_SET",
    "RC_CHANNELS_OVERRIDE",
    "SETUP_SIGNING",
    "SET_ACTUATOR_CONTROL_TARGET",
    "SET_ATTITUDE_TARGET",
    "SET_GPS_GLOBAL_ORIGIN",
    "SET_HOME_POSITION",
    "SET_MODE",
    "SET_POSITION_TARGET_GLOBAL_INT",
    "TRAJECTORY_REPRESENTATION_BEZIER",
    "TRAJECTORY_REPRESENTATION_WAYPOINTS",
    "VICON_POSITION_ESTIMATE",
    "VISION_POSITION_ESTIMATE",
    "VISION_SPEED_ESTIMATE",
];

#[cfg(test)]
mod tests {
    use super::WISHES;
    use mavlink::Message as _;
    use mavlink::dialects::common::MavMessage;

    #[test]
    fn every_wish_is_the_name_of_a_message() {
        for name in WISHES {
            assert!(MavMessage::message_id_from_name(name).is_some(), "{name}");
        }
    }
}
