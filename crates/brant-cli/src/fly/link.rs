//! The serial line between the two computers of a vehicle, and a small program at its other end.
//!
//! The commander is on the microcontroller. The [`Companion`] stands for the Linux computer: it brings the mission over,
//! and has the vehicle armed when that is ready. In its place, a [`GroundStation`] can bring what a person wants. Here both run in one program, but **every message goes over the line as
//! bytes**, as it would on a real vehicle.

use brant_flight::{CommanderStatus, Mission, Status as AutopilotStatus};
use brant_msgs::message::{
    self, Doubts, MOST_RECEIVERS, Manoeuvre, OutsideStatus, Refusal, Request, RequestAnswer, Solution, Status,
};
use brant_msgs::vehicle_end::Decides;
use brant_msgs::{FromVehicle, LONGEST_FRAME, Message, Reader, Received, ToVehicle, VehicleEnd, upload, write};
use std::mem;
use strapdown::{Estimator, Micros, PlanarNavigator, SensorEvent};

use super::error::BadEnd;
use super::ground_station::GroundStation;

/// The time from one status of the vehicle to the next.
const STATUS_INTERVAL: Micros = Micros(100_000);
/// The time from one heartbeat of Linux to the next.
const HEARTBEAT_INTERVAL: Micros = Micros(1_000_000);

/// The time from one solution to the next, and from one status of the outside sources to the next. Only a ground station
/// gets these.
const SOLUTION_INTERVAL: Micros = Micros(100_000);
const OUTSIDE_INTERVAL: Micros = Micros(1_000_000);

/// A commander that also says where its vehicle is.
pub(crate) trait Locates: Decides {
    /// Where it is, or would start from. `None` if it doesn't know.
    fn solution(&self) -> Option<Solution>;

    /// How its autopilot is getting on with the sources of positions, by this `status` at the time `now`.
    fn sources(&self, now: Micros, status: &AutopilotStatus) -> OutsideStatus;
}

/// An estimator that may leave out a GNSS receiver of the vehicle.
pub(crate) trait LeavesOut: Estimator {
    /// Since when each receiver has been left out because it contradicts the others.
    fn receivers_left_out(&self) -> [Option<Micros>; MOST_RECEIVERS] {
        [None; MOST_RECEIVERS]
    }
}

/// It has no receiver.
impl LeavesOut for PlanarNavigator {}

/// Says when something is due that comes again and again.
#[derive(Debug, Default)]
struct Timer(Micros);

impl Timer {
    fn is_due(&mut self, now: Micros, interval: Micros) -> bool {
        let is_due = now >= self.0;
        if is_due {
            self.0 = Micros(now.0.saturating_add(interval.0));
        }
        is_due
    }
}

/// What runs on the Linux computer.
#[derive(Debug)]
enum LinuxEnd {
    Companion(Companion),
    GroundStation(Box<GroundStation>),
}

/// Both ends of the line, and the bytes on their way.
#[derive(Debug)]
pub(crate) struct Link {
    vehicle: VehicleEnd,
    linux: LinuxEnd,
    /// Finds the messages among the bytes to Linux.
    reader: Reader,
    watch: Watch,
    to_linux: Vec<u8>,
    /// What came for the vehicle at the last exchange.
    heard: Vec<u8>,
    status: Timer,
    solution: Timer,
    outside: Timer,
    is_closed: bool,
}

impl Link {
    /// A line to a companion that wants `mission` flown.
    pub(crate) fn new(mission: &Mission) -> Self {
        Self::to(LinuxEnd::Companion(Companion::new(mission)))
    }

    /// A line to a program that does what a ground station wants.
    pub(crate) fn to_ground_station(ground_station: GroundStation) -> Self {
        Self::to(LinuxEnd::GroundStation(Box::new(ground_station)))
    }

    fn to(linux: LinuxEnd) -> Self {
        Self {
            vehicle: VehicleEnd::new(),
            linux,
            reader: Reader::new(),
            watch: Watch::default(),
            to_linux: Vec::new(),
            heard: Vec::new(),
            status: Timer::default(),
            solution: Timer::default(),
            outside: Timer::default(),
            is_closed: false,
        }
    }

    /// What is known of the vehicle at the other end.
    pub(crate) const fn watch(&self) -> &Watch {
        &self.watch
    }

    /// The bytes that the vehicle got at the last [`exchange`](Self::exchange).
    pub(crate) fn heard(&self) -> &[u8] {
        &self.heard
    }

    /// From now on, the vehicle only speaks.
    pub(crate) const fn close(&mut self) {
        self.is_closed = true;
    }

    /// Whether the vehicle only speaks.
    pub(crate) const fn is_closed(&self) -> bool {
        self.is_closed
    }

    /// The ground station, if there is one at the other end.
    pub(crate) fn ground_station(&mut self) -> Option<&mut GroundStation> {
        match &mut self.linux {
            LinuxEnd::GroundStation(ground_station) => Some(ground_station),
            LinuxEnd::Companion(_) => None,
        }
    }

    /// Leaves alone what a ground station has sent while the time was held.
    pub(crate) fn drop_what_waits(&mut self) {
        if let LinuxEnd::GroundStation(ground_station) = &mut self.linux {
            ground_station.drop_what_waits();
        }
    }

    /// Brings to the other end what each side has to say at the time `now`, after the commander's step. Returns what is
    /// for its next step.
    pub(crate) fn exchange(
        &mut self,
        now: Micros,
        status: &CommanderStatus,
        commander: &mut impl Locates,
    ) -> Result<Vec<SensorEvent>, BadEnd> {
        self.report(now, status, commander)?;
        let mut messages = Vec::new();
        for byte in self.to_linux.drain(..) {
            if let Some(Message::FromVehicle(message)) = self.reader.push(byte).transpose()? {
                self.watch.hear(now, &message);
                messages.push(message);
            }
        }
        let answers = match &mut self.linux {
            LinuxEnd::Companion(companion) => companion.listen(now, &messages)?,
            LinuxEnd::GroundStation(ground_station) => ground_station.exchange(now, &messages),
        };
        self.heard.clear();
        if self.is_closed {
            return Ok(Vec::new());
        }
        for message in answers {
            send(&Message::ToVehicle(message), &mut self.heard)?;
        }
        let mut events = Vec::new();
        let heard = mem::take(&mut self.heard);
        for byte in &heard {
            match self.vehicle.receive(*byte, now, commander)? {
                Some(Received::Answer(answer)) => self.answer(&answer)?,
                Some(Received::Outside(event)) => events.push(event),
                None => {}
            }
        }
        self.heard = heard;
        Ok(events)
    }

    /// The vehicle says how it is getting on.
    fn report(&mut self, now: Micros, status: &CommanderStatus, commander: &impl Locates) -> Result<(), BadEnd> {
        if self.status.is_due(now, STATUS_INTERVAL) {
            self.answer(&FromVehicle::Status(Status::new(now, status)))?;
        }
        if matches!(self.linux, LinuxEnd::Companion(_)) {
            return Ok(());
        }
        if self.solution.is_due(now, SOLUTION_INTERVAL)
            && let Some(solution) = commander.solution()
        {
            self.answer(&FromVehicle::Solution(solution))?;
        }
        if let CommanderStatus::Armed(armed) = status
            && self.outside.is_due(now, OUTSIDE_INTERVAL)
        {
            self.answer(&FromVehicle::Outside(commander.sources(now, &armed.autopilot)))?;
        }
        Ok(())
    }

    fn answer(&mut self, message: &FromVehicle) -> Result<(), BadEnd> {
        send(&Message::FromVehicle(*message), &mut self.to_linux)
    }
}

/// Adds the bytes of `message` to those that are on the `line`.
fn send(message: &Message, line: &mut Vec<u8>) -> Result<(), BadEnd> {
    line.extend_from_slice(write(message, &mut [0; LONGEST_FRAME])?);
    Ok(())
}

/// What somebody beside the vehicle knows of it, by its last status.
#[derive(Debug, Default)]
pub(crate) struct Watch {
    not_ready: Option<message::NotReady>,
    taking_off_since: Option<Micros>,
}

impl Watch {
    /// What keeps the vehicle from being armed.
    pub(crate) const fn not_ready(&self) -> Option<message::NotReady> {
        self.not_ready
    }

    /// For how long the vehicle has said that it can leave the ground and doubts nothing, at the time `now`.
    pub(crate) fn takes_off_for(&self, now: Micros) -> Option<Micros> {
        now.since(self.taking_off_since?)
    }

    fn hear(&mut self, now: Micros, message: &FromVehicle) {
        let FromVehicle::Status(status) = message else {
            return;
        };
        match &status.commander {
            message::CommanderStatus::Disarmed(disarmed) => {
                self.taking_off_since = None;
                self.not_ready = disarmed.ready.err();
            }
            message::CommanderStatus::Armed(armed) if waits_for_its_launch(armed) => {
                self.taking_off_since.get_or_insert(now);
            }
            message::CommanderStatus::Armed(_) => self.taking_off_since = None,
        }
    }
}

/// What the companion waits for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Waiting {
    /// Nothing: it hasn't sent the mission yet.
    Nothing,
    /// The answer to the mission.
    MissionAnswer,
    /// That the vehicle can be armed.
    Ready,
    /// The answer to its request to arm.
    ArmAnswer,
    /// The end of the flight.
    Landing,
}

/// The program on Linux. All that it knows of the vehicle is what came over the line.
#[derive(Debug)]
struct Companion {
    mission: Mission,
    waiting: Waiting,
    heartbeat: Timer,
}

impl Companion {
    const fn new(mission: &Mission) -> Self {
        Self {
            mission: *mission,
            waiting: Waiting::Nothing,
            heartbeat: Timer(Micros(0)),
        }
    }

    /// Takes in the `messages` that came, and says what to send.
    fn listen(&mut self, now: Micros, messages: &[FromVehicle]) -> Result<Vec<ToVehicle>, BadEnd> {
        let mut answers = Vec::new();
        if self.heartbeat.is_due(now, HEARTBEAT_INTERVAL) {
            answers.push(ToVehicle::Heartbeat);
        }
        if self.waiting == Waiting::Nothing {
            self.waiting = Waiting::MissionAnswer;
            answers.extend(upload(&self.mission));
        }
        for message in messages {
            answers.extend(self.hear(message)?);
        }
        Ok(answers)
    }

    /// Takes in one `message` of the vehicle, and says what to ask for after that.
    fn hear(&mut self, message: &FromVehicle) -> Result<Option<ToVehicle>, BadEnd> {
        match (self.waiting, message) {
            (Waiting::MissionAnswer, FromVehicle::MissionAnswer(answer)) => {
                answer.result.map_err(BadEnd::MissionRefused)?;
                self.waiting = Waiting::Ready;
            }
            (Waiting::ArmAnswer, FromVehicle::RequestAnswer(RequestAnswer { result, .. })) => match result {
                Ok(()) => self.waiting = Waiting::Landing,
                // It was ready a moment ago, and will be again.
                Err(Refusal::NotReady(_)) => self.waiting = Waiting::Ready,
                Err(refusal) => return Err(BadEnd::NotArmed(*refusal)),
            },
            (Waiting::Ready, FromVehicle::Status(status)) => {
                if let message::CommanderStatus::Disarmed(disarmed) = &status.commander
                    && disarmed.ready.is_ok()
                {
                    self.waiting = Waiting::ArmAnswer;
                    return Ok(Some(ToVehicle::Request(Request::Arm)));
                }
            }
            _ => {}
        }
        Ok(None)
    }
}

/// Whether an aircraft on its launcher would now start its motor when it is launched, and could fly.
fn waits_for_its_launch(armed: &message::Armed) -> bool {
    armed.stage.manoeuvre == Manoeuvre::TakeOff && armed.is_on_the_ground && armed.doubts == Doubts::default()
}

#[cfg(test)]
mod tests {
    use brant_flight::{
        Disarmed, MissionItem, NavigationFrame, PositionSource, Refusal as Refused, Request as Requested, StickInput,
    };
    use brant_msgs::message::{MissionAnswer, Obstacle};
    use strapdown::uom::si::f64::Length;
    use strapdown::uom::si::length;

    use super::*;

    /// Stands in for the commander, and remembers what it was asked.
    #[derive(Default)]
    struct Desk {
        takes_missions: bool,
        missions: Vec<Mission>,
        requests: Vec<Requested>,
    }

    impl Decides for Desk {
        fn frame(&self) -> NavigationFrame {
            NavigationFrame::Geodetic
        }

        fn request(&mut self, request: Requested) -> Result<(), Refused> {
            self.requests.push(request);
            Ok(())
        }

        fn load(&mut self, mission: Mission) -> Result<(), Refused> {
            self.missions.push(mission);
            if self.takes_missions {
                Ok(())
            } else {
                Err(Refused::Armed)
            }
        }

        fn fly_by_stick(&mut self, _: StickInput, _: Micros) -> Result<(), Refused> {
            Err(Refused::Disarmed)
        }
    }

    impl Locates for Desk {
        fn solution(&self) -> Option<Solution> {
            None
        }

        fn sources(&self, now: Micros, status: &AutopilotStatus) -> OutsideStatus {
            OutsideStatus::new(now, status)
        }
    }

    fn mission() -> Mission {
        let height = Length::new::<length::meter>(60.0);
        Mission::new(&[MissionItem::TakeOff { height }, MissionItem::Land]).unwrap()
    }

    /// Lets both ends talk for 3 s beside a vehicle that is ready. Returns the measurements that came over the line.
    fn talk(link: &mut Link, desk: &mut Desk) -> Result<Vec<SensorEvent>, BadEnd> {
        let mut events = Vec::new();
        let ready = CommanderStatus::Disarmed(Disarmed {
            ready: Ok(()),
            starts_from: Some(PositionSource::Gnss),
            event: None,
            noisy_imu: None,
            gave_up: None,
            failed: None,
        });
        for step in 0..750_u64 {
            events.extend(link.exchange(Micros(step.saturating_mul(4_000)), &ready, desk)?);
        }
        Ok(events)
    }

    #[test]
    fn the_mission_comes_over_once_and_then_the_vehicle_is_armed_once() {
        let mut link = Link::new(&mission());
        let mut desk = Desk {
            takes_missions: true,
            ..Desk::default()
        };
        assert_eq!(talk(&mut link, &mut desk).unwrap(), []);
        assert_eq!(desk.missions, [mission()]);
        assert_eq!(desk.requests, [Requested::Arm]);
        assert!(link.vehicle.last_heard().unwrap() >= Micros(2_000_000));
    }

    #[test]
    fn a_mission_that_the_vehicle_does_not_take_ends_the_flight() {
        let mut desk = Desk::default();
        let error = talk(&mut Link::new(&mission()), &mut desk).unwrap_err();
        assert!(matches!(error, BadEnd::MissionRefused(_)), "{error}");
        assert_eq!(desk.requests, []);
    }

    /// What the companion says after it has heard `message`, without its heartbeats.
    fn say(companion: &mut Companion, now: Micros, message: &FromVehicle) -> Vec<ToVehicle> {
        let mut answers = companion.listen(now, &[*message]).unwrap();
        answers.retain(|answer| *answer != ToVehicle::Heartbeat);
        answers
    }

    fn disarmed(ready: Result<(), message::NotReady>) -> FromVehicle {
        FromVehicle::Status(Status {
            time_us: 0,
            commander: message::CommanderStatus::Disarmed(message::Disarmed {
                ready,
                starts_from: Some(message::PositionSource::Gnss),
                noisy_imu: None,
                gave_up: None,
                failed: None,
            }),
        })
    }

    fn on_the_launcher(doubts: Doubts) -> FromVehicle {
        let stage = message::Stage {
            mode: message::Mode::TakeOff,
            item: 1,
            manoeuvre: Manoeuvre::TakeOff,
        };
        FromVehicle::Status(Status {
            time_us: 0,
            commander: message::CommanderStatus::Armed(message::Armed {
                stage,
                held: None,
                failsafe: None,
                is_on_the_ground: true,
                is_committed: false,
                doubts,
                refused_leg: None,
                failures: message::Failures::default(),
            }),
        })
    }

    #[test]
    fn an_aircraft_that_doubts_its_position_is_not_launched() {
        let doubted = message::Doubted {
            since_us: 0,
            doubt: message::Doubt::TooUncertain,
        };
        let doubts = Doubts {
            position: Some(doubted),
            ..Doubts::default()
        };
        let mut watch = Watch::default();
        watch.hear(Micros(1), &on_the_launcher(Doubts::default()));
        assert_eq!(watch.takes_off_for(Micros(5)), Some(Micros(4)));
        watch.hear(Micros(6), &on_the_launcher(doubts));
        assert_eq!(watch.takes_off_for(Micros(7)), None);
        watch.hear(Micros(8), &on_the_launcher(Doubts::default()));
        assert_eq!(watch.takes_off_for(Micros(10)), Some(Micros(2)));
    }

    #[test]
    fn it_asks_again_if_the_vehicle_was_not_ready_after_all() {
        let mut companion = Companion::new(&mission());
        let not_ready = message::NotReady([Some(Obstacle::NoMission), None, None, None, None]);
        let now = Micros(1);
        assert_eq!(say(&mut companion, now, &disarmed(Err(not_ready))).len(), 2);
        let mut watch = Watch::default();
        watch.hear(now, &disarmed(Err(not_ready)));
        assert_eq!(watch.not_ready(), Some(not_ready));
        // It has no answer to its mission yet.
        assert_eq!(say(&mut companion, now, &disarmed(Ok(()))), []);
        let taken = MissionAnswer {
            mission: 0,
            result: Ok(()),
        };
        assert_eq!(say(&mut companion, now, &FromVehicle::MissionAnswer(taken)), []);

        let arm = [ToVehicle::Request(Request::Arm)];
        assert_eq!(say(&mut companion, now, &disarmed(Ok(()))), arm);
        assert_eq!(say(&mut companion, now, &disarmed(Ok(()))), []);
        let answer = |result| {
            FromVehicle::RequestAnswer(RequestAnswer {
                request: Request::Arm,
                result,
            })
        };
        let too_early = answer(Err(Refusal::NotReady(not_ready)));
        assert_eq!(say(&mut companion, now, &too_early), []);
        assert_eq!(say(&mut companion, now, &disarmed(Ok(()))), arm);
        assert_eq!(say(&mut companion, now, &answer(Ok(()))), []);
        assert_eq!(say(&mut companion, now, &disarmed(Ok(()))), []);
    }
}
