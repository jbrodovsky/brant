//! What the vehicle does with the bytes from Linux.

use brant_flight::{
    self as autopilot, Commander, CourseLaw, FromPath, Manoeuvres, Mission, MotionLaw, NavigationFrame, StickInput,
};
use strapdown::{Aligner, Estimator, Micros, NavError, SensorEvent};

use crate::message::{MissionAnswer, NumberedItem, Request, RequestAnswer};
use crate::{FrameError, FromVehicle, Message, Reader, ToVehicle, Upload};

/// For so long, the vehicle moves as the last [`Stick`](crate::message::Stick) said. If no other comes, it holds: whoever flew it has let go, or
/// the line is broken.
pub const STICK_LASTS: Micros = Micros(500_000);

/// Who decides on what Linux asks for: a [`Commander`].
///
/// **Fences can't be sent.** The firmware has to give them to [`Commander::set_fences`] itself, before the vehicle is
/// armed.
pub trait Decides {
    /// The frame that the vehicle navigates in: that of its [`CommanderConfig`](autopilot::CommanderConfig). A position from outside
    /// has to be in the same one.
    fn frame(&self) -> NavigationFrame;

    /// Does what is asked, or says why not.
    ///
    /// # Errors
    ///
    /// Those of [`Commander::request`].
    fn request(&mut self, request: autopilot::Request) -> Result<(), autopilot::Refusal>;

    /// Takes `mission` for the next flight, or says why not.
    ///
    /// # Errors
    ///
    /// Those of [`Commander::load`].
    fn load(&mut self, mission: Mission) -> Result<(), autopilot::Refusal>;

    /// Moves as a person says until this time, or says why not.
    ///
    /// # Errors
    ///
    /// Those of [`Commander::fly_by_stick`].
    fn fly_by_stick(&mut self, stick: StickInput, until: Micros) -> Result<(), autopilot::Refusal>;
}

impl<E, L, A, V, F, G> Decides for Commander<E, L, A, V, F, G>
where
    E: Estimator,
    L: CourseLaw + Clone,
    A: MotionLaw<V::Motion> + Clone,
    V: Manoeuvres + Clone,
    V::Command: FromPath,
    F: Fn(&G::Start) -> Result<E, NavError>,
    G: Aligner,
{
    fn frame(&self) -> NavigationFrame {
        Self::frame(self)
    }

    fn request(&mut self, request: autopilot::Request) -> Result<(), autopilot::Refusal> {
        Self::request(self, request)
    }

    fn load(&mut self, mission: Mission) -> Result<(), autopilot::Refusal> {
        Self::load(self, mission)
    }

    fn fly_by_stick(&mut self, stick: StickInput, until: Micros) -> Result<(), autopilot::Refusal> {
        Self::fly_by_stick(self, stick, until)
    }
}

/// What has come over the line that the vehicle's program has to do something with.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Received {
    /// The answer to a request or a mission. [Write](crate::write()) it to the line.
    Answer(FromVehicle),
    /// A position or a velocity from [outside](brant_flight::outside). Give it to the next
    /// [`Commander::step`](brant_flight::Commander::step), among the events of the sensors.
    ///
    /// Nothing has checked its numbers yet, because the autopilot does that, and says what is wrong with them.
    Outside(SensorEvent),
}

/// The vehicle's end of the line. It passes on what Linux asks for, and has the answer.
///
/// For the other end, a [`Reader`], [`write`](crate::write()) and [`upload`](crate::upload()) are enough.
#[derive(Debug, Clone, Default)]
pub struct VehicleEnd {
    reader: Reader,
    upload: Upload,
    last_heard: Option<Micros>,
}

impl VehicleEnd {
    /// One that hasn't heard anything yet.
    pub const fn new() -> Self {
        Self {
            reader: Reader::new(),
            upload: Upload::new(),
            last_heard: None,
        }
    }

    /// Takes the next byte that came over the line, at the time `now`. If a message ends with it that
    /// the program has to do something with, this returns that.
    ///
    /// # Errors
    ///
    /// Returns a [`FrameError`] if a frame can't be read. It changes nothing: count it or show it, and go on.
    pub fn receive(
        &mut self,
        byte: u8,
        now: Micros,
        commander: &mut impl Decides,
    ) -> Result<Option<Received>, FrameError> {
        // What the vehicle itself has sent may come back, and isn't for it.
        let Some(Message::ToVehicle(message)) = self.reader.push(byte).transpose()? else {
            return Ok(None);
        };
        self.last_heard = Some(now);
        Ok(match message {
            ToVehicle::Heartbeat => None,
            ToVehicle::Request(request) => Some(Received::Answer(ask(commander, request))),
            ToVehicle::MissionItem(item) => self.add(&item, commander).map(Received::Answer),
            ToVehicle::Stick(stick) => {
                // Its status says whether it holds, and only then can it be flown by hand.
                let until = Micros(now.0.saturating_add(STICK_LASTS.0));
                commander.fly_by_stick(stick.into(), until).ok();
                None
            }
            ToVehicle::Outside(fix) => Some(Received::Outside(fix.to_event(now, commander.frame()))),
        })
    }

    /// When the last message from Linux came, of whatever kind.
    pub const fn last_heard(&self) -> Option<Micros> {
        self.last_heard
    }

    /// Adds an item to its mission, and loads that if no item is missing any more.
    fn add(&mut self, item: &NumberedItem, commander: &mut impl Decides) -> Option<FromVehicle> {
        let received = self.upload.add(item)?;
        Some(FromVehicle::MissionAnswer(MissionAnswer {
            mission: item.mission,
            result: received.and_then(|mission| Ok(commander.load(mission)?)),
        }))
    }
}

fn ask(commander: &mut impl Decides, request: Request) -> FromVehicle {
    let result = commander.request(request.into());
    FromVehicle::RequestAnswer(RequestAnswer {
        request,
        result: result.map_err(Into::into),
    })
}
