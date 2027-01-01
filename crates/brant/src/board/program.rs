//! Reads the record of a mission, flies on it, and writes what came of each step.

use core::fmt;

use crate::{Fences, FromPath, Manoeuvres, MeasuredStart, MotionLaw};
use strapdown::estimate::gaussian::Ekf;
use strapdown::{InsFilter, Micros, NavState, SensorEvent, SensorSample};

use crate::board::flight::{FenceList, Flight, Fly, Parts, Plain, SetupError, fixed_wing, multirotor};
use crate::board::laws::AnyAttitudeLaw;
#[cfg(any(feature = "board-rollback", not(target_os = "none")))]
use crate::board::navigator::Rollback;
use crate::board::navigator::{Delayed, History, LateMeasurements, Navigator, Sensors};
use crate::board::record::{Item, LENGTH_BYTES, LONGEST_ITEM};
use crate::board::settings::{Settings, VehicleSettings};
use crate::board::step_values::{STEP_BYTES, StepValues};

/// More events than come in one step.
const MOST_EVENTS: usize = 16;

/// What came of one step: its values, and for how long the processor was busy with it, in ticks of the clock that [`run`] was
/// given.
#[derive(Clone, Copy, Debug)]
pub struct Answer {
    /// What the autopilot made of the step.
    pub values: StepValues,
    /// How long that took.
    pub ticks: u32,
}

impl Answer {
    /// How many bytes an answer takes.
    pub const BYTES: usize = STEP_BYTES + 4;

    /// As bytes, the lowest first.
    pub fn to_bytes(&self) -> [u8; Self::BYTES] {
        let mut bytes = [0; Self::BYTES];
        let (values, ticks) = bytes.split_at_mut(STEP_BYTES);
        values.copy_from_slice(&self.values.to_bytes());
        ticks.copy_from_slice(&self.ticks.to_le_bytes());
        bytes
    }

    /// The answer in these bytes.
    pub fn from_bytes(bytes: &[u8; Self::BYTES]) -> Option<Self> {
        let (values, ticks) = bytes.split_first_chunk::<STEP_BYTES>()?;
        Some(Self {
            values: StepValues::from_bytes(values),
            ticks: u32::from_le_bytes(ticks.try_into().ok()?),
        })
    }
}

/// Where the record comes from.
pub trait Read {
    /// Fills the `buffer`. `false` if the record is over. If it ends within the `buffer`, that is an error.
    ///
    /// # Errors
    ///
    /// Returns an error if the record can't be read.
    fn fill(&mut self, buffer: &mut [u8]) -> Result<bool, ProgramError>;
}

/// Where the answers go.
pub trait Write {
    /// Takes one answer.
    ///
    /// # Errors
    ///
    /// Returns an error if it can't be written.
    fn answer(&mut self, answer: &Answer) -> Result<(), ProgramError>;
}

/// Why the mission couldn't be flown to its end.
#[derive(Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub enum ProgramError {
    /// The record can't be read.
    Reading,
    /// The answers can't be written.
    Writing,
    /// The record isn't one, or is for another version of this program.
    Record,
    /// More events came in one step than there is room for.
    TooManyEvents,
    /// There is no autopilot with these settings.
    Setup(SetupError),
}

impl fmt::Display for ProgramError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Reading => formatter.write_str("the record can't be read"),
            Self::Writing => formatter.write_str("the answers can't be written"),
            Self::Record => formatter.write_str("the record is none, or is for another version of this program"),
            Self::TooManyEvents => write!(formatter, "more than {MOST_EVENTS} events came in one step"),
            Self::Setup(error) => error.fmt(formatter),
        }
    }
}

impl core::error::Error for ProgramError {}

impl From<SetupError> for ProgramError {
    fn from(error: SetupError) -> Self {
        Self::Setup(error)
    }
}

/// Flies the mission whose record comes from `input`, and gives `output` an answer for each step. `busy_for` runs what it is
/// given and says how many ticks that took.
///
/// # Errors
///
/// Returns a [`ProgramError`] if the mission can't be flown to the end of the record.
pub fn run(
    input: &mut impl Read,
    output: &mut impl Write,
    busy_for: &mut impl FnMut(&mut dyn FnMut()) -> u32,
) -> Result<(), ProgramError> {
    let mut items = Items::new(input);
    let Some(Item::Settings(settings)) = items.next()? else {
        return Err(ProgramError::Record);
    };
    let fences = fences(&settings, &mut items)?;
    let way = Way {
        settings: &settings,
        fences,
        items: &mut items,
        output,
        busy_for,
    };
    let Sensors { baro, mag, airspeed } = settings.estimator.sensors;
    match settings.vehicle {
        VehicleSettings::Multirotor {
            times_s,
            approach_speed_m_s,
        } if !airspeed && (baro || mag) => {
            way.on::<4, 19, _>(multirotor(&settings.controller, times_s, approach_speed_m_s)?)
        }
        VehicleSettings::FixedWing { times_s, climb_gain } if airspeed => {
            way.on::<6, 21, _>(fixed_wing(&settings.controller, times_s, climb_gain)?)
        }
        VehicleSettings::FixedWing { times_s, climb_gain } if baro || mag => {
            way.on::<4, 19, _>(fixed_wing(&settings.controller, times_s, climb_gain)?)
        }
        _ => Err(SetupError::Unsupported.into()),
    }
}

/// The fences in front of the first step.
fn fences(settings: &Settings, items: &mut Items<'_, impl Read>) -> Result<Fences, ProgramError> {
    let mut list = FenceList::default();
    loop {
        match items.next()? {
            Some(Item::Fence(fence)) => list.add(&fence)?,
            other => {
                items.held = other;
                return Ok(list.finish(settings)?);
            }
        }
    }
}

/// The items of a record.
struct Items<'a, R> {
    input: &'a mut R,
    buffer: [u8; LONGEST_ITEM],
    /// One that has been read and comes next all the same.
    held: Option<Item>,
}

impl<'a, R: Read> Items<'a, R> {
    const fn new(input: &'a mut R) -> Self {
        Self {
            input,
            buffer: [0; LONGEST_ITEM],
            held: None,
        }
    }

    fn next(&mut self) -> Result<Option<Item>, ProgramError> {
        if let Some(item) = self.held.take() {
            return Ok(Some(item));
        }
        let mut length = [0; LENGTH_BYTES];
        if !self.input.fill(&mut length)? {
            return Ok(None);
        }
        let length = usize::from(u16::from_le_bytes(length));
        let bytes = self.buffer.get_mut(..length).ok_or(ProgramError::Record)?;
        if !self.input.fill(bytes)? {
            return Err(ProgramError::Record);
        }
        postcard::from_bytes(bytes).map(Some).map_err(|_| ProgramError::Record)
    }
}

/// Everything that a flight needs beside the vehicle.
struct Way<'a, 'b, R, W, B> {
    settings: &'a Settings,
    fences: Fences,
    items: &'a mut Items<'b, R>,
    output: &'a mut W,
    busy_for: &'a mut B,
}

impl<R: Read, W: Write, B: FnMut(&mut dyn FnMut()) -> u32> Way<'_, '_, R, W, B> {
    /// Flies on a filter with `N` states, `E` of which are more than those of the vehicle and its IMU.
    fn on<const E: usize, const N: usize, V>(self, parts: Parts<V>) -> Result<(), ProgramError>
    where
        V: Manoeuvres<Command: FromPath> + Clone,
        V::Actuators: Plain,
        AnyAttitudeLaw: MotionLaw<V::Motion>,
        Ekf<NavState<f64, E, N>>: InsFilter<f64, E, N> + Clone,
    {
        match self.settings.estimator.late {
            LateMeasurements::DelayedHorizon => self.fly::<Delayed<E, N>, E, N, V>(parts),
            #[cfg(any(feature = "board-rollback", not(target_os = "none")))]
            LateMeasurements::Rollback => self.fly::<Rollback<E, N>, E, N, V>(parts),
            #[cfg(not(any(feature = "board-rollback", not(target_os = "none"))))]
            LateMeasurements::Rollback => Err(SetupError::Unsupported.into()),
        }
    }

    // A filter and its copies take much of the stack, so only the one that flies has its place there.
    #[inline(never)]
    fn fly<I, const E: usize, const N: usize, V>(self, parts: Parts<V>) -> Result<(), ProgramError>
    where
        I: History<E, N>,
        V: Manoeuvres<Command: FromPath> + Clone,
        V::Actuators: Plain,
        AnyAttitudeLaw: MotionLaw<V::Motion>,
        Ekf<NavState<f64, E, N>>: InsFilter<f64, E, N> + Clone,
    {
        let settings = self.settings;
        let make = |start: &MeasuredStart| Navigator::<I>::new(&settings.estimator, start);
        let mut flight = Flight::new(settings, parts, &self.fences, make)?;
        fly(&mut flight, self.items, self.output, self.busy_for)
    }
}

/// Flies until the record is over.
fn fly(
    flight: &mut impl Fly,
    items: &mut Items<'_, impl Read>,
    output: &mut impl Write,
    busy_for: &mut impl FnMut(&mut dyn FnMut()) -> u32,
) -> Result<(), ProgramError> {
    let mut events = Events::new();
    while let Some(item) = items.next()? {
        match item {
            Item::Event(measured) => events.add(measured.into())?,
            Item::Line(count, bytes) => flight.hear(bytes.get(..usize::from(count)).ok_or(ProgramError::Record)?),
            Item::Step(now) => {
                let mut values = None;
                let ticks = busy_for(&mut || values = Some(flight.step(Micros(now), events.all())));
                let values = values.ok_or(ProgramError::Record)?;
                output.answer(&Answer { values, ticks })?;
                events.clear();
            }
            Item::Settings(_) | Item::Fence(_) => return Err(ProgramError::Record),
        }
    }
    Ok(())
}

/// The events of one step.
struct Events {
    list: [SensorEvent; MOST_EVENTS],
    count: usize,
}

impl Events {
    const fn new() -> Self {
        let none = SensorEvent {
            measured_at: Micros(0),
            available_at: Micros(0),
            sample: SensorSample::ImuGap { until: Micros(0) },
        };
        Self {
            list: [none; MOST_EVENTS],
            count: 0,
        }
    }

    fn add(&mut self, event: SensorEvent) -> Result<(), ProgramError> {
        *self.list.get_mut(self.count).ok_or(ProgramError::TooManyEvents)? = event;
        self.count = self.count.saturating_add(1);
        Ok(())
    }

    fn all(&self) -> &[SensorEvent] {
        self.list.get(..self.count).unwrap_or(&[])
    }

    const fn clear(&mut self) {
        self.count = 0;
    }
}
