//! What an [extension](crate::extension) does in a flight, if it takes part in one.

use std::fmt;

use strapdown::{Micros, SensorEvent, SensorSample};
use strapdown_cli::log::LogItem;
use strapdown_physics::BodyState;

use super::error::BadEnd;
use crate::extension::{Cause, ExtensionSummary, Participant, Record, Step};

/// The participant of a flight, or nobody.
#[derive(Default)]
pub(super) struct Participation(Option<Named>);

struct Named {
    name: &'static str,
    participant: Box<dyn Participant>,
}

impl fmt::Debug for Participation {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let name = self.0.as_ref().map(|named| named.name);
        f.debug_tuple("Participation").field(&name).finish()
    }
}

impl Participation {
    pub(super) fn of(name: &'static str, participant: Box<dyn Participant>) -> Self {
        Self(Some(Named { name, participant }))
    }

    /// Lets the participant change the `events` of the step at `time`. Returns what it wants in the log.
    pub(super) fn step(
        &mut self,
        time: Micros,
        state: &BodyState,
        events: &mut Vec<SensorEvent>,
    ) -> Result<Vec<LogItem>, BadEnd> {
        let Some(Named { name, participant }) = &mut self.0 else {
            return Ok(Vec::new());
        };
        let mut records = Vec::new();
        let mut step = Step {
            time,
            state,
            events,
            records: &mut records,
        };
        participant.step(&mut step).map_err(|cause| failed(name, cause))?;
        // The autopilot navigates up to the sample of the IMU, so that has to be the last one. The others keep their order.
        events.sort_by_key(|event| matches!(event.sample, SensorSample::Imu(_)));
        Ok(items(name, time, records))
    }

    /// What the log gets when it begins at `time`.
    pub(super) fn introduce(&mut self, time: Micros) -> Result<Vec<LogItem>, BadEnd> {
        let Some(Named { name, participant }) = &mut self.0 else {
            return Ok(Vec::new());
        };
        let records = participant.introduce().map_err(|cause| failed(name, cause))?;
        Ok(items(name, time, records))
    }

    pub(super) fn summary(&self) -> Option<(&'static str, ExtensionSummary)> {
        let Named { name, participant } = self.0.as_ref()?;
        Some((name, participant.summary()?))
    }
}

const fn failed(name: &'static str, cause: Cause) -> BadEnd {
    BadEnd::Extension { name, cause }
}

fn items(extension: &str, time: Micros, records: Vec<Record>) -> Vec<LogItem> {
    let item = |Record { name, fields }| LogItem::Extra {
        name: format!("{extension}/{name}"),
        time,
        fields,
    };
    records.into_iter().map(item).collect()
}
