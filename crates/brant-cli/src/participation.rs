//! What an [extension](crate::extension) does in a flight, a drive or a trip, if it takes part in one.

use std::fmt;

use brant::world::Scan;
use serde_json::{Map, Value};
use strapdown::{Micros, NavSolution, SensorEvent, SensorSample};
use strapdown_cli::log::LogItem;
use strapdown_physics::BodyState;

use crate::extension::{
    Cause, Extension, ExtensionSummary, Participant, RANKING_RECORD, Record, RunStart, SourceRanking, Step, Table,
};

/// The participant of a flight, a drive or a trip, or nobody.
#[derive(Default)]
pub(crate) struct Participation(Option<Named>);

struct Named {
    name: &'static str,
    participant: Box<dyn Participant>,
    /// The order of the sources that it asked for in its last step.
    ranking: Option<SourceRanking>,
}

/// An extension can't go on.
pub(crate) struct Failed {
    pub(crate) name: &'static str,
    pub(crate) cause: Cause,
}

impl fmt::Debug for Participation {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let name = self.0.as_ref().map(|named| named.name);
        f.debug_tuple("Participation").field(&name).finish()
    }
}

/// An extension with what a config has for it. It takes part in every run of a study.
#[derive(Clone)]
pub(crate) struct Guest<'a> {
    pub(crate) extension: &'a dyn Extension,
    pub(crate) table: Table,
}

impl fmt::Debug for Guest<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let Self { extension, table } = self;
        f.debug_struct("Guest")
            .field("extension", &extension.name())
            .field("table", table)
            .finish()
    }
}

/// An extension that is asked to take part, or nobody. It begins once the run is prepared, so that it opens and prints nothing for a
/// run that can't start.
#[derive(Default)]
pub(crate) struct Invited<'a>(Option<(&'a dyn Extension, Table, RunStart)>);

impl<'a> Invited<'a> {
    pub(crate) fn new(guest: &Guest<'a>, start: RunStart) -> Self {
        Self(Some((guest.extension, guest.table.clone(), start)))
    }

    /// Lets it begin. The error has its name, and is about its table.
    pub(crate) fn begin(self) -> Result<Participation, (&'static str, Cause)> {
        let Some((extension, table, start)) = self.0 else {
            return Ok(Participation::default());
        };
        Participation::begin(extension, table, &start).map_err(|cause| (extension.name(), cause))
    }
}

impl Participation {
    /// Lets the `extension` begin. The error is about its `table`.
    pub(crate) fn begin(extension: &dyn Extension, table: Table, start: &RunStart) -> Result<Self, Cause> {
        let (name, participant) = (extension.name(), extension.begin(table, start)?);
        Ok(Self(Some(Named {
            name,
            participant,
            ranking: None,
        })))
    }

    pub(crate) const fn is_nobody(&self) -> bool {
        self.0.is_none()
    }

    /// Lets the participant change the `events` and the `scans` of the step at `time`. Returns what it wants in the log.
    pub(crate) fn step(
        &mut self,
        time: Micros,
        state: &BodyState,
        solution: Option<&NavSolution>,
        events: &mut Vec<SensorEvent>,
        scans: &mut Vec<Scan>,
    ) -> Result<Vec<LogItem>, Failed> {
        let Some(named) = &mut self.0 else {
            return Ok(Vec::new());
        };
        let name = named.name;
        let mut records = Vec::new();
        let mut step = Step {
            time,
            state,
            solution,
            ranking: None,
            events,
            scans,
            records: &mut records,
        };
        let done = named.participant.step(&mut step);
        named.ranking = step.ranking;
        done.map_err(|cause| Failed { name, cause })?;
        let mut items = items(name, time, records)?;
        items.extend(named.ranking.as_ref().map(|ranking| order(name, time, ranking)));
        Ok(items)
    }

    /// [`step`](Self::step) for an autopilot that navigates up to the sample of the IMU. So that has to be the last of the `events`, and
    /// the others keep their order.
    pub(crate) fn step_to_imu(
        &mut self,
        time: Micros,
        state: &BodyState,
        solution: Option<&NavSolution>,
        events: &mut Vec<SensorEvent>,
    ) -> Result<Vec<LogItem>, Failed> {
        if self.is_nobody() {
            return Ok(Vec::new());
        }
        let items = self.step(time, state, solution, events, &mut Vec::new())?;
        events.sort_by_key(|event| matches!(event.sample, SensorSample::Imu(_)));
        Ok(items)
    }

    /// The order of the sources of positions that the participant asked for in its last step, once.
    pub(crate) fn take_ranking(&mut self) -> Option<SourceRanking> {
        self.0.as_mut()?.ranking.take()
    }

    /// What the log gets when it begins at `time`.
    pub(crate) fn introduce(&mut self, time: Micros) -> Result<Vec<LogItem>, Failed> {
        let Some(Named { name, participant, .. }) = &mut self.0 else {
            return Ok(Vec::new());
        };
        let records = participant.introduce().map_err(|cause| Failed { name, cause })?;
        items(name, time, records)
    }

    pub(crate) fn summary(&self) -> Option<(&'static str, ExtensionSummary)> {
        let Named { name, participant, .. } = self.0.as_ref()?;
        Some((name, participant.summary()?))
    }
}

fn items(extension: &'static str, time: Micros, records: Vec<Record>) -> Result<Vec<LogItem>, Failed> {
    let item = |record: Record| {
        record.check().map_err(|refusal| Failed {
            name: extension,
            cause: refusal.into(),
        })?;
        Ok(LogItem::Extra {
            name: format!("{extension}/{}", record.name),
            time,
            fields: record.fields,
        })
    };
    records.into_iter().map(item).collect()
}

/// What the log has of an order of the sources of positions, on the channel `/extra/<name of the extension>/ranking`. Without it,
/// nobody who reads the log later could tell why the estimator passed over fixes that are in it.
fn order(extension: &str, time: Micros, ranking: &SourceRanking) -> LogItem {
    let best_first: Vec<Value> = ranking.named().map(|source| source.to_string().into()).collect();
    LogItem::Extra {
        name: format!("{extension}/{RANKING_RECORD}"),
        time,
        fields: Map::from_iter([
            ("best_first".into(), best_first.into()),
            ("others_count".into(), ranking.allows_others().into()),
        ]),
    }
}
