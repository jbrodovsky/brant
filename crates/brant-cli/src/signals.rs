//! What the log has about the control loops, for a program that shows them as a block diagram while the vehicle runs.
//!
//! Only a run with `[signals]` in its config has this, and does the same as one without. There are two kinds of
//! records, each a [`LogItem::Extra`], which a replay passes over:
//!
//! - `/extra/loops`, once at the start: which control loops there are, and [how each is wired](LoopRecord).
//! - `/extra/signals`, at the rate in the config: what was on the wires of each when it last ran.
//!
//! `docs/reference/signals.md` describes their fields.

mod of_config;
mod value;

use brant_flight::ControlLoop;
use brant_flight::brant_blocks::{Drawing, NodeKind};
pub use of_config::{LoopsError, loops_of};
use serde::Serialize;
use serde_json::{Map, Value, json};
use strapdown::Micros;
use strapdown_cli::log::LogItem;

use crate::config::SignalsConfig;

/// The name of the records with the control loops.
pub const LOOPS: &str = "loops";
/// The name of the records with their signals.
pub const SIGNALS: &str = "signals";
/// The version of the fields of both.
pub const VERSION: u32 = 1;

/// One control loop, as `/extra/loops` has it.
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct LoopRecord {
    /// What it does, such as `attitude`. That of a loop inside of another one begins with the name of that one, as in
    /// `motion.energy`, where `energy` is the block that it is.
    pub name: &'static str,
    /// How it is wired, or `None` if it isn't a diagram yet.
    pub diagram: Option<DiagramRecord>,
}

impl LoopRecord {
    /// What `brant diagram` prints about it.
    pub fn summary(&self) -> String {
        let Self { name, diagram } = self;
        diagram.as_ref().map_or_else(
            || format!("{name}: not a diagram"),
            |diagram| {
                let (blocks, wires) = (diagram.nodes.len(), diagram.wires.len());
                format!("{name}: `{}` with {blocks} nodes and {wires} wires", diagram.name)
            },
        )
    }
}

/// How a control loop is wired. The names are those that `brant diagram` gives.
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct DiagramRecord {
    /// What the diagram is called in the code.
    pub name: &'static str,
    /// The rates that are slower than that of the loop.
    pub rates: Vec<RateRecord>,
    /// All that is between the wires.
    pub nodes: Vec<NodeRecord>,
    /// The wires.
    pub wires: Vec<WireRecord>,
}

/// A rate of a diagram.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
pub struct RateRecord {
    /// What it is called.
    pub name: &'static str,
    /// How many steps of the loop there are from one run to the next.
    pub every: u32,
}

/// A node of a diagram.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
pub struct NodeRecord {
    /// What it is called, which is also the name of its signal.
    pub name: &'static str,
    /// `input`, `output`, `constant`, `parameter`, `block`, `state` or `function`.
    pub kind: &'static str,
    /// Its type, the value of a constant, or the function that is called.
    pub detail: &'static str,
    /// The name of its rate, or `None` if it runs in every step.
    pub rate: Option<&'static str>,
}

/// A wire from one node to another.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
pub struct WireRecord {
    /// The node that it starts at.
    pub from: &'static str,
    /// The part of the signal that it takes, such as `position.x`. Empty for all of it.
    pub part: &'static str,
    /// The node that it ends at.
    pub to: &'static str,
    /// The port of that. Empty if it has only one.
    pub port: &'static str,
    /// `hold`, `sample` or `keep`, if it goes from one rate to another.
    pub transition: Option<&'static str>,
}

impl From<ControlLoop<'_>> for LoopRecord {
    fn from(shown: ControlLoop<'_>) -> Self {
        Self {
            name: shown.name,
            diagram: shown.diagram.map(|diagram| diagram.drawing().into()),
        }
    }
}

impl From<&'static Drawing> for DiagramRecord {
    fn from(drawing: &'static Drawing) -> Self {
        let rates = drawing.rates.iter().map(|rate| RateRecord {
            name: rate.name,
            every: rate.every,
        });
        let nodes = drawing.nodes.iter().map(|node| NodeRecord {
            name: node.name,
            kind: kind_name(node.kind),
            detail: node.detail,
            rate: node.rate,
        });
        let wires = drawing.wires.iter().map(|wire| WireRecord {
            from: wire.from,
            part: wire.part,
            to: wire.to,
            port: wire.port,
            transition: wire.transition,
        });
        Self {
            name: drawing.name,
            rates: rates.collect(),
            nodes: nodes.collect(),
            wires: wires.collect(),
        }
    }
}

const fn kind_name(kind: NodeKind) -> &'static str {
    match kind {
        NodeKind::Input => "input",
        NodeKind::Output => "output",
        NodeKind::Constant => "constant",
        NodeKind::Parameter => "parameter",
        NodeKind::Block => "block",
        NodeKind::State => "state",
        NodeKind::Function => "function",
    }
}

/// Makes the records of a run.
#[derive(Clone, Copy, Debug)]
pub(crate) struct SignalRecorder {
    interval: Micros,
    /// When the next signals are due, or `None` before the first ones.
    due: Option<Micros>,
}

impl SignalRecorder {
    /// `None` for a run without `[signals]`. For a rate that can't be used, the error says so.
    pub(crate) fn new(config: Option<&SignalsConfig>) -> Result<Option<Self>, &'static str> {
        let Some(config) = config else {
            return Ok(None);
        };
        let interval = config.interval().ok_or("rate_hz: it must be more than zero")?;
        Ok(Some(Self { interval, due: None }))
    }

    /// The records for a step at the time `now`. `look` goes through the control loops of the vehicle, as
    /// [`Commander::each_loop`](brant_flight::Commander::each_loop) does.
    pub(crate) fn step(&mut self, now: Micros, look: impl Fn(&mut dyn FnMut(ControlLoop<'_>))) -> Vec<LogItem> {
        let mut items = Vec::new();
        let due = self.due.unwrap_or_else(|| {
            items.push(loops_item(now, &look));
            now
        });
        if now >= due {
            items.push(signals_item(now, &look));
            let after = |time: Micros| Micros(time.0.saturating_add(self.interval.0));
            // After a hole in the time, it goes on from here.
            self.due = Some(
                Some(after(due))
                    .filter(|next| *next > now)
                    .unwrap_or_else(|| after(now)),
            );
        }
        items
    }
}

/// The fields of `/extra/loops` for these `loops`, but for its time.
pub fn loops_fields(loops: &[LoopRecord]) -> Map<String, Value> {
    fields(json!(loops))
}

fn loops_item(time: Micros, look: impl Fn(&mut dyn FnMut(ControlLoop<'_>))) -> LogItem {
    let mut loops = Vec::new();
    look(&mut |shown| loops.push(LoopRecord::from(shown)));
    item(LOOPS, time, json!(loops))
}

fn signals_item(time: Micros, look: impl Fn(&mut dyn FnMut(ControlLoop<'_>))) -> LogItem {
    let mut loops = Map::new();
    look(&mut |shown| {
        let mut signals = Map::new();
        if let Some(diagram) = shown.diagram {
            diagram.each_signal(&mut |name, signal| {
                signals.insert(name.to_owned(), value::value_of(signal));
            });
        }
        if !signals.is_empty() {
            loops.insert(shown.name.to_owned(), Value::Object(signals));
        }
    });
    item(SIGNALS, time, Value::Object(loops))
}

fn item(name: &str, time: Micros, loops: Value) -> LogItem {
    LogItem::Extra {
        name: name.to_owned(),
        time,
        fields: fields(loops),
    }
}

fn fields(loops: Value) -> Map<String, Value> {
    let fields = [("version".to_owned(), VERSION.into()), ("loops".to_owned(), loops)];
    fields.into_iter().collect()
}

#[cfg(test)]
mod tests {
    use brant_flight::ControlLoop;
    use brant_flight::brant_blocks::elements::Limit;
    use brant_flight::brant_blocks::{Block, diagram};
    use serde_json::{Value, json};
    use strapdown::Micros;
    use strapdown_cli::log::LogItem;

    use super::SignalRecorder;
    use crate::config::SignalsConfig;

    diagram! {
        struct Example {
            rate slow = every 2;
            input wanted: [f64; 2];
            output given: f64;
            function first: left(both: [f64; 2]) -> f64;
            block limit: Limit<f64> @ slow;
            wire wanted -> first -> sample -> limit -> hold -> given;
        }
    }

    const fn left(both: [f64; 2]) -> f64 {
        let [left, _] = both;
        left
    }

    /// The time, the name and the fields of each record.
    fn read(items: Vec<LogItem>) -> Vec<(u64, String, Value)> {
        let read = |item| match item {
            LogItem::Extra { name, time, fields } => (time.0, name, Value::Object(fields)),
            other => panic!("{other:?}"),
        };
        items.into_iter().map(read).collect()
    }

    fn recorder(rate_hz: f64) -> SignalRecorder {
        SignalRecorder::new(Some(&SignalsConfig { rate_hz })).unwrap().unwrap()
    }

    #[test]
    fn a_run_without_the_section_records_nothing_and_a_bad_rate_is_refused() {
        assert!(SignalRecorder::new(None).unwrap().is_none());
        for rate_hz in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            SignalRecorder::new(Some(&SignalsConfig { rate_hz })).unwrap_err();
        }
    }

    #[test]
    fn the_records_say_how_the_loops_are_wired_and_what_is_on_their_wires() {
        let mut example = Example::new(ExampleBlocks {
            limit: Limit::new(-1.0, 1.0).unwrap(),
        });
        example.step([5.0, 6.0], 0.01).unwrap();
        let items = recorder(10.0).step(Micros(7), |see| {
            see(ControlLoop::drawn("speed", &example));
            see(ControlLoop::undrawn("allocation"));
        });
        let node = |name: &str, kind: &str, detail: &str, rate: Option<&str>| json!({"name": name, "kind": kind, "detail": detail, "rate": rate});
        let wire = |from: &str, to: &str, transition: Option<&str>| json!({"from": from, "part": "", "to": to, "port": "", "transition": transition});
        let loops = json!({
            "version": 1,
            "loops": [
                {
                    "name": "speed",
                    "diagram": {
                        "name": "Example",
                        "rates": [{"name": "slow", "every": 2}],
                        "nodes": [
                            node("wanted", "input", "[f64; 2]", None),
                            node("given", "output", "f64", None),
                            node("first", "function", "left", None),
                            node("limit", "block", "Limit", Some("slow")),
                        ],
                        "wires": [
                            wire("wanted", "first", None),
                            wire("first", "limit", Some("sample")),
                            wire("limit", "given", Some("hold")),
                        ],
                    },
                },
                {"name": "allocation", "diagram": null},
            ],
        });
        let signals = json!({
            "version": 1,
            "loops": {"speed": {"wanted": [5.0, 6.0], "first": 5.0, "limit": 1.0}},
        });
        let expected = [(7, "loops".to_owned(), loops), (7, "signals".to_owned(), signals)];
        assert_eq!(read(items), expected);
    }

    #[test]
    fn the_signals_come_at_their_rate_and_the_loops_only_once() {
        let mut recorder = recorder(100.0);
        let mut times = Vec::new();
        // The steps are 4 ms long, but for a hole.
        for step in (0..10).chain(100..105) {
            let items = recorder.step(Micros(1000 + 4000 * step), |_| {});
            times.extend(read(items).into_iter().map(|(time, name, _)| (time, name)));
        }
        let signals = [1000, 13000, 21000, 33000, 401_000, 413_000];
        let loops = times.iter().filter(|(_, name)| name == "loops").count();
        assert_eq!((loops, times.first().unwrap().1.as_str()), (1, "loops"));
        let found: Vec<_> = times
            .iter()
            .filter(|(_, name)| name == "signals")
            .map(|(time, _)| *time)
            .collect();
        assert_eq!(found, signals);
    }
}
