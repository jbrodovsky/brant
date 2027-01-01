//! Flies a mission on this computer and again on a microcontroller, and says where the two first differ.
//!
//! Flight code should do the same wherever it runs. [`compare`] flies the mission in the simulator and keeps all that the autopilot
//! was given, such as the measurements of its sensors. The program of the crate `brant-board` then flies on the same, on a board or
//! in an emulator, and sends back what it made of each step: its state, what it set the actuators to, where it thinks the vehicle
//! is and how sure it is of that. Each of these numbers has to have the same bits.

use std::fmt::{self, Display};
use std::fs;
use std::io;
use std::path::{Path, PathBuf};
use std::process::{Command, ExitStatus, Stdio};

use brant::board::{Answer, StepValues};
use serde::Serialize;
use thiserror::Error;

use crate::config::FlightConfig;
use crate::fly::{self, FlightError, Recorded};

/// What the autopilot was given, for the program on the chip.
const MISSION: &str = "mission.bin";
/// What the program on the chip made of it.
const ANSWERS: &str = "answers.bin";
/// The files that [`compare`] adds to the output folder.
pub const FILES: [&str; 2] = [MISSION, ANSWERS];
/// The emulated board: a Cortex-M7 with enough memory. Its time goes on by 1 ns with each instruction.
const EMULATOR: [&str; 9] = [
    "qemu-system-arm",
    "-machine",
    "mps2-an500",
    "-icount",
    "shift=0",
    "-nographic",
    "-semihosting-config",
    "enable=on,target=native",
    "-kernel",
];
/// How many instructions the emulated processor does in a tick of its timer, which runs at 25 MHz.
const INSTRUCTIONS_PER_TICK: u64 = 40;

/// Why a mission couldn't be flown on a board.
#[derive(Debug, Error)]
#[non_exhaustive]
pub enum BoardError {
    /// The flight on this computer didn't come to its end, or can't be flown on a board.
    #[error(transparent)]
    Flight(#[from] FlightError),
    /// A file can't be read or written.
    #[error("{}: {cause}", path.display())]
    File {
        /// Which one.
        path: PathBuf,
        /// What the operating system said.
        cause: io::Error,
    },
    /// What should run the program on the board can't be started.
    #[error("{name}: {cause}. It is needed to fly on the board or in the emulator")]
    Runner {
        /// What it is called.
        name: String,
        /// What the operating system said.
        cause: io::Error,
    },
    /// The program on the board failed.
    #[error("the flight on the board failed: {name} ended with {status}")]
    Failed {
        /// What ran the program.
        name: String,
        /// How it ended.
        status: ExitStatus,
    },
    /// The board answered nothing, or something that isn't an answer.
    #[error("{}: this isn't what the program on the board writes. Is it from the same version of Brant?", .0.display())]
    Answers(PathBuf),
}

/// What runs the program on the board.
#[derive(Clone, Copy, Debug)]
pub struct Runner<'a> {
    /// The ELF file of `brant-board`.
    pub program: &'a Path,
    /// The command that runs it on a board and gives it files of this computer by semihosting, without the program's name, which
    /// comes last. Empty for the emulator.
    pub command: &'a [String],
}

/// Where the two flights first differ.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct Difference {
    /// The step, counted from 1.
    pub step: usize,
    /// When that was, since the start.
    pub time_s: f64,
    /// Which value it is, with its unit.
    pub value: &'static str,
    /// What it is on this computer.
    pub desktop: f64,
    /// What it is on the board.
    pub board: f64,
}

/// The step that took the board the longest while the vehicle was armed. Once it has landed, it has all the time it wants to make
/// itself ready for the next flight.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
pub struct SlowestStep {
    /// The step, counted from 1.
    pub step: usize,
    /// How long it took: processor cycles on a board, and instructions in the emulator, which knows nothing of cycles.
    pub took: u64,
    /// Whether these are instructions.
    pub is_emulated: bool,
}

/// How the flight on the board compares with the one on this computer.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct Comparison {
    /// How many steps the flight on this computer had.
    pub steps: usize,
    /// How many of them the board has flown.
    pub steps_on_board: usize,
    /// How many numbers were compared at each step.
    pub values_per_step: usize,
    /// The time from one step to the next.
    pub step_s: f64,
    /// Where the flights first differ.
    pub difference: Option<Difference>,
    /// The step that took the board the longest.
    pub slowest: SlowestStep,
}

impl Comparison {
    /// Whether the board did the same as this computer, bit by bit, until the end.
    pub const fn is_same(&self) -> bool {
        self.difference.is_none() && self.steps == self.steps_on_board
    }
}

impl Display for Comparison {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        let Self {
            steps,
            steps_on_board,
            values_per_step,
            slowest,
            ..
        } = self;
        match &self.difference {
            None if self.is_same() => writeln!(
                formatter,
                "The same on the board: all {steps} steps, with {values_per_step} numbers each, bit by bit"
            )?,
            None => writeln!(
                formatter,
                "The board has flown {steps_on_board} of {steps} steps. Those are the same, bit by bit"
            )?,
            Some(difference) => {
                let Difference {
                    step,
                    time_s,
                    value,
                    desktop,
                    board,
                } = difference;
                writeln!(
                    formatter,
                    "Not the same on the board, from step {step} on, at {time_s:.3} s: {value}"
                )?;
                writeln!(formatter, "  on this computer  {desktop:?}")?;
                writeln!(formatter, "  on the board      {board:?}")?;
            }
        }
        let unit = if slowest.is_emulated { "instructions" } else { "cycles" };
        writeln!(
            formatter,
            "Slowest step of the flight: {} {unit}, step {}",
            slowest.took, slowest.step
        )?;
        let needed_mhz = slowest.took as f64 / self.step_s / 1e6;
        let needs = if slowest.is_emulated {
            ". At one instruction per cycle, the processor needs"
        } else {
            ", so the processor needs at least"
        };
        writeln!(
            formatter,
            "A step lasts {:.1} ms{needs} {needed_mhz:.0} MHz for it",
            self.step_s * 1e3
        )
    }
}

/// Flies the mission of `config` on this computer, then with the `runner` on a board or in an emulator, and compares the two. The
/// output folder gets what both flew on, and the log of the flight.
///
/// # Errors
///
/// Returns a [`BoardError`] if one of the two can't fly the mission to its end. A difference between them is no error.
pub fn compare(config: &FlightConfig, runner: &Runner<'_>) -> Result<Comparison, BoardError> {
    let program = at(runner.program, fs::canonicalize(runner.program))?;
    let (_, Recorded { record, steps }) = fly::run_on_tape(config)?;
    let folder = &config.output.folder;
    let answers = folder.join(ANSWERS);
    let mission = folder.join(MISSION);
    at(&mission, fs::write(&mission, record))?;
    // The one of an earlier flight could be taken for the answers to this one. Some probes only write to a file that is there.
    at(&answers, fs::write(&answers, []))?;
    fly_on_board(runner.command, &program, folder)?;
    let bytes = at(&answers, fs::read(&answers))?;
    let answered = read_answers(&bytes).ok_or(BoardError::Answers(answers))?;
    judge(&steps, &answered, runner.command.is_empty()).ok_or_else(|| BoardError::Answers(folder.join(ANSWERS)))
}

fn at<T>(path: &Path, result: io::Result<T>) -> Result<T, BoardError> {
    result.map_err(|cause| BoardError::File {
        path: path.to_owned(),
        cause,
    })
}

/// Runs the `program` by this `command`, or in the emulator, where the files of the `folder` are those of the program.
fn fly_on_board(command: &[String], program: &Path, folder: &Path) -> Result<(), BoardError> {
    let emulator = EMULATOR.map(str::to_owned);
    let command = if command.is_empty() { &emulator[..] } else { command };
    let Some((name, arguments)) = command.split_first() else {
        return Ok(());
    };
    // What they say isn't a result.
    let status = Command::new(name)
        .args(arguments)
        .arg(program)
        .current_dir(folder)
        .stdin(Stdio::null())
        .stdout(io::stderr())
        .status();
    let status = status.map_err(|cause| BoardError::Runner {
        name: name.clone(),
        cause,
    })?;
    if status.success() {
        return Ok(());
    }
    Err(BoardError::Failed {
        name: name.clone(),
        status,
    })
}

fn read_answers(bytes: &[u8]) -> Option<Vec<Answer>> {
    let (answers, rest) = bytes.as_chunks::<{ Answer::BYTES }>();
    if !rest.is_empty() {
        return None;
    }
    answers.iter().map(Answer::from_bytes).collect()
}

/// Compares the `steps` of this computer with what the board answered. `None` if there is nothing to compare.
fn judge(steps: &[StepValues], answers: &[Answer], is_emulated: bool) -> Option<Comparison> {
    let scale = if is_emulated { INSTRUCTIONS_PER_TICK } else { 1 };
    let (index, slowest) = answers
        .iter()
        .enumerate()
        .max_by_key(|(_, answer)| (answer.values.is_armed(), answer.ticks))?;
    let [first, second, ..] = steps else { return None };
    Some(Comparison {
        steps: steps.len(),
        steps_on_board: answers.len(),
        values_per_step: brant::board::VALUES,
        step_s: (second.time_us() - first.time_us()) / 1e6,
        difference: first_difference(steps, answers),
        slowest: SlowestStep {
            step: index.saturating_add(1),
            took: u64::from(slowest.ticks).saturating_mul(scale),
            is_emulated,
        },
    })
}

fn first_difference(steps: &[StepValues], answers: &[Answer]) -> Option<Difference> {
    steps
        .iter()
        .zip(answers)
        .enumerate()
        .find_map(|(index, (own, answer))| {
            let (value, desktop, board) = own.first_difference(&answer.values)?;
            Some(Difference {
                step: index.saturating_add(1),
                time_s: own.time_us() / 1e6,
                value,
                desktop,
                board,
            })
        })
}

#[cfg(test)]
mod tests {
    use std::thread;

    use brant::board::{ProgramError, Read, Write, run};

    use super::*;

    struct Record<'a>(&'a [u8]);

    impl Read for Record<'_> {
        fn fill(&mut self, buffer: &mut [u8]) -> Result<bool, ProgramError> {
            if self.0.is_empty() {
                return Ok(false);
            }
            let (bytes, rest) = self.0.split_at_checked(buffer.len()).ok_or(ProgramError::Record)?;
            buffer.copy_from_slice(bytes);
            self.0 = rest;
            Ok(true)
        }
    }

    #[derive(Default)]
    struct Answers(Vec<Answer>);

    impl Write for Answers {
        fn answer(&mut self, answer: &Answer) -> Result<(), ProgramError> {
            self.0.push(*answer);
            Ok(())
        }
    }

    /// The demo `name` with this `change` to its text. If its estimator has no use for a magnetometer, it has none.
    fn demo(name: &str, change: impl FnOnce(String) -> String) -> FlightConfig {
        let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/");
        let text = fs::read_to_string(format!("{root}demo/{name}.toml")).expect("the demo is there");
        let text = change(text.replace("examples/", root));
        let unique = format!("brant_board_{name}_{}_{:?}", std::process::id(), thread::current().id());
        let folder = std::env::temp_dir().join(unique);
        fs::create_dir_all(&folder).expect("there is room for a folder");
        let file = folder.join("flight.toml");
        fs::write(&file, text).expect("there is room for a file");
        let mut config = FlightConfig::read(&file).expect("it is a config");
        config.output.folder = folder;
        if !config.estimator.mag {
            let mut sensors = config.sensors_on_board();
            sensors.mag = None;
            config.sensors = Some(sensors);
        }
        config
    }

    /// Flies the demo on this computer, and then the program of the chip on the same, here too.
    fn fly_twice(name: &str, change: impl FnOnce(String) -> String) -> (Vec<StepValues>, Vec<Answer>) {
        let config = demo(name, change);
        let recorded = fly::run_on_tape(&config).map(|(_, recorded)| recorded);
        fs::remove_dir_all(&config.output.folder).expect("it is there");
        let Recorded { record, steps } = recorded.expect("it comes to its end");
        // The program has megabytes of stack on a chip that goes back in time, and a test has two.
        let answers = thread::scope(|scope| {
            let flying = thread::Builder::new()
                .stack_size(1 << 26)
                .spawn_scoped(scope, || on_the_chip(&record));
            flying.expect("there is room for a thread").join()
        });
        (steps, answers.expect("it doesn't panic"))
    }

    /// What the program of the chip answers to this `record`. Each step takes one tick more than the last.
    fn on_the_chip(record: &[u8]) -> Vec<Answer> {
        let mut answers = Answers::default();
        let mut number = 0;
        let mut ticks = |step: &mut dyn FnMut()| {
            step();
            number = u32::saturating_add(number, 1);
            number
        };
        run(&mut Record(record), &mut answers, &mut ticks).expect("it flies on the same");
        answers.0
    }

    fn assert_same(name: &str, change: impl FnOnce(String) -> String) {
        let (steps, answers) = fly_twice(name, change);
        let comparison = judge(&steps, &answers, false).expect("there are steps");
        assert!(comparison.is_same(), "{comparison}");
        assert!(comparison.steps > 10_000, "{comparison}");
        assert!((comparison.step_s - 0.004).abs() < 1e-12, "{comparison}");
    }

    fn with_estimator(text: &str, key: &str) -> String {
        text.replace("[estimator]\n", &format!("[estimator]\n{key}\n"))
    }

    fn why_refused(name: &str, change: impl FnOnce(String) -> String) -> String {
        let config = demo(name, change);
        let refused = fly::run_on_tape(&config)
            .map(|_| ())
            .expect_err("a board can't fly this");
        fs::remove_dir_all(&config.output.folder).expect("it is there");
        refused.to_string()
    }

    #[test]
    fn the_multirotor_flies_the_same() {
        assert_same("multirotor", |text| text);
    }

    #[test]
    fn the_fixed_wing_flies_the_same() {
        assert_same("fixed-wing", |text| text);
    }

    #[test]
    fn the_other_controller_another_law_and_late_fixes_fly_the_same() {
        assert_same("multirotor", |text| {
            let text = with_estimator(&text, "late_measurements = \"delayed_horizon\"");
            text.replace("kind = \"geometric\"", "kind = \"pid\"")
                .replace("kind = \"vector-field\"", "kind = \"pure-pursuit\"")
        });
    }

    #[test]
    fn a_fixed_wing_without_an_airspeed_sensor_flies_the_same() {
        assert_same("fixed-wing", |text| {
            text.replace("airspeed = true", "airspeed = false")
                .replace("kind = \"vector-field\"", "kind = \"integral-line-of-sight\"")
        });
    }

    #[test]
    fn a_vehicle_that_is_told_its_heading_and_has_other_limits_flies_the_same() {
        assert_same("multirotor", |text| {
            let told = "[start_uncertainty]\nheading_deg = 5\n[arming]\nposition_m = 4\n[failsafe]\nlasting_s = 2\n";
            text.replace("mag = true", "mag = false") + told
        });
    }

    #[test]
    fn the_first_number_that_differs_is_named() {
        let (steps, mut answers) = fly_twice("fixed-wing", |text| text);
        let changed = &mut answers[20_000].values.0;
        // The last bit of the third number of the velocity, and after that much of the next step.
        changed[16] = f64::from_bits(changed[16].to_bits() ^ 1);
        let (desktop, board) = (steps[20_000].0[16], changed[16]);
        answers[20_001].values.0 = [0.0; brant::board::VALUES];
        let comparison = judge(&steps, &answers, false).expect("there are steps");
        let expected = Difference {
            step: 20_001,
            time_s: steps[20_000].time_us() / 1e6,
            value: "velocity z [m/s]",
            desktop,
            board,
        };
        assert_eq!(comparison.difference, Some(expected));
        assert!(!comparison.is_same());
        let text = comparison.to_string();
        assert!(
            text.contains("from step 20001 on") && text.contains(&format!("{board:?}")),
            "{text}"
        );
    }

    #[test]
    fn a_board_that_stops_early_has_not_done_the_same() {
        let (steps, mut answers) = fly_twice("fixed-wing", |text| text);
        answers.truncate(100);
        let comparison = judge(&steps, &answers, true).expect("there are steps");
        assert_eq!((comparison.difference, comparison.is_same()), (None, false));
        assert!(
            comparison.to_string().starts_with("The board has flown 100 of "),
            "{comparison}"
        );
    }

    #[test]
    fn the_slowest_step_is_one_of_the_flight() {
        let (steps, answers) = fly_twice("fixed-wing", |text| text);
        // The vehicle was disarmed at the end.
        let slowest = judge(&steps, &answers, true).expect("there are steps").slowest;
        assert!(answers[slowest.step - 1].values.is_armed());
        assert!(!answers[slowest.step].values.is_armed());
        assert_eq!(slowest.took, slowest.step as u64 * INSTRUCTIONS_PER_TICK);
    }

    #[test]
    fn what_a_board_cannot_fly_is_refused() {
        let ukf = why_refused("multirotor", |text| text.replace("kind = \"ekf\"", "kind = \"ukf\""));
        assert!(ukf.contains("extended Kalman filter"), "{ukf}");
        let unused = why_refused("multirotor", |text| {
            with_estimator(&text, "late_measurements = \"unused\"")
        });
        assert!(unused.contains("late_measurements"), "{unused}");
        let unknown = why_refused("multirotor", |text| text.replace("mag = true", "mag = false"));
        assert!(unknown.contains("heading_search"), "{unknown}");
    }

    #[test]
    fn half_an_answer_is_none() {
        assert!(read_answers(&[0; Answer::BYTES + 1]).is_none());
        assert_eq!(read_answers(&[]).map(|answers| answers.len()), Some(0));
        assert!(judge(&[], &[], true).is_none());
    }
}
