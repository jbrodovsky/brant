//! Flies the mission of which a record is in `mission.bin`, and writes what came of each step to `answers.bin`. Both are files of
//! the computer at the other end of the debug probe, in the folder in which the probe's program runs.
//!
//! Built for a desktop computer, it is the other half: it flies the mission in the simulator, has the chip fly on the same, and compares
//! the two. `just chip-test` builds and runs both.

#![cfg_attr(target_os = "none", no_std)]
#![cfg_attr(target_os = "none", no_main)]

#[cfg(target_os = "none")]
mod chip {
    use brant::board::{Answer, ProgramError, Read, Write, run};
    #[cfg(not(feature = "emulator"))]
    use cortex_m::peripheral::DWT;
    use cortex_m::peripheral::Peripherals;
    #[cfg(feature = "emulator")]
    use cortex_m::peripheral::SYST;
    use cortex_m::peripheral::scb::Exception;
    #[cfg(feature = "emulator")]
    use cortex_m::peripheral::syst::SystClkSource;
    use cortex_m_rt::{entry, exception};
    use semihosting::fs::File;
    use semihosting::io::{Read as _, Write as _};
    use semihosting::{eprintln, process};

    /// How many bytes go over the probe at once. Each time takes much longer than the bytes themselves.
    const BLOCK: usize = 8192;

    #[entry]
    fn main() -> ! {
        match fly() {
            Ok(()) => process::exit(0),
            Err(error) => {
                eprintln!("{error}");
                process::exit(1)
            }
        }
    }

    /// Without these, a program that reads from nowhere or has too small a stack would stand still for ever.
    #[exception]
    fn MemoryManagement() -> ! {
        fail("it used memory that isn't there")
    }

    #[exception]
    fn BusFault() -> ! {
        fail("it used memory that isn't there")
    }

    #[exception]
    fn UsageFault() -> ! {
        fail("it came to an instruction that isn't one")
    }

    fn fail(why: &str) -> ! {
        eprintln!("the program failed: {why}");
        process::exit(1)
    }

    fn fly() -> Result<(), ProgramError> {
        let mut parts = Peripherals::take().ok_or(ProgramError::Reading)?;
        for fault in [Exception::MemoryManagement, Exception::BusFault, Exception::UsageFault] {
            parts.SCB.enable(fault);
        }
        let mut clock = Clock::start(parts);
        let mut record = Record::open()?;
        let mut answers = Answers::create()?;
        run(&mut record, &mut answers, &mut |step| clock.time(step))?;
        answers.flush()
    }

    /// Counts the cycles of the processor. QEMU has no such counter, so there it is the timer, which QEMU moves on with each
    /// instruction.
    struct Clock {
        #[cfg(feature = "emulator")]
        _timer: SYST,
    }

    impl Clock {
        #[cfg(feature = "emulator")]
        fn start(parts: Peripherals) -> Self {
            let mut timer = parts.SYST;
            timer.set_clock_source(SystClkSource::Core);
            timer.set_reload(0x00ff_ffff);
            timer.clear_current();
            timer.enable_counter();
            Self { _timer: timer }
        }

        #[cfg(not(feature = "emulator"))]
        fn start(mut parts: Peripherals) -> Self {
            parts.SCB.enable_icache();
            parts.SCB.enable_dcache(&mut parts.CPUID);
            parts.DCB.enable_trace();
            DWT::unlock();
            parts.DWT.enable_cycle_counter();
            Self {}
        }

        /// How long `step` takes. The timer counts down and has 24 bits.
        #[cfg(feature = "emulator")]
        fn time(&mut self, step: &mut dyn FnMut()) -> u32 {
            let before = SYST::get_current();
            step();
            before.wrapping_sub(SYST::get_current()) & 0x00ff_ffff
        }

        #[cfg(not(feature = "emulator"))]
        fn time(&mut self, step: &mut dyn FnMut()) -> u32 {
            let before = DWT::cycle_count();
            step();
            DWT::cycle_count().wrapping_sub(before)
        }
    }

    /// The record of the mission, read block by block.
    struct Record {
        file: File,
        block: [u8; BLOCK],
        at: usize,
        end: usize,
    }

    impl Record {
        fn open() -> Result<Self, ProgramError> {
            Ok(Self {
                file: File::open(c"mission.bin").map_err(|_| ProgramError::Reading)?,
                block: [0; BLOCK],
                at: 0,
                end: 0,
            })
        }

        /// The next byte, or `None` if there is no more.
        fn next(&mut self) -> Result<Option<u8>, ProgramError> {
            if self.at >= self.end {
                self.end = self.file.read(&mut self.block).map_err(|_| ProgramError::Reading)?;
                self.at = 0;
            }
            let byte = self.block.get(..self.end).and_then(|block| block.get(self.at)).copied();
            self.at = self.at.saturating_add(1);
            Ok(byte)
        }
    }

    impl Read for Record {
        fn fill(&mut self, buffer: &mut [u8]) -> Result<bool, ProgramError> {
            for (number, place) in buffer.iter_mut().enumerate() {
                match self.next()? {
                    Some(byte) => *place = byte,
                    None if number == 0 => return Ok(false),
                    None => return Err(ProgramError::Record),
                }
            }
            Ok(true)
        }
    }

    /// The answers, written block by block.
    struct Answers {
        file: File,
        block: [u8; BLOCK],
        end: usize,
    }

    impl Answers {
        fn create() -> Result<Self, ProgramError> {
            Ok(Self {
                file: File::create(c"answers.bin").map_err(|_| ProgramError::Writing)?,
                block: [0; BLOCK],
                end: 0,
            })
        }

        fn flush(&mut self) -> Result<(), ProgramError> {
            let bytes = self.block.get(..self.end).ok_or(ProgramError::Writing)?;
            self.file.write_all(bytes).map_err(|_| ProgramError::Writing)?;
            self.end = 0;
            Ok(())
        }
    }

    impl Write for Answers {
        fn answer(&mut self, answer: &Answer) -> Result<(), ProgramError> {
            if self.end.saturating_add(Answer::BYTES) > BLOCK {
                self.flush()?;
            }
            let end = self.end.saturating_add(Answer::BYTES);
            let place = self.block.get_mut(self.end..end).ok_or(ProgramError::Writing)?;
            place.copy_from_slice(&answer.to_bytes());
            self.end = end;
            Ok(())
        }
    }
}

#[cfg(not(target_os = "none"))]
mod desktop;

#[cfg(not(target_os = "none"))]
use std::{
    error::Error,
    io::{self, Write as _},
    path::PathBuf,
    process::ExitCode,
};

/// Fly a mission in the simulator and again on a microcontroller, or an emulated one, and say where the two first differ.
///
/// The config is one of `brant fly`, with a mission file or a planned route. This computer flies it first and keeps all that the
/// autopilot was given. Then the chip flies on the same. After each step, 48 numbers have to have the same bits: what the autopilot is
/// doing, the actuators, and where the vehicle is and how sure the estimator is of that. It also says which step took the processor
/// the longest.
///
/// The files of both flights are in `target/chip-test`, whatever the config says. The exit code is 1 if there is a difference.
#[cfg(not(target_os = "none"))]
#[derive(Debug, clap::Parser)]
#[command(name = "chip-test")]
struct Options {
    /// The TOML config file of the flight. Paths in it are relative to the folder in which this runs.
    config: PathBuf,
    /// The program for the chip: the ELF file that cargo makes of this crate for the chip.
    #[arg(long, value_name = "FILE")]
    program: PathBuf,
    /// The command that runs a program on a board and lets it read and write files here. It runs in the folder of the flight, and the
    /// program's path is added at its end. Without it, the program runs in QEMU.
    #[arg(last = true, value_name = "COMMAND")]
    runner: Vec<String>,
}

#[cfg(not(target_os = "none"))]
fn main() -> io::Result<ExitCode> {
    match fly_on_both(&<Options as clap::Parser>::parse()) {
        Ok(code) => Ok(code),
        Err(error) => writeln!(io::stderr(), "error: {error}").map(|()| ExitCode::FAILURE),
    }
}

#[cfg(not(target_os = "none"))]
fn fly_on_both(options: &Options) -> Result<ExitCode, Box<dyn Error>> {
    let (mut config, warning) = brant_cli::config::FlightConfig::read_in(&options.config, None)?;
    if let Some(warning) = warning {
        writeln!(io::stderr(), "warning: {warning}")?;
    }
    config.output.folder = PathBuf::from("target/chip-test").join(options.config.file_stem().unwrap_or_default());
    let runner = desktop::Runner {
        program: &options.program,
        command: &options.runner,
    };
    let comparison = desktop::compare(&config, &runner)?;
    write!(io::stdout(), "{comparison}")?;
    Ok(if comparison.is_same() {
        ExitCode::SUCCESS
    } else {
        ExitCode::FAILURE
    })
}
