//! Writes a made-up PX4 log of a flight on which GNSS is 60 m off for 10 s, to try `brant doctor` on.

use std::io::{Write, stdout};
use std::path::PathBuf;

use brant_examples::ExampleResult;
use brant_examples::logs::{Fault, px4_log};

fn main() -> ExampleResult {
    let named = std::env::args().skip(1).find(|argument| !argument.starts_with("--"));
    let path = named.map_or_else(|| PathBuf::from("target/gnss-jump.ulg"), PathBuf::from);
    std::fs::write(&path, px4_log(Fault::GnssJump, 1))?;
    writeln!(stdout().lock(), "{}", path.display())?;
    Ok(())
}
