//! Drives a robot through simulated rooms, by a program that it talks to. `scoreboard/` runs it to compare Brant with others.
//!
//! ```bash
//! cargo run --release -p brant --features world --example rooms -- simulate <course> <out> <program and its arguments>
//! cargo run --release -p brant --features world --example rooms -- drive <out>
//! ```
//!
//! `simulate` starts the program, gives it `out` as its last argument, and simulates the robot at the pace of a clock on the wall, as a
//! program for a real robot expects. `drive` is Brant as such a program. The two talk in lines of text, which [`talk`] describes.
//!
//! The course says in each line `seed` and a number, `box` and its south-west and north-east corners, or `goal` and its place, all north
//! and east in metres. The rooms are those of the office. `out` gets the map that the program has, `map.yaml`, then `goals.csv`, with
//! how it went, and `way.csv`, with where the robot truly was.

mod drive;
mod simulate;
mod talk;

use std::error::Error;
use std::ffi::OsString;
use std::path::Path;

type Result<T> = std::result::Result<T, Box<dyn Error>>;

fn main() -> Result<()> {
    let arguments: Vec<OsString> = std::env::args_os().skip(1).collect();
    match arguments.as_slice() {
        [verb, out] if verb == "drive" => drive::drive(Path::new(out)),
        [verb, course, out, program, more @ ..] if verb == "simulate" => {
            simulate::simulate(Path::new(course), Path::new(out), program, more)
        }
        _ => Err("either `simulate <course> <out> <program>...` or `drive <out>`".into()),
    }
}
