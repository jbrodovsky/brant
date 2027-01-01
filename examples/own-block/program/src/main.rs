//! `brant` with a block of states of its own, `[estimator.blocks.range_offset]`, and with simulated beacons, `[beacons]`.

use std::process::ExitCode;

use own_block::Beacons;

fn main() -> ExitCode {
    brant_cli::cli::run(Some(&Beacons))
}
