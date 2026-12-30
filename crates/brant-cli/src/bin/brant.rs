//! The `brant` command-line tool.

use std::process::ExitCode;

fn main() -> ExitCode {
    brant_cli::cli::run(None)
}
