//! Refuses to build without the compiler flag of `.cargo/config.toml` that the failsafes need, since nothing else would
//! show that it is missing.

use std::env;
use std::process::ExitCode;

/// Without it, Rust 1.99 and later compile some comparisons of enums wrongly.
const NEEDED: &str = "llvm-args=-enable-dfa-jump-thread=false";

fn main() -> ExitCode {
    println!("cargo::rerun-if-changed=build.rs");
    let flags = env::var("CARGO_ENCODED_RUSTFLAGS").unwrap_or_default();
    if flags.contains(NEEDED) {
        return ExitCode::SUCCESS;
    }
    println!(
        "cargo::error=the compiler flag `{NEEDED}` is missing, and the failsafes need it. Install from a clone of the \
         repository, with `cargo install --locked --path crates/brant-cli` and no RUSTFLAGS environment variable set"
    );
    ExitCode::FAILURE
}
