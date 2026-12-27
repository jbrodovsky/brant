//! Refuses to build without the compiler flag of `.cargo/config.toml` that the failsafes need, since nothing else would
//! show that it is missing.

#[path = "build/config_schema.rs"]
mod config_schema;

use std::env;
use std::process::ExitCode;

/// Without it, Rust 1.99 and later compile some comparisons of enums wrongly.
const NEEDED: &str = "-enable-dfa-jump-thread=false";

fn main() -> ExitCode {
    println!("cargo::rerun-if-changed=build.rs");
    let flags = env::var("CARGO_ENCODED_RUSTFLAGS").unwrap_or_default();
    if flags.contains(NEEDED) {
        if env::var_os("CARGO_FEATURE_CONFIG_REFERENCE").is_some()
            && let Err(error) = config_schema::generate()
        {
            println!("cargo::error={error}");
            return ExitCode::FAILURE;
        }
        return ExitCode::SUCCESS;
    }
    println!(
        "cargo::error=LLVM's flag `{NEEDED}` is missing, and the failsafes need it. Install from the root of a clone of \
         the repository, with `cargo install --locked --path crates/brant-cli` and no RUSTFLAGS environment variable set"
    );
    ExitCode::FAILURE
}
