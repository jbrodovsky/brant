//! Refuses to build without the flags of `.cargo/config.toml`, since nothing else would show that they are missing.

use std::env;
use std::process::ExitCode;

fn main() -> ExitCode {
    println!("cargo::rerun-if-changed=build.rs");
    let flags = env::var("CARGO_ENCODED_RUSTFLAGS").unwrap_or_default();
    let is_bare_metal = env::var("CARGO_CFG_TARGET_OS").is_ok_and(|system| system == "none");
    let needed = [
        ("llvm-args=-enable-dfa-jump-thread=false", true),
        ("target-cpu=cortex-m7", is_bare_metal),
    ];
    for (flag, is_needed) in needed {
        if is_needed && !flags.contains(flag) {
            println!(
                "cargo::error=the compiler flag `{flag}` is missing. It is in .cargo/config.toml, which counts only if \
                 cargo runs in this project and no RUSTFLAGS environment variable is set"
            );
            return ExitCode::FAILURE;
        }
    }
    ExitCode::SUCCESS
}
