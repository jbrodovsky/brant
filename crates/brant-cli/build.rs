//! Refuses to build without the compiler flag of `.cargo/config.toml` that the failsafes need, since nothing else would
//! show that it is missing.

#[path = "build/commit.rs"]
mod commit;
#[path = "build/config_schema.rs"]
mod config_schema;

use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::{env, fs, io};

/// Without it, Rust 1.99 and later compile some comparisons of enums wrongly.
const NEEDED: &str = "-enable-dfa-jump-thread=false";

/// Copies the `Cargo.lock` of the workspace, or that of a package, to where `brant doctor settings` has it from.
fn copy_lock_file() -> io::Result<()> {
    let folder = |variable| env::var_os(variable).ok_or_else(|| io::Error::other(format!("{variable} isn't set")));
    let own = folder("CARGO_MANIFEST_DIR")?;
    let places = [
        Path::new(&own).join("Cargo.lock"),
        Path::new(&own).join("../../Cargo.lock"),
    ];
    let lock_file = places
        .iter()
        .find(|place| place.is_file())
        .ok_or(io::ErrorKind::NotFound)?;
    println!("cargo::rerun-if-changed={}", lock_file.display());
    fs::copy(lock_file, Path::new(&folder("OUT_DIR")?).join("Cargo.lock")).map(|_| ())
}

/// Says from which commit this is built, for `brant source`. It is empty if nobody knows, or if a part of the program was changed.
fn tell_commit() {
    let folder = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").unwrap_or_default());
    for file in commit::files(&folder) {
        println!("cargo::rerun-if-changed={}", file.display());
    }
    println!(
        "cargo::rustc-env=BRANT_COMMIT={}",
        commit::commit(&folder).unwrap_or_default()
    );
}

fn main() -> ExitCode {
    println!("cargo::rerun-if-changed=build.rs");
    tell_commit();
    let flags = env::var("CARGO_ENCODED_RUSTFLAGS").unwrap_or_default();
    if flags.contains(NEEDED) {
        if let Err(error) = copy_lock_file() {
            println!("cargo::error=Cargo.lock: {error}");
            return ExitCode::FAILURE;
        }
        if env::var_os("CARGO_FEATURE_CONFIG_REFERENCE").is_some()
            && let Err(error) = config_schema::generate()
        {
            println!("cargo::error={error}");
            return ExitCode::FAILURE;
        }
        return ExitCode::SUCCESS;
    }
    println!(
        "cargo::error=LLVM's flag `{NEEDED}` is missing, and the failsafes need it. Install with \
         `RUSTFLAGS=\"-C llvm-args={NEEDED}\" cargo install --locked brant-cli`, or from the root of a clone with \
         `cargo install --locked --path crates/brant-cli` and no RUSTFLAGS set. `uv tool install brant` needs no compiler"
    );
    ExitCode::FAILURE
}
