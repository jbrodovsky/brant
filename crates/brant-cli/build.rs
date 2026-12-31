//! Refuses to build without the compiler flag of `.cargo/config.toml` that the failsafes need, since nothing else would
//! show that it is missing.

#[path = "build/config_schema.rs"]
mod config_schema;

use std::path::{Path, PathBuf};
use std::process::{Command, ExitCode};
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

/// What `git` says in the folder of this crate. `None` if it isn't in a clone, as that from crates.io, or if there is no `git`.
fn git(arguments: &[&str]) -> Option<String> {
    let folder = env::var_os("CARGO_MANIFEST_DIR")?;
    let done = Command::new("git")
        .arg("-C")
        .arg(folder)
        .args(arguments)
        .output()
        .ok()?;
    let said = done.status.success().then_some(done.stdout)?;
    Some(String::from_utf8(said).ok()?.trim().to_owned())
}

/// Says from which commit this is built, for `brant source`. It is empty if nobody knows, or if a file of the clone was changed.
fn tell_commit() {
    // Each commit, and each change of the branch, adds a line there.
    if let Some(history) = git(&["rev-parse", "--path-format=absolute", "--git-path", "logs/HEAD"])
        && PathBuf::from(&history).is_file()
    {
        println!("cargo::rerun-if-changed={history}");
    }
    // Nor is it that commit any more once somebody changes the code of a crate.
    let crates = env::var_os("CARGO_MANIFEST_DIR").map(|own| Path::new(&own).join(".."));
    let crates = crates.and_then(|crates| fs::read_dir(crates).ok());
    for one in crates.into_iter().flatten().flatten() {
        let source = one.path().join("src");
        if source.is_dir() {
            println!("cargo::rerun-if-changed={}", source.display());
        }
    }
    let is_unchanged =
        git(&["status", "--porcelain", "--untracked-files=no"]).is_some_and(|changes| changes.is_empty());
    let commit = git(&["rev-parse", "HEAD"]).filter(|_| is_unchanged);
    println!("cargo::rustc-env=BRANT_COMMIT={}", commit.unwrap_or_default());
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
        "cargo::error=LLVM's flag `{NEEDED}` is missing, and the failsafes need it. Install from the root of a clone of \
         the repository, with `cargo install --locked --path crates/brant-cli` and no RUSTFLAGS environment variable set"
    );
    ExitCode::FAILURE
}
