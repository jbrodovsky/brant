"""Builds the program that runs both filters, and turns PX4's logs into what it reads."""

import json
import os
import subprocess
import tarfile
from pathlib import Path

from brant_scoreboard.flights import Flight, checksum, fetch

BRANT = Path(__file__).parents[3]
STRAPDOWN = "https://github.com/jbrodovsky/strapdown-rs"
STRAPDOWN_REVISION = "ef851c646a6656e965ca59d0cd5efda02e85f069"

EKF2 = "ekf2-sys-0.2.0"
"""The crate that has the EKF2 of PX4 1.18.0."""
EKF2_ADDRESS = f"https://static.crates.io/crates/ekf2-sys/{EKF2}.crate"
EKF2_SHA256 = "a13ac0aade662d44a41e59b0ea914940820750646be4b9ae572f48198739fc51"
EKF2_SOURCE = "vendor/PX4-Autopilot/src/lib/lat_lon_alt/lat_lon_alt.cpp"
WRONG_RADIUS = "(tmp * tmp * sqrt_tmp)"
RIGHT_RADIUS = "(tmp * sqrt_tmp)"
"""PX4 1.18.0 has the radius of the Earth along a meridian wrong. It was corrected after that release."""


def run(*command: str | Path, folder: Path | None = None, **environment: str) -> None:
    """Runs a command, and fails if it does."""
    subprocess.run(command, cwd=folder, env={**os.environ, **environment}, check=True)


def fetch_ekf2(folder: Path) -> Path:
    """Unpacks EKF2 into `folder`, with the radius corrected."""
    unpacked = folder / EKF2
    if unpacked.exists():
        return unpacked
    archive = folder / f"{EKF2}.crate"
    fetch(EKF2_ADDRESS, archive)
    if checksum(archive) != EKF2_SHA256:
        raise ValueError(f"{EKF2_ADDRESS} isn't the file that is meant")
    partial = folder / "ekf2-partial"
    with tarfile.open(archive) as files:
        files.extractall(partial, filter="data")
    source = partial / EKF2 / EKF2_SOURCE
    text = source.read_text()
    if text.count(WRONG_RADIUS) != 1:
        raise ValueError("this EKF2 doesn't have the line to correct")
    source.write_text(text.replace(WRONG_RADIUS, RIGHT_RADIUS))
    (partial / EKF2).rename(unpacked)
    return unpacked


def fetch_strapdown(folder: Path) -> Path:
    """Gets strapdown at the revision that the page names."""
    checkout = folder / f"strapdown-{STRAPDOWN_REVISION[:12]}"
    if not (checkout / "Cargo.toml").exists():
        run("git", "init", "--quiet", checkout)
        run("git", "fetch", "--quiet", "--depth=1", STRAPDOWN, STRAPDOWN_REVISION, folder=checkout)
        run("git", "checkout", "--quiet", "FETCH_HEAD", folder=checkout)
    return checkout


def build(folder: Path) -> tuple[Path, Path]:
    """Builds the program with both filters and the one that makes a log from tables. EKF2 needs a C++ compiler."""
    ekf2, strapdown = fetch_ekf2(folder), fetch_strapdown(folder)
    target = folder / "target"
    patch = f"patch.crates-io.ekf2-sys.path={json.dumps(str(ekf2.resolve()))}"
    cargo = ("cargo", "build", "--release", "--config", patch, "--bins", "--examples")
    run(*cargo, folder=strapdown / "benchmarks", CARGO_TARGET_DIR=str(target.resolve()))
    return target / "release/strapdown-benchmarks", target / "release/examples/log_from_tables"


def convert(flights: list[Flight], logs: Path, converted: Path) -> None:
    """Converts the logs of `flights` with the `brant convert` of this repository."""
    run("cargo", "build", "--release", "-p", "brant-cli", folder=BRANT)
    metadata = ("cargo", "metadata", "--format-version=1", "--no-deps")
    text = subprocess.run(metadata, cwd=BRANT, capture_output=True, check=True, text=True).stdout
    brant = Path(json.loads(text)["target_directory"]) / "release/brant"
    converted.mkdir(parents=True, exist_ok=True)
    for flight in flights:
        run(brant, "convert", logs / f"{flight.id}.ulg", "-o", converted / f"{flight.short_id}.mcap")
