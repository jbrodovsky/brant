//! What `brant board` refuses before it flies.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

/// Where the example has its mission.
const MISSION: &str = "examples/demo/mission.toml";

/// A folder with a config and its mission, and `out` for the results.
fn new_folder(name: &str) -> PathBuf {
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join("board").join(name);
    if folder.exists() {
        fs::remove_dir_all(&folder).unwrap();
    }
    fs::create_dir_all(folder.join("out")).unwrap();
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/");
    let config = fs::read_to_string(format!("{root}demo/multirotor.toml")).unwrap();
    assert!(config.contains(MISSION), "{config}");
    fs::write(folder.join("flight.toml"), config.replace(MISSION, "mission.toml")).unwrap();
    fs::copy(format!("{root}demo/mission.toml"), folder.join("mission.toml")).unwrap();
    folder
}

/// Checks that `brant board` refuses this `program` and summary, and that it leaves all files in `folder` as they were.
fn check_refused(folder: &Path, program: &str, json: &str) {
    let files = ["flight.toml", "mission.toml", program].map(|name| folder.join(name));
    let before = files.each_ref().map(|file| fs::read(file).unwrap());
    let output = Command::new(env!("CARGO_BIN_EXE_brant"))
        .args([
            "board",
            "flight.toml",
            "--output",
            "out",
            "--program",
            program,
            "--json",
            json,
        ])
        .current_dir(folder)
        .output()
        .unwrap();
    let said = String::from_utf8_lossy(&output.stderr).into_owned();
    assert_eq!(output.status.code(), Some(1), "{program} {json}: {said}");
    assert!(said.contains("choose a separate path"), "{program} {json}: {said}");
    assert_eq!(files.map(|file| fs::read(file).unwrap()), before, "{program} {json}");
    assert!(
        !folder.join("out/flight.mcap").is_file() || program == "out/flight.mcap",
        "it flew"
    );
}

#[test]
fn nothing_replaces_the_program() {
    for name in ["answers.bin", "mission.bin", "flight.mcap", "track.svg"] {
        let folder = new_folder(name);
        let program = format!("out/{name}");
        fs::write(folder.join(&program), "the program").unwrap();
        check_refused(&folder, &program, "results.json");
    }
    let folder = new_folder("summary");
    fs::write(folder.join("program"), "the program").unwrap();
    check_refused(&folder, "program", "program");
    check_refused(&folder, "program", "out/../program");
}

#[test]
fn nothing_replaces_the_config_or_another_result() {
    let folder = new_folder("config");
    fs::write(folder.join("program"), "the program").unwrap();
    check_refused(&folder, "program", "flight.toml");
    check_refused(&folder, "program", "out/answers.bin");
}

#[test]
fn nothing_replaces_a_file_that_the_config_names() {
    let folder = new_folder("named");
    fs::write(folder.join("program"), "the program").unwrap();
    check_refused(&folder, "program", "mission.toml");
    check_refused(&folder, "program", "out/../mission.toml");
    let config = fs::read_to_string(folder.join("flight.toml")).unwrap();
    let orders = "[mission]";
    assert!(config.contains(orders), "{config}");
    fs::write(folder.join("flight.toml"), config.replace(orders, "[route]")).unwrap();
    check_refused(&folder, "program", "mission.toml");
}

#[cfg(unix)]
#[test]
fn nothing_is_written_through_a_link_to_the_config_or_another_result() {
    use std::os::unix::fs::symlink;

    let folder = new_folder("links");
    fs::write(folder.join("program"), "the program").unwrap();
    symlink("../flight.toml", folder.join("out/mission.bin")).unwrap();
    check_refused(&folder, "program", "results.json");
    fs::remove_file(folder.join("out/mission.bin")).unwrap();
    symlink("mission.bin", folder.join("out/answers.bin")).unwrap();
    check_refused(&folder, "program", "results.json");
}
