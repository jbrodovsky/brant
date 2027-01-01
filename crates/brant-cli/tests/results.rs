//! The reports issued by the vehicle and doctor commands.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

use serde_json::Value;
use toml::Table;

/// Runs `brant` in `folder` with these `arguments` and one more, `--json`. Gives the exit code, and what it wrote.
fn brant(folder: &Path, arguments: &[&str]) -> (Option<i32>, Value) {
    let json = folder.join("results.json");
    fs::remove_file(&json).ok();
    let output = Command::new(env!("CARGO_BIN_EXE_brant"))
        .args(arguments)
        .args(["--json", "results.json"])
        .current_dir(folder)
        .output()
        .unwrap();
    let text = fs::read_to_string(&json).unwrap_or_else(|_| "null".to_owned());
    (output.status.code(), serde_json::from_str(&text).unwrap())
}

fn new_folder(name: &str) -> PathBuf {
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join("results").join(name);
    if folder.exists() {
        fs::remove_dir_all(&folder).unwrap();
    }
    fs::create_dir_all(&folder).unwrap();
    folder
}

fn example() -> String {
    format!("{}/../../examples/multirotor.toml", env!("CARGO_MANIFEST_DIR"))
}

#[test]
fn a_flight_its_drift_and_a_replay_are_written_as_json() {
    let folder = new_folder("flight");
    let (code, flight) = brant(&folder, &["fly", &example(), "-o", "."]);
    assert_eq!(code, Some(0));
    assert!(flight["bad_end"].is_null() && flight["mission"].is_null());
    assert_eq!(flight["legs"].as_array().unwrap().len(), 4);
    assert!(flight["position_error_rms_m"].as_f64().unwrap() < 3.0);
    assert_eq!(flight["measurements"][0]["name"], "barometer");

    let (code, outage) = brant(&folder, &["doctor", "outage", "flight.mcap", "--length-s", "20"]);
    assert_eq!(code, Some(0));
    let drift = outage["drift"].as_array().unwrap();
    assert_eq!((drift.len(), drift[19]["time_s"].as_f64()), (20, Some(20.0)));

    let config = "[source]\nkind = \"recording\"\npath = \"flight.mcap\"\n[[estimator]]\nkind = \"ekf\"\n[output]\nfolder = \"replay\"\n";
    fs::write(folder.join("replay.toml"), config).unwrap();
    let (code, compared) = brant(&folder, &["doctor", "compare", "replay.toml", "--html", "compare.html"]);
    assert_eq!(code, Some(0));
    let filters = &compared["filters"];
    assert_eq!(filters[0]["name"], "ekf");
    assert!(filters[0]["accepted"].as_u64().unwrap() > 200);
    // Nothing was withheld.
    assert!(filters[0]["error_at_fixes_rms_m"].is_null());
    assert!(folder.join("replay/replay.mcap").is_file());
    let page = fs::read_to_string(folder.join("compare.html")).unwrap();
    assert!(
        page.contains("Navigation filter comparison") && page.contains("ekf"),
        "{page}"
    );

    let (code, single_replay) = brant(&folder, &["fly", "--replay", "flight.mcap", "-o", "fly-replay"]);
    assert_eq!(code, Some(0));
    assert_eq!(single_replay["filters"][0]["name"], "ekf");
    assert!(single_replay["filters"][0]["accepted"].as_u64().unwrap() > 200);
    assert!(folder.join("fly-replay/replay.mcap").is_file());

    // Top-level `brant replay` is removed.
    let removed = Command::new(env!("CARGO_BIN_EXE_brant"))
        .args(["replay", "replay.toml"])
        .current_dir(&folder)
        .output()
        .unwrap();
    assert_eq!(removed.status.code(), Some(2));

    let before = fs::read_to_string(folder.join("replay.toml")).unwrap();
    let refused = Command::new(env!("CARGO_BIN_EXE_brant"))
        .args(["doctor", "compare", "replay.toml", "--json", "replay.toml"])
        .current_dir(&folder)
        .output()
        .unwrap();
    assert_eq!(refused.status.code(), Some(1));
    assert_eq!(fs::read_to_string(folder.join("replay.toml")).unwrap(), before);

    let mcap = fs::read(folder.join("flight.mcap")).unwrap();
    for path in ["flight.mcap", "replay/replay.mcap", "replay/track.svg"] {
        let refused = Command::new(env!("CARGO_BIN_EXE_brant"))
            .args(["doctor", "compare", "replay.toml", "--json", path])
            .current_dir(&folder)
            .output()
            .unwrap();
        assert_eq!(refused.status.code(), Some(1), "{path}");
    }
    assert_eq!(fs::read(folder.join("flight.mcap")).unwrap(), mcap);

    for results in [&flight, &outage, &compared, &single_replay] {
        assert_eq!(results["format"], 1);
    }
}

#[test]
fn a_flight_that_ends_badly_says_why() {
    let folder = new_folder("bad-end");
    let mut config: Table = fs::read_to_string(example()).unwrap().parse().unwrap();
    // With a number this large, the estimator can't take in the first sample of the IMU.
    let estimator = config["estimator"].as_table_mut().unwrap();
    estimator.insert("accel_bias_walk_m_s2_per_sqrt_s".to_owned(), 1e160.into());
    fs::write(folder.join("flight.toml"), config.to_string()).unwrap();
    let (code, flight) = brant(&folder, &["fly", "flight.toml", "-o", "."]);
    assert_eq!(code, Some(1));
    assert_ne!(flight["bad_end"].as_str().unwrap(), "");
}

/// The list of the pictures is as easy to reach by another way: from within its folder, or through a link.
#[cfg(unix)]
#[test]
fn no_summary_gets_among_the_pictures_by_another_way() {
    use std::os::unix::fs::symlink;
    let folder = new_folder("among-pictures");
    let text = fs::read_to_string(example()).unwrap();
    let (head, _) = text.split_once("[[leg]]").unwrap();
    let mission = "[[item]]\nkind = \"take-off\"\nheight_m = 5.0\n[[item]]\nkind = \"land\"\n";
    let mission_file = folder.join("short.toml");
    fs::write(&mission_file, mission).unwrap();
    let camera = format!(
        "[sensors.camera]\nwidth_px = 16\nheight_px = 12\n[mission]\nfile = {mission_file:?}\n[output]\nfolder = \"out\"\n"
    );
    let config = folder.join("camera.toml");
    fs::write(&config, format!("{head}\n{camera}")).unwrap();
    let run = |within: &str, out: &str, json: &str| {
        let output = Command::new(env!("CARGO_BIN_EXE_brant"))
            .arg("fly")
            .arg(&config)
            .args(["-o", out, "--json", json])
            .current_dir(folder.join(within))
            .output()
            .unwrap();
        String::from_utf8_lossy(&output.stderr).into_owned()
    };
    for pictures in ["camera", "failed-camera"] {
        let inside = folder.join("out").join(pictures);
        fs::create_dir_all(inside.join("deeper")).unwrap();
        let link = format!("to-{pictures}.json");
        symlink(format!("out/{pictures}/pictures.csv"), folder.join(&link)).unwrap();
        // The link itself would go with the folder.
        symlink("../../summary.json", inside.join("link.json")).unwrap();
        for (within, out, json) in [
            (format!("out/{pictures}"), "..", "pictures.csv".to_owned()),
            (String::new(), "out", link),
            (String::new(), "out", format!("out/{pictures}/link.json")),
            (String::new(), "out", format!("out/{pictures}/deeper/summary.json")),
        ] {
            let said = run(&within, out, &json);
            let expected = format!("{json}: choose a separate path");
            assert!(said.contains(&expected), "{within} {json}: {said}");
        }
    }
    let said = run("", "out", "out/camera/../summary.json");
    assert!(!said.contains("choose a separate path"), "{said}");
    assert!(folder.join("out/summary.json").exists(), "{said}");
}

/// The summary comes last, so it would replace the log, the plot or the map that the run has just written.
#[test]
fn no_summary_replaces_an_output_of_the_run() {
    let folder = new_folder("aliases");
    let refused = |arguments: &[&str], json: &str| {
        let output = Command::new(env!("CARGO_BIN_EXE_brant"))
            .args(arguments)
            .args(["--json", json])
            .current_dir(&folder)
            .output()
            .unwrap();
        let said = String::from_utf8_lossy(&output.stderr).into_owned();
        assert_eq!(output.status.code(), Some(1), "{arguments:?} {json}: {said}");
        assert!(said.contains("choose a separate path"), "{arguments:?} {json}: {said}");
        assert!(!folder.join(json).exists(), "{arguments:?} {json}");
    };
    let text = fs::read_to_string(example()).unwrap();
    let (head, _) = text.split_once("[[leg]]").unwrap();
    let mission = "[[item]]\nkind = \"take-off\"\nheight_m = 5.0\n[[item]]\nkind = \"land\"\n";
    fs::write(folder.join("short.toml"), mission).unwrap();
    let camera = "[sensors.camera]\nwidth_px = 16\nheight_px = 12\n[mission]\nfile = \"short.toml\"\n[output]\nfolder = \"out\"\n";
    fs::write(folder.join("camera.toml"), format!("{head}\n{camera}")).unwrap();
    for name in ["pictures.csv", "camera.toml", "000001.jpg"] {
        for pictures in ["camera", "failed-camera"] {
            refused(&["fly", "camera.toml", "-o", "out"], &format!("out/{pictures}/{name}"));
        }
    }
    let other = |name: &str| example().replace("multirotor.toml", name);
    for name in ["drive.mcap", "track.svg", "map.yaml", "map.pgm", "map.record"] {
        refused(&["drive", &other("drive.toml"), "-o", "out"], &format!("out/{name}"));
    }
    for name in ["replay.mcap", "track.svg", "map.yaml", "map.pgm"] {
        refused(&["drive", "--replay", "log.mcap", "-o", "out"], &format!("out/{name}"));
    }
    for name in ["flight.mcap", "failed-flight.mcap", "track.svg", "height-airspeed.svg"] {
        refused(&["fly", &example(), "-o", "out"], &format!("out/{name}"));
    }
    for name in ["sail.mcap", "failed-sail.mcap", "track.svg", "speed-heading.svg"] {
        refused(&["sail", &other("sail.toml"), "-o", "out"], &format!("out/{name}"));
    }
}
