//! What many runs say of an estimator, for a vehicle of each kind.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

use brant_cli::consistency::{ConsistencyStudy, consistency, sensitivity};
use brant_cli::study::{StudyConfig, StudyError};
use serde_json::Value;

/// A config in a folder of its own, made from an example.
fn config(name: &str, example: &str, changes: &[(&str, &str)]) -> PathBuf {
    let examples = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples");
    let mut text = fs::read_to_string(examples.join(example)).unwrap();
    for (from, to) in changes {
        assert!(text.contains(from), "{from}");
        text = text.replacen(from, to, 1);
    }
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join("consistency").join(name);
    fs::create_dir_all(&folder).unwrap();
    let path = folder.join("config.toml");
    fs::write(&path, text).unwrap();
    path
}

/// The multirotor on its first leg alone.
fn flight(name: &str) -> PathBuf {
    let path = config(name, "multirotor.toml", &[]);
    let text = fs::read_to_string(&path).unwrap();
    let mut parts = text.split("[[leg]]");
    let (head, leg) = (parts.next().unwrap(), parts.next().unwrap());
    fs::write(
        &path,
        format!("{head}[[leg]]{leg}\n[output]\nfolder = \"never-written\"\n"),
    )
    .unwrap();
    path
}

/// The boat on its mission, which is in a file of its own.
fn trip(name: &str) -> PathBuf {
    let mission = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/sail-mission.toml");
    let mission = mission.to_str().unwrap().replace('\\', "/");
    config(name, "sail.toml", &[("examples/sail-mission.toml", &mission)])
}

fn studied(path: &Path, runs: u32) -> ConsistencyStudy {
    consistency(&StudyConfig::read(path).unwrap(), runs).unwrap()
}

/// A flight, a trip and a drive all give errors over time with what the estimator says of them.
#[test]
fn every_kind_of_vehicle_has_a_study() {
    let drive = config("drive", "drive.toml", &[]);
    for path in [flight("flight"), trip("trip"), drive] {
        let study = studied(&path, 3);
        assert_eq!((study.batch.runs.len(), study.failed.len()), (3, 0), "{study}");
        assert!(study.over_time.len() >= 10, "{study}");
        let errors = study.over_the_run().unwrap();
        for sizes in [errors.errors, errors.stated] {
            let sizes = [sizes.position.value, sizes.velocity.value, sizes.attitude.value];
            assert!(sizes.iter().all(|size| size.is_finite() && *size > 0.0), "{study}");
        }
        let ratios = study.ratios().unwrap();
        assert!(
            ratios.iter().all(|ratio| (0.1..3.0).contains(ratio)),
            "{ratios:?} {study}"
        );
        assert!(!study.consistency().unwrap().sensors.is_empty(), "{study}");
        assert!(study.to_string().contains("3 runs, with seeds 1 to 3"), "{study}");
    }
}

/// The runs don't depend on which core they are on.
#[test]
fn the_same_seeds_give_the_same_study() {
    let path = flight("again");
    assert_eq!(studied(&path, 3), studied(&path, 3));
}

/// Told a tenth of the noise that its IMU has, the filter is surer of itself than it may be. With the right number it isn't.
#[test]
fn a_filter_told_too_little_noise_is_found_out() {
    let path = config("sensitivity", "multirotor.toml", &[]);
    let result = sensitivity(&path, "estimator.imu_noise_scale", &[0.5, 5.0], 4).unwrap();
    let attitude = |index: usize| result.points[index].study.as_ref().unwrap().ratios().unwrap()[2];
    assert!(attitude(0) > 3.0 && attitude(1) < 1.5, "{result}");
    assert_eq!(result.most_consistent().unwrap().number, 5.0);
    let text = result.to_string();
    assert!(text.contains("with estimator.imu_noise_scale = 5."), "{text}");
}

/// What can't be studied is refused before anything runs, with the reason.
#[test]
fn what_has_no_study_says_why() {
    let path = flight("refused");
    let read = StudyConfig::read(&path).unwrap();
    assert!(matches!(consistency(&read, 0), Err(StudyError::NoRuns)));

    let refused = |key: &str, number: f64| sensitivity(&path, key, &[number], 1).unwrap_err().to_string();
    let no_section = refused("nothing.number", 1.0);
    assert!(
        no_section.contains("there is no section for `nothing.number`"),
        "{no_section}"
    );
    let no_key = refused("estimator.nothing", 1.0);
    assert!(no_key.contains("nothing"), "{no_key}");

    let commanded = config("commanded", "qgroundcontrol.toml", &[]);
    assert!(matches!(StudyConfig::read(&commanded), Err(StudyError::GroundStation)));
}

/// The commands print the study, and write it as JSON and as a page. They leave the output folder of the config alone.
#[test]
fn the_commands_write_what_they_print() {
    let path = flight("commands");
    let folder = path.parent().unwrap();
    let run = |arguments: &[&str]| {
        let run = Command::new(env!("CARGO_BIN_EXE_brant"))
            .current_dir(folder)
            .args(["doctor"])
            .args(arguments)
            .output()
            .unwrap();
        (
            run.status.success(),
            String::from_utf8(run.stdout).unwrap(),
            String::from_utf8(run.stderr).unwrap(),
        )
    };
    let json = |file: &str| -> Value { serde_json::from_slice(&fs::read(folder.join(file)).unwrap()).unwrap() };

    let (is_fine, text, problem) = run(&[
        "consistency",
        "config.toml",
        "--runs",
        "2",
        "--json",
        "study.json",
        "--html",
        "study.html",
    ]);
    assert!(is_fine && text.contains("2 runs, with seeds 1 to 2"), "{text}{problem}");
    let study = json("study.json");
    assert_eq!((&study["runs"], &study["first_seed"]), (&2.into(), &1.into()));
    assert!(study["errors"]["stated"]["position_m"].as_f64().unwrap() > 0.0);
    assert!(study["over_time"].as_array().unwrap().len() >= 10);
    assert_eq!(study["estimator"]["name"], "ekf");
    let each_second = study["each_second"].as_array().unwrap();
    let times: Vec<_> = each_second
        .iter()
        .map(|moment| moment["time_s"].as_f64().unwrap())
        .collect();
    assert!(
        times.is_sorted_by(|one, next| (next - one - 1.0).abs() < 1e-9),
        "{times:?}"
    );
    // The moments of the study are some of those.
    for moment in study["estimator"]["errors_over_time"].as_array().unwrap() {
        assert!(each_second.contains(moment), "{moment}");
    }
    assert!(
        fs::read_to_string(folder.join("study.html"))
            .unwrap()
            .contains("2 runs")
    );

    let sweep = [
        "sensitivity",
        "config.toml",
        "--sweep",
        "estimator.imu_noise_scale=1,5",
        "--runs",
        "2",
        "--json",
        "sweep.json",
    ];
    let (is_fine, text, problem) = run(&sweep);
    assert!(is_fine && text.contains("estimator.imu_noise_scale"), "{text}{problem}");
    let sweep = json("sweep.json");
    assert_eq!(sweep["key"], "estimator.imu_noise_scale");
    assert_eq!(sweep["points"][1]["number"], 5.0);
    assert!(sweep["points"][1]["study"]["ratios"]["attitude"].as_f64().unwrap() > 0.0);

    let (is_fine, _, problem) = run(&[
        "sensitivity",
        "config.toml",
        "--sweep",
        "estimator.imu_noise_scale=much",
    ]);
    assert!(!is_fine && problem.contains("`much` is no number"), "{problem}");
    let (is_fine, _, problem) = run(&["consistency", "config.toml", "--json", "config.toml"]);
    assert!(!is_fine, "{problem}");
    assert!(!folder.join("never-written").exists());
}
