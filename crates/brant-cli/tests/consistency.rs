//! What many runs say of an estimator, for a vehicle of each kind.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::Mutex;

use brant_cli::budget::BudgetConfig;
use brant_cli::consistency::{ConsistencyStudy, consistency, sensitivity};
use brant_cli::extension::{Cause, Extension, Participant, RunKind, RunStart, Step, Table};
use brant_cli::fly::ErrorSource;
use brant_cli::study::{Study, StudyError};
use serde_json::Value;
use strapdown::uom::si::length::meter;
use strapdown::{Ecef, Position, SensorSample, Vec3};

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
    consistency(&Study::read(path, None).unwrap(), runs).unwrap()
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
    let result = sensitivity(&path, "estimator.imu_noise_scale", &[0.5, 5.0], 4, None).unwrap();
    let attitude = |index: usize| result.points[index].study.as_ref().unwrap().ratios().unwrap()[2];
    assert!(attitude(0) > 3.0 && attitude(1) < 1.5, "{result}");
    assert_eq!(result.most_consistent().unwrap().number, 5.0);
    let text = result.to_string();
    assert!(text.contains("with estimator.imu_noise_scale = 5."), "{text}");
}

/// Outside of its shed, its lidar sees nothing on a field and a few boxes in a yard. Neither holds the map that it makes, so its
/// navigation must not take that for exact.
#[test]
fn a_robot_that_leaves_its_shed_knows_how_sure_it_is() {
    let examples = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples");
    let examples = examples.to_str().unwrap().replace('\\', "/");
    let absolute = |file: &str| format!("\"{examples}/{file}\"");
    let (shed, yard) = (absolute("shed.toml"), absolute("yard.toml"));
    let in_the_yard = [
        ("\"examples/shed.toml\"", shed.as_str()),
        ("\"examples/yard.toml\"", yard.as_str()),
        ("[[goal]]\nnorth_m = 12.0\neast_m = 32.0\n", ""),
        ("[[goal]]\nnorth_m = 8.5\neast_m = 2.5\n", ""),
    ];
    let on_a_field = [
        ("\"examples/shed.toml\"", shed.as_str()),
        ("north_m = 100\n", "north_m = 40\n"),
        ("[[goal]]\nnorth_m = 100\neast_m = 100\n", ""),
        ("[[goal]]\nnorth_m = 20\neast_m = 100\n", ""),
        ("[[goal]]\nnorth_m = 8.5\neast_m = 2.5\n", ""),
    ];
    for (name, example, changes) in [
        ("yard", "drive-outdoors.toml", &in_the_yard[..]),
        ("field", "drive-field.toml", &on_a_field[..]),
    ] {
        let study = studied(&config(name, example, changes), 6);
        let [position, ..] = study.ratios().unwrap();
        assert!(
            position < 1.5,
            "{name}: {position} times as far off as it says\n{study}"
        );
    }
}

/// What can't be studied is refused before anything runs, with the reason.
#[test]
fn what_has_no_study_says_why() {
    let path = flight("refused");
    let read = Study::read(&path, None).unwrap();
    assert!(matches!(consistency(&read, 0), Err(StudyError::NoRuns)));

    let refused = |key: &str, number: f64| sensitivity(&path, key, &[number], 1, None).unwrap_err().to_string();
    let no_section = refused("nothing.number", 1.0);
    assert!(
        no_section.contains("there is no section for `nothing.number`"),
        "{no_section}"
    );
    let no_key = refused("estimator.nothing", 1.0);
    assert!(no_key.contains("nothing"), "{no_key}");

    let commanded = config("commanded", "qgroundcontrol.toml", &[]);
    assert!(matches!(Study::read(&commanded, None), Err(StudyError::GroundStation)));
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

/// A receiver that stands `north_m` too far north, and what it was told of each run.
#[derive(Default)]
struct Shift(Mutex<Vec<(RunKind, u64, bool)>>);

struct Shifted {
    by: Vec3<Ecef, Position>,
    is_broken: bool,
}

impl Extension for Shift {
    fn name(&self) -> &'static str {
        "shift"
    }

    fn begin(&self, table: Table, start: &RunStart) -> Result<Box<dyn Participant>, Cause> {
        self.0.lock().unwrap().push((start.kind, start.seed, start.has_errors));
        let north_m: f64 = table.get("north_m").ok_or("no north_m")?.clone().try_into()?;
        if north_m < 0.0 {
            return Err("north_m: it has to be at least 0".into());
        }
        let north_m = if start.has_errors { north_m } else { 0.0 };
        let place = |north_m| start.plane.to_ecef(&Vec3::north_east_down::<meter>(north_m, 0.0, 0.0));
        Ok(Box::new(Shifted {
            by: place(north_m) - place(0.0),
            is_broken: north_m > 1000.0,
        }))
    }
}

impl Participant for Shifted {
    fn step(&mut self, step: &mut Step<'_>) -> Result<(), Cause> {
        if self.is_broken {
            return Err("it is broken".into());
        }
        for event in &mut *step.events {
            if let SensorSample::Gnss(fix) = &mut event.sample {
                fix.position = fix.position + self.by;
            }
        }
        Ok(())
    }
}

fn shifted(path: &Path) -> PathBuf {
    let text = fs::read_to_string(path).unwrap();
    fs::write(path, format!("{text}\n[shift]\nnorth_m = 20.0\n")).unwrap();
    path.to_owned()
}

/// Each run of a study has the extension of the program in it, with the seed of that run.
#[test]
fn an_extension_takes_part_in_every_run_of_a_study() {
    let drive = config("extended_drive", "drive.toml", &[]);
    let kinds = [RunKind::Flight, RunKind::Trip, RunKind::Drive];
    for (path, kind) in [flight("extended_flight"), trip("extended_trip"), drive]
        .iter()
        .zip(kinds)
    {
        let shift = Shift::default();
        consistency(&Study::read(&shifted(path), Some(&shift)).unwrap(), 2).unwrap();
        let mut runs = shift.0.into_inner().unwrap();
        runs.sort_by_key(|(_, seed, _)| *seed);
        assert_eq!(runs, [(kind, 1, true), (kind, 2, true)]);
        // Without the program that knows the table, it is a mistake in the config.
        let error = Study::read(path, None).unwrap_err().to_string();
        assert!(error.contains("shift"), "{error}");
    }
}

/// A key of the extension is one like any other.
#[test]
fn the_numbers_of_an_extension_have_a_study() {
    let path = shifted(&flight("extended_sensitivity"));
    let shift = Shift::default();
    let result = sensitivity(&path, "shift.north_m", &[0.0, 20.0], 2, Some(&shift)).unwrap();
    let position = |index: usize| {
        let study = result.points[index].study.as_ref().unwrap();
        study.over_the_run().unwrap().errors.position.value
    };
    assert!(position(1) > 15.0 && position(0) < 5.0, "{result}");
}

/// A number that the extension refuses is a mistake in the config. One with which it begins, and each run ends early, is a result.
#[test]
fn a_number_that_an_extension_refuses_is_no_result() {
    let drive = config("refused_drive", "drive.toml", &[]);
    for path in [flight("refused_flight"), trip("refused_trip"), drive] {
        let (path, shift) = (shifted(&path), Shift::default());
        let study = |number| sensitivity(&path, "shift.north_m", &[number], 2, Some(&shift));
        let error = study(-1.0).unwrap_err().to_string();
        assert!(error.contains("[shift]") && error.contains("at least 0"), "{error}");
        let ended_early = study(2000.0).unwrap();
        let cause = ended_early.points[0].study.as_ref().unwrap_err();
        assert!(cause.contains("it is broken"), "{cause}");
    }
}

/// What the extension gets wrong is a source of errors beside those of the sensors.
#[test]
fn a_budget_has_what_an_extension_costs() {
    let path = shifted(&flight("extended_budget"));
    let shift = Shift::default();
    let read = BudgetConfig::read_extended(&path, &shift).unwrap();
    let budget = read.config.run_extended(2, &shift, read.table.unwrap()).unwrap();
    let [first, others @ ..] = budget.parts.as_slice() else {
        panic!("{budget}");
    };
    assert_eq!(first.source, ErrorSource::Extension, "{budget}");
    assert!(first.alone.value > 15.0 && budget.without_any.value < 1.0, "{budget}");
    assert!(others.iter().all(|part| part.alone.value < 5.0), "{budget}");
    // Without it, nothing is said of it.
    let plain = BudgetConfig::read(&flight("plain_budget")).unwrap().run(1).unwrap();
    assert!(
        plain.parts.iter().all(|part| part.source != ErrorSource::Extension),
        "{plain}"
    );
}
