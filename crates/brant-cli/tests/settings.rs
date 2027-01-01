//! A filter that is made by hand of what `brant doctor settings` says gives the solutions of the one in the flight.
#![cfg(test)]

use std::fs;
use std::num::NonZeroU32;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::thread;

use brant_cli::settings;
use serde_json::{Value, json};
use strapdown::estimate::covariance::Dense;
use strapdown::estimate::gaussian::Ekf;
use strapdown::uom::si::f64::{Length, MagneticFluxDensity};
use strapdown::uom::si::{length, magnetic_flux_density};
use strapdown::{
    AccelBiasWalk, AccelNoise, BaroBiasWalk, BlockNoise, Estimator, GateConfig, GyroBiasWalk, GyroNoise, HeadingSearch,
    Ins, InsConfig, InsNoise, LastingGnssError, MagBiasWalk, Micros, NavSolution, NavState19, RollbackIns,
    SensorSource, StartState, Vec3, WindWalk,
};
use strapdown_cli::config::Date;
use strapdown_cli::log::{LogItem, LogReader};
use strapdown_cli::magnetic_field::earth_magnetic_field;

const DAY: Date = Date {
    year: 2026,
    month: 6,
    day: 21,
};

fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn folder() -> PathBuf {
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join("settings");
    fs::create_dir_all(&folder).unwrap();
    folder
}

fn brant(arguments: &[&str]) -> String {
    let output = Command::new(env!("CARGO_BIN_EXE_brant"))
        .args(arguments)
        .current_dir(root())
        .output()
        .unwrap();
    assert!(output.status.success(), "{}", String::from_utf8_lossy(&output.stderr));
    String::from_utf8(output.stdout).unwrap()
}

/// The settings of the example as another program gets them, by way of a file of this name, which no other test may use.
fn settings_of_the_multirotor(file: &str) -> Value {
    let json = folder().join(file);
    brant(&[
        "doctor",
        "settings",
        "examples/multirotor.toml",
        "--json",
        json.to_str().unwrap(),
    ]);
    serde_json::from_str(&fs::read_to_string(json).unwrap()).unwrap()
}

/// The INS of the example, as its settings describe it.
type OfTheExample = HeadingSearch<RollbackIns<Ekf<NavState19<f64>>, f64, 4, 19, 64>, 7>;

/// One heading of it, made of nothing but the numbers in `filter`.
fn made_of(filter: &Value, start: &StartState) -> RollbackIns<Ekf<NavState19<f64>>, f64, 4, 19, 64> {
    let number = |place: &str| filter.pointer(place).and_then(Value::as_f64).unwrap();
    let noise = InsNoise {
        accel: AccelNoise::from_si(number("/noise/accel")),
        gyro: GyroNoise::from_si(number("/noise/gyro")),
        accel_bias: AccelBiasWalk::from_si(number("/noise/accel_bias")),
        gyro_bias: GyroBiasWalk::from_si(number("/noise/gyro_bias")),
        baro_bias: BaroBiasWalk::from_si(number("/noise/baro_bias")),
        mag_bias: MagBiasWalk::from_si(number("/noise/mag_bias")),
        wind: WindWalk::from_si(number("/noise/wind")),
        blocks: BlockNoise::DEFAULT,
    };
    let [forward, right, down] = [0, 1, 2].map(|axis| number(&format!("/ins/gnss_lever_arm_m/{axis}")));
    let tesla = MagneticFluxDensity::new::<magnetic_flux_density::tesla>;
    let config = InsConfig {
        gnss_lever_arm: Vec3::forward_right_down::<length::meter>(forward, right, down),
        gate: Some(GateConfig {
            probability: number("/ins/gate/probability"),
            inflation: number("/ins/gate/inflation"),
            forced_after: filter["ins"]["gate"]["forced_after"]
                .as_u64()
                .and_then(|after| NonZeroU32::new(after.try_into().unwrap())),
        }),
        unmodeled_magnetic_field: tesla(number("/ins/unmodeled_magnetic_field_t")),
        magnetic_field: Some(earth_magnetic_field(&start.position, DAY).unwrap()),
        filter_interval: Micros(filter["ins"]["filter_interval_us"].as_u64().unwrap()),
        lasting_gnss_error: LastingGnssError::NorthEastDown(
            [0, 1, 2]
                .map(|axis| Length::new::<length::meter>(number(&format!("/ins/lasting_gnss_error_ned_m/{axis}")))),
        ),
        ..InsConfig::new(noise)
    };
    let filter = Ekf::new(start.mean(), Dense::new(start.covariance().unwrap()).unwrap()).unwrap();
    Ins::new(filter.with_covariance_reset(true), start.time, config)
        .unwrap()
        .with_rollback()
}

/// The solutions in the log at `path`.
fn solutions(path: &Path) -> Vec<NavSolution> {
    let items = LogReader::open(path).unwrap().map(|record| record.unwrap().item);
    items
        .filter_map(|item| match item {
            LogItem::Solution { solution, .. } => Some(solution),
            _ => None,
        })
        .collect()
}

/// Runs this with room for seven filters, each with its earlier steps. A thread for a test has 2 MB.
fn with_much_stack(run: fn()) {
    const STACK: usize = 128 << 20;
    let thread = thread::Builder::new().stack_size(STACK).spawn(run).unwrap();
    thread.join().unwrap();
}

#[test]
fn a_filter_made_of_the_settings_gives_the_solutions_of_the_flight() {
    with_much_stack(compare_with_the_flight);
}

fn compare_with_the_flight() {
    let said = settings_of_the_multirotor("flight.json");
    let filter = &said["filters"][0];
    let kind = ["kind", "states", "late_measurements", "other_headings"].map(|key| filter[key].clone());
    let late = json!({"kind": "rollback", "steps": 64});
    assert_eq!(kind, ["ekf".into(), 19.into(), late, 7.into()]);

    let output = folder().join("flight");
    brant(&["fly", "examples/multirotor.toml", "--output", output.to_str().unwrap()]);
    let path = output.join("flight.mcap");
    let mut expected = solutions(&path).into_iter().peekable();

    let mut log = LogReader::open(&path).unwrap();
    let (start, mut events) = log.next_segment().unwrap().unwrap();
    let mut ins: OfTheExample = HeadingSearch::new(&start, |start| Ok(made_of(filter, start))).unwrap();
    let mut compared = Vec::new();
    while let Some(event) = events.next().unwrap() {
        ins.handle(&event, &mut |_| {}).unwrap();
        let solution = ins.solution();
        // The log has a solution now and then: the last one of its time.
        if expected.next_if(|logged| *logged == solution).is_some() {
            compared.push(solution.time);
        }
    }
    assert_eq!(expected.next(), None, "the first one that the filter doesn't have");
    assert!(compared.len() > 100, "{compared:?}");
    the_log_has_the_noise_of(filter, &path);
}

/// The IMU of this flight isn't noisier than stated, so the log at `path` has the noise of the `filter` in the config.
fn the_log_has_the_noise_of(filter: &Value, path: &Path) {
    let json = folder().join("noise.json");
    fs::remove_file(&json).ok();
    let text = brant(&[
        "doctor",
        "settings",
        path.to_str().unwrap(),
        "--json",
        json.to_str().unwrap(),
    ]);
    assert!(text.contains("as stated"), "{text}");
    let said: Value = serde_json::from_str(&fs::read_to_string(json).unwrap()).unwrap();
    let noise = &said["imus"][0];
    assert_eq!(noise["is_measured"], false);
    assert_eq!(noise["accel_noise_m_s2_per_sqrt_hz"], filter["noise"]["accel"]);
    assert_eq!(noise["gyro_noise_rad_s_per_sqrt_hz"], filter["noise"]["gyro"]);
}

#[test]
fn it_says_which_versions_the_numbers_are_for() {
    let said = settings_of_the_multirotor("versions.json");
    let lock_file = said["lock_file"].as_str().unwrap();
    assert_eq!(lock_file, fs::read_to_string(root().join("Cargo.lock")).unwrap());
    assert!(lock_file.contains("name = \"strapdown\""));
}

#[test]
fn a_person_gets_a_table_with_the_same_names() {
    let text = brant(&["doctor", "settings", "examples/multirotor.toml"]);
    for row in [
        "noise.accel_bias",
        "blocks.MAG_BIAS",
        "ins.gate.probability",
        "late_measurements.kind",
    ] {
        assert!(text.contains(row), "{row} isn't in\n{text}");
    }
    assert!(text.contains("a filter of 19 states"));
}

#[test]
fn a_filter_for_each_imu_and_none_for_a_room() {
    let examples = root().join("examples");
    // Its files are named from the folder of the repository.
    assert_eq!(
        settings::read(&examples.join("three-imus.toml"), None).unwrap().len(),
        3
    );
    let error = settings::read(&examples.join("room.toml"), None).unwrap_err();
    assert!(error.to_string().contains("local frame"), "{error}");
}

#[test]
fn a_program_can_be_built_on_the_same_source() {
    let source: Value = serde_json::from_str(&brant(&["source"])).unwrap();
    assert_eq!(source["repository"], "https://github.com/jbrodovsky/brant");
    assert!(source["lock_file"].as_str().unwrap().contains("name = \"strapdown\""));
    // It depends on where this was built.
    let is_a_hash = |commit: &str| commit.len() == 40 && commit.bytes().all(|digit| digit.is_ascii_hexdigit());
    assert!(source["commit"].as_str().is_none_or(is_a_hash), "{source}");
}

/// A filter without the bias has no walk of it either, whatever the config says of one.
#[test]
fn a_block_that_is_left_out_has_no_noise() {
    let example = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/multirotor.toml");
    let walk = "kind = \"ekf\"\ngyro_bias_walk_rad_s_per_sqrt_s = 1e-5";
    let text = fs::read_to_string(example).unwrap().replacen("kind = \"ekf\"", walk, 1);
    let noise = |name: &str, block: &str| {
        let path = Path::new(env!("CARGO_TARGET_TMPDIR")).join(name);
        fs::write(&path, format!("{text}\n{block}")).unwrap();
        settings::read(&path, None).unwrap()[0].noise.gyro_bias
    };
    assert_eq!(noise("with_bias.toml", ""), 1e-5);
    let left_out = "[estimator.blocks.gyro_bias]\nrole = \"left_out\"\n";
    assert_eq!(noise("without_bias.toml", left_out), 0.0);
}
