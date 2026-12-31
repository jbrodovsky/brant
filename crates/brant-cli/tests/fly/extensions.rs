//! Flights in which an extension takes part.

use std::fs;
use std::path::Path;

use brant_cli::config::{ConfigError, DriveFile, FlightConfig, MissionSource, SailConfig, VehicleKind};
use brant_cli::extension::{
    Cause, Extended, Extension, ExtensionSummary, Participant, PositionSource, Record, RunKind, RunStart,
    SourceRanking, Step, Table,
};
use brant_cli::fly::{BadEnd, FlightError, FlightSummary, run, run_extended};
use serde_json::json;
use strapdown::{MeasurementKind, Micros, SensorEvent, SensorSample, SourceId, VelocityFix};
use strapdown_cli::log::LogItem;

use crate::common::{file, folder, one_line, read_log};

const UP_AND_DOWN: &str = "[[item]]\nkind = \"take-off\"\nheight_m = 10\n\n[[item]]\nkind = \"land\"\n";

/// A fog in which the receiver gives nothing from one time to another, as if it needed to see. `gives_up` makes it fail.
struct Fog;

struct InFog {
    from: Micros,
    until: Micros,
    gives_up: bool,
    taken: u32,
}

fn number(table: &Table, key: &str) -> Result<f64, Cause> {
    let value = table.get(key).ok_or_else(|| format!("{key}: it is missing"))?;
    Ok(value
        .as_float()
        .ok_or_else(|| format!("{key}: it has to be a number"))?)
}

impl Extension for Fog {
    fn name(&self) -> &'static str {
        "fog"
    }

    fn begin(&self, table: Table, start: &RunStart) -> Result<Box<dyn Participant>, Cause> {
        if start.kind != RunKind::Flight {
            return Err("another command says that it runs this".into());
        }
        if start.plane.is_local() {
            return Err("there is no fog in a room".into());
        }
        let micros = |key| -> Result<_, Cause> { Ok(Micros::from_seconds(number(&table, key)?).ok_or("too long")?) };
        Ok(Box::new(InFog {
            from: micros("from_s")?,
            until: micros("until_s")?,
            gives_up: table.contains_key("gives_up"),
            taken: 0,
        }))
    }
}

impl Participant for InFog {
    fn step(&mut self, step: &mut Step<'_>) -> Result<(), Cause> {
        let is_foggy = (self.from..self.until).contains(&step.time);
        if is_foggy && self.gives_up {
            return Err("it is too thick".into());
        }
        let before = step.events.len();
        step.events
            .retain(|event| !is_foggy || !matches!(event.sample, SensorSample::Gnss(_)));
        if step.events.len() < before {
            self.taken = self.taken.saturating_add(1);
            step.records
                .push(Record::new("visibility", &json!({"visibility_m": 3.0}))?);
        }
        if step.time.0.is_multiple_of(1_000_000) {
            // After the sample of the IMU, where it must not stay.
            step.events.push(velocity(step));
        }
        Ok(())
    }

    fn introduce(&mut self) -> Result<Vec<Record>, Cause> {
        Ok(vec![Record::new("banks", &json!({"count": 1}))?])
    }

    fn summary(&self) -> Option<ExtensionSummary> {
        let serde_json::Value::Object(results) = json!({"taken": self.taken}) else {
            return None;
        };
        Some(ExtensionSummary {
            text: format!("The fog took {} fixes.", self.taken),
            results,
        })
    }
}

/// The true velocity, from a source of its own.
fn velocity(step: &Step<'_>) -> SensorEvent {
    let covariance =
        strapdown::Covariance::from_standard_deviations::<strapdown::uom::si::velocity::meter_per_second>([
            0.3, 0.3, 0.3,
        ]);
    let axes = strapdown::Geodetic::from_ecef(&step.state.position)
        .unwrap()
        .ned_to_ecef();
    SensorEvent {
        measured_at: step.time,
        available_at: step.time,
        sample: SensorSample::Velocity(VelocityFix {
            source: SourceId(9),
            velocity: axes.inverse() * step.state.velocity,
            covariance,
            lever_arm: strapdown::Vec3::zeros(),
        }),
    }
}

fn fog(text: &str) -> Table {
    toml::from_str(text).unwrap()
}

fn on_a_line(name: &str) -> FlightConfig {
    one_line(VehicleKind::Multirotor, 12.0, &folder(name))
}

fn extras<'a>(log: &'a [LogItem], wanted: &str) -> Vec<&'a LogItem> {
    log.iter()
        .filter(|item| matches!(item, LogItem::Extra { name, .. } if name == wanted))
        .collect()
}

#[test]
fn an_extension_changes_what_the_autopilot_gets() {
    let config = on_a_line("extension_changes");
    let summary = run_extended(&config, &Fog, fog("from_s = 4.0\nuntil_s = 8.0")).unwrap();

    let (name, said) = summary.extension.as_ref().unwrap();
    assert_eq!(*name, "fog");
    assert!(summary.to_string().ends_with(&said.text), "{summary}");
    let log = read_log(&config.output.folder.join("flight.mcap"));
    let fixes: Vec<_> = log
        .iter()
        .filter_map(|item| match item {
            LogItem::Event(event) if matches!(event.sample, SensorSample::Gnss(_)) => Some(event.available_at.0),
            _ => None,
        })
        .collect();
    assert!(!fixes.iter().any(|time| (4_000_000..8_000_000).contains(time)));
    assert!(fixes.iter().any(|time| *time < 4_000_000) && fixes.iter().any(|time| *time >= 8_000_000));
    assert_eq!(extras(&log, "fog/banks").len(), 1);
    let records = extras(&log, "fog/visibility").len();
    assert!(records > 0);
    assert_eq!(said.results["taken"], json!(records));
    // What it added was fused, although it came after the sample of the IMU.
    let added = summary
        .measurements
        .iter()
        .find(|summary| matches!(summary.kind, MeasurementKind::Velocity(_)))
        .unwrap();
    // Velocities from outside count only while there is no GNSS, which is one a second for 4 s, less 3 s until it counts as lost.
    assert!(added.counts.accepted > 0, "{added:?}");
    assert_eq!(
        brant_cli::results::flight(&summary, None)["extension"]["name"],
        json!("fog")
    );
}

/// Something that doesn't believe the receiver from one time to another.
struct Distrust;

struct Distrusting {
    from: Micros,
    until: Micros,
}

impl Extension for Distrust {
    fn name(&self) -> &'static str {
        "distrust"
    }

    fn begin(&self, table: Table, _: &RunStart) -> Result<Box<dyn Participant>, Cause> {
        let micros = |key| -> Result<_, Cause> { Ok(Micros::from_seconds(number(&table, key)?).ok_or("too long")?) };
        Ok(Box::new(Distrusting {
            from: micros("from_s")?,
            until: micros("until_s")?,
        }))
    }
}

impl Participant for Distrusting {
    fn step(&mut self, step: &mut Step<'_>) -> Result<(), Cause> {
        if step.time == self.from {
            step.ranking = Some(SourceRanking::only(&[PositionSource::Outside(SourceId(9))])?);
        }
        if step.time == self.until {
            step.ranking = Some(SourceRanking::default());
        }
        Ok(())
    }
}

#[test]
fn an_extension_says_which_source_the_autopilot_trusts() {
    let config = on_a_line("extension_ranks");
    let summary = run_extended(&config, &Distrust, fog("from_s = 4.0\nuntil_s = 8.0")).unwrap();
    assert!(summary.extension.is_none());
    let log = read_log(&config.output.folder.join("flight.mcap"));
    // The receiver goes on, but the estimator gets nothing of it while GNSS is left out.
    let fixes = log.iter().filter(|item| {
        matches!(item, LogItem::Event(event) if matches!(event.sample, SensorSample::Gnss(_))
            && (5_000_000..8_000_000).contains(&event.measured_at.0))
    });
    assert!(fixes.count() >= 2);
    let fused: Vec<_> = log
        .iter()
        .filter_map(|item| match item {
            LogItem::Report { report, .. } if report.kind == MeasurementKind::GnssPosition => {
                Some(report.measured_at.0)
            }
            _ => None,
        })
        .collect();
    assert!(
        !fused.iter().any(|time| (5_000_000..8_000_000).contains(time)),
        "{fused:?}"
    );
    assert!(fused.iter().any(|time| *time < 4_000_000) && fused.iter().any(|time| *time > 9_000_000));
}

#[test]
fn an_extension_takes_part_in_a_mission() {
    let output = folder("extension_mission");
    let mission = output.join("mission.toml");
    fs::write(&mission, UP_AND_DOWN).unwrap();
    let mut config = one_line(VehicleKind::Multirotor, 1.0, &output);
    config.leg.clear();
    config.mission = Some(MissionSource { file: mission });
    let summary = run_extended(&config, &Fog, fog("from_s = 0.0\nuntil_s = 1.0")).unwrap();
    assert!(summary.extension.is_some());
    let log = read_log(&output.join("flight.mcap"));
    // The log begins later than the first second.
    assert_eq!(extras(&log, "fog/banks").len(), 1);
    assert_eq!(extras(&log, "fog/visibility").len(), 0);
}

/// The times of the fixes of the receiver that the estimator used.
fn fused_fixes(log: &[LogItem]) -> Vec<u64> {
    let fused = |item: &LogItem| match item {
        LogItem::Report { report, .. } if report.kind == MeasurementKind::GnssPosition => Some(report.measured_at.0),
        _ => None,
    };
    log.iter().filter_map(fused).collect()
}

/// A mission gives the order to the autopilot on another way than a flight along legs.
#[test]
fn an_extension_says_which_source_the_autopilot_trusts_in_a_mission() {
    let output = folder("extension_ranks_mission");
    let mission = output.join("mission.toml");
    fs::write(&mission, UP_AND_DOWN).unwrap();
    let mut config = one_line(VehicleKind::Multirotor, 1.0, &output);
    config.leg.clear();
    config.mission = Some(MissionSource { file: mission });
    run_extended(&config, &Distrust, fog("from_s = 30.0\nuntil_s = 35.0")).unwrap();
    let log = read_log(&output.join("flight.mcap"));
    let fused = fused_fixes(&log);
    assert!(
        !fused.iter().any(|time| (31_000_000..35_000_000).contains(time)),
        "{fused:?}"
    );
    assert!(fused.iter().any(|time| *time < 30_000_000) && fused.iter().any(|time| *time > 36_000_000));
    // The log says why: it has both orders.
    let orders = extras(&log, "distrust/ranking");
    assert_eq!(orders.len(), 2);
    let LogItem::Extra { time, fields, .. } = orders[0] else {
        panic!("{:?} is no record", orders[0]);
    };
    assert_eq!(time.0, 30_000_000);
    assert_eq!(
        json!(fields),
        json!({ "best_first": ["source 9"], "others_count": false })
    );
}

#[test]
fn an_extension_that_fails_ends_the_flight() {
    let config = on_a_line("extension_fails");
    let table = fog("from_s = 4.0\nuntil_s = 8.0\ngives_up = true");
    let error = run_extended(&config, &Fog, table).unwrap_err();
    assert!(
        error
            .to_string()
            .contains("the extension `fog` failed: it is too thick"),
        "{error}"
    );
    assert!(matches!(
        error,
        FlightError::EndedBadly {
            cause: BadEnd::Extension { name: "fog", .. },
            ..
        }
    ));
}

#[test]
fn a_setting_that_an_extension_refuses_is_named() {
    let config = on_a_line("extension_refuses");
    let error = run_extended(&config, &Fog, fog("from_s = 4.0")).unwrap_err();
    assert_eq!(error.to_string(), "[fog]: until_s: it is missing");
    assert_eq!(fs::read_dir(&config.output.folder).unwrap().count(), 0);
}

/// An extension that does nothing changes nothing either.
#[test]
fn a_flight_is_the_same_with_an_idle_extension() {
    struct Idle;
    impl Extension for Idle {
        fn name(&self) -> &'static str {
            "idle"
        }
        fn begin(&self, _: Table, _: &RunStart) -> Result<Box<dyn Participant>, Cause> {
            Ok(Box::new(Self))
        }
    }
    impl Participant for Idle {
        fn step(&mut self, _: &mut Step<'_>) -> Result<(), Cause> {
            Ok(())
        }
    }
    let (with, without) = (on_a_line("extension_idle"), on_a_line("extension_none"));
    let with_it = run_extended(&with, &Idle, Table::new()).unwrap();
    assert_eq!(with_it, run(&without).unwrap());
    let bytes = |config: &FlightConfig| fs::read(config.output.folder.join("flight.mcap")).unwrap();
    assert!(bytes(&with) == bytes(&without));
}

#[test]
fn only_the_table_of_the_extension_is_left_to_it() {
    let folder = folder("extension_config");
    let path = folder.join("flight.toml");
    let plain = file(VehicleKind::Multirotor, &folder);
    let read = |text: &str| {
        fs::write(&path, text).unwrap();
        FlightConfig::read_extended(&path, None, &Fog)
    };
    let of_plain = FlightConfig::read(&write(&folder.join("plain.toml"), &plain)).unwrap();

    let Extended { config, table, .. } = read(&plain).unwrap();
    assert_eq!((&config, table), (&of_plain, None));
    let with_fog = format!("{plain}\n[fog]\nfrom_s = 1.0\n[[fog.bank]]\nwide = true\n");
    let Extended { config, table, .. } = read(&with_fog).unwrap();
    assert_eq!(config, of_plain);
    assert_eq!(table.unwrap()["from_s"].as_float(), Some(1.0));

    // Without the extension, or with a mistake elsewhere, it is refused.
    let error = FlightConfig::read(&write(&path, &with_fog)).unwrap_err().to_string();
    assert!(error.contains("unknown field `fog`"), "{error}");
    let error = read(&format!("{with_fog}\n[snow]\n")).unwrap_err().to_string();
    assert!(error.contains("unknown field `snow`"), "{error}");
    let error = read(&with_fog.replace("seed = 7", "sead = 7")).unwrap_err().to_string();
    assert!(error.contains("unknown field `sead`"), "{error}");
}

fn write(path: &Path, text: &str) -> std::path::PathBuf {
    fs::write(path, text).unwrap();
    path.to_owned()
}

/// Writes the time of every step to the log.
pub(crate) struct EveryStep;

struct Steps {
    last: Micros,
    /// The steps in which it wasn't told where the autopilot thinks it is.
    unknown: u64,
}

impl Extension for EveryStep {
    fn name(&self) -> &'static str {
        "every-step"
    }

    fn begin(&self, _: Table, _: &RunStart) -> Result<Box<dyn Participant>, Cause> {
        Ok(Box::new(Steps {
            last: Micros(0),
            unknown: 0,
        }))
    }
}

impl Participant for Steps {
    fn step(&mut self, step: &mut Step<'_>) -> Result<(), Cause> {
        self.last = step.time;
        // --8<-- [start:solution]
        let known = step.solution.map(|solution| {
            // How far the autopilot is from the truth. Only the simulation can know that.
            let off = (solution.position - step.state.position).norm();
            (solution.time.0, off.get::<strapdown::uom::si::length::meter>())
        });
        // --8<-- [end:solution]
        self.unknown = self.unknown.saturating_add(u64::from(known.is_none()));
        step.records.push(Record::new("step", &json!({"known": known}))?);
        Ok(())
    }

    fn summary(&self) -> Option<ExtensionSummary> {
        Some(ExtensionSummary {
            text: "It is over.".into(),
            results: serde_json::Map::from_iter([
                ("last_us".into(), self.last.0.into()),
                ("unknown".into(), self.unknown.into()),
            ]),
        })
    }
}

/// Fails unless the log has a record of every step from its first one to the last.
pub(crate) fn assert_every_step(summary: &FlightSummary, log: &[LogItem]) -> Vec<u64> {
    let times: Vec<u64> = extras(log, "every-step/step")
        .iter()
        .filter_map(|item| match item {
            LogItem::Extra { time, .. } => Some(time.0),
            _ => None,
        })
        .collect();
    assert!(times.windows(2).all(|pair| pair[1] == pair[0].saturating_add(4_000)));
    let last = &summary.extension.as_ref().unwrap().1.results["last_us"];
    assert_eq!(times.last().copied(), last.as_u64());
    times
}

#[test]
fn the_step_that_disarms_is_recorded_too() {
    let output = folder("extension_disarms");
    let mission = output.join("mission.toml");
    fs::write(&mission, UP_AND_DOWN).unwrap();
    let mut config = one_line(VehicleKind::Multirotor, 1.0, &output);
    config.leg.clear();
    config.mission = Some(MissionSource { file: mission });
    let summary = run_extended(&config, &EveryStep, Table::new()).unwrap();
    let log = read_log(&output.join("flight.mcap"));
    assert_every_step(&summary, &log);

    // The extension knows what the autopilot knew after the step before, as long as it is armed.
    let known: Vec<_> = extras(&log, "every-step/step")
        .iter()
        .map(|item| {
            let LogItem::Extra { time, fields, .. } = item else {
                panic!("{item:?} is no record");
            };
            let known: Option<(u64, f64)> = serde_json::from_value(fields["known"].clone()).unwrap();
            known.map(|(solution_us, off_m)| (time.0 - solution_us, off_m))
        })
        .collect();
    let armed: Vec<_> = known.iter().copied().flatten().collect();
    assert!(armed.len() > 1_000 && armed.iter().all(|(late_us, off_m)| *late_us == 4_000 && *off_m < 10.0));
    // Before it was armed, there was nothing to know. Those steps are in no log, so the extension counted them.
    let unknown = summary.extension.as_ref().unwrap().1.results["unknown"].as_u64();
    assert!(unknown > Some(100), "{unknown:?}");
}

#[test]
fn a_flight_along_legs_knows_where_it_is_from_its_first_step() {
    let config = on_a_line("extension_legs");
    let summary = run_extended(&config, &EveryStep, Table::new()).unwrap();
    let log = read_log(&config.output.folder.join("flight.mcap"));
    let steps = assert_every_step(&summary, &log).len();
    let known: Vec<(u64, f64)> = extras(&log, "every-step/step")
        .iter()
        .filter_map(|item| match item {
            LogItem::Extra { time, fields, .. } => {
                let known: Option<(u64, f64)> = serde_json::from_value(fields["known"].clone()).unwrap();
                known.map(|(solution_us, off_m)| (time.0 - solution_us, off_m))
            }
            _ => None,
        })
        .collect();
    assert_eq!(known.len(), steps);
    assert_eq!(summary.extension.as_ref().unwrap().1.results["unknown"], json!(0));
    assert!(known.iter().all(|(late_us, off_m)| *late_us == 4_000 && *off_m < 10.0));
}

#[test]
fn a_record_cannot_have_a_field_that_the_log_adds() {
    for field in ["vehicle", "time_us"] {
        let error = Record::new("step", &json!({field: 1, "other": 2})).unwrap_err();
        let wanted = format!("the record `step` can't have a field `{field}`, which the log adds itself");
        assert_eq!(error.to_string(), wanted);
    }
    assert!(Record::new("step", &json!({"vehicles": 1})).is_ok());
}

/// Writes a record that it made by hand, with a field of the log's own.
struct ByHand;

impl Extension for ByHand {
    fn name(&self) -> &'static str {
        "by-hand"
    }

    fn begin(&self, _: Table, _: &RunStart) -> Result<Box<dyn Participant>, Cause> {
        Ok(Box::new(Self))
    }
}

impl Participant for ByHand {
    fn step(&mut self, step: &mut Step<'_>) -> Result<(), Cause> {
        step.records.push(Record {
            name: "step",
            fields: serde_json::Map::from_iter([("time_us".into(), 1.into())]),
        });
        Ok(())
    }
}

#[test]
fn a_record_made_by_hand_is_checked_on_its_way_to_the_log() {
    let error = run_extended(&on_a_line("extension_by_hand"), &ByHand, Table::new()).unwrap_err();
    let wanted =
        "the extension `by-hand` failed: the record `step` can't have a field `time_us`, which the log adds itself";
    assert!(error.to_string().contains(wanted), "{error}");
}

/// Counts how often it was asked to begin.
struct Counted(std::sync::atomic::AtomicU32);

impl Extension for Counted {
    fn name(&self) -> &'static str {
        "counted"
    }

    fn begin(&self, _: Table, _: &RunStart) -> Result<Box<dyn Participant>, Cause> {
        self.0.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        Ok(Box::new(Steps {
            last: Micros(0),
            unknown: 0,
        }))
    }
}

#[test]
fn an_extension_does_not_begin_a_flight_that_cannot_start() {
    let counted = Counted(std::sync::atomic::AtomicU32::new(0));
    let begun = || counted.0.load(std::sync::atomic::Ordering::Relaxed);
    // A vehicle can't have four IMUs. Along legs, and with a mission.
    let four = |config: &mut FlightConfig| {
        crate::common::change_sensors(config, |sensors| {
            sensors.imu = vec![brant_cli::config::ImuConfig::default(); 4];
        });
    };
    let mut on_legs = on_a_line("extension_refused_legs");
    four(&mut on_legs);
    let output = folder("extension_refused_mission");
    let mission = output.join("mission.toml");
    fs::write(&mission, UP_AND_DOWN).unwrap();
    let mut with_mission = one_line(VehicleKind::Multirotor, 1.0, &output);
    with_mission.leg.clear();
    with_mission.mission = Some(MissionSource { file: mission });
    let good = with_mission.clone();
    four(&mut with_mission);
    for config in [&on_legs, &with_mission] {
        let error = run_extended(config, &counted, Table::new()).unwrap_err();
        assert!(error.to_string().contains("sensors.imu"), "{error}");
        assert_eq!(begun(), 0);
    }
    run_extended(&good, &counted, Table::new()).unwrap();
    assert_eq!(begun(), 1);
}

#[test]
fn what_an_extension_adds_counts_when_the_first_imu_has_stopped() {
    let mut config = on_a_line("extension_imu_stopped");
    crate::common::change_sensors(&mut config, |sensors| {
        sensors.imu = vec![brant_cli::config::ImuConfig::default(); 3];
    });
    let brant_cli::config::FlightSource::Simulator { imu_failure, .. } = &mut config.source else {
        panic!("expected simulator source");
    };
    *imu_failure = vec![brant_cli::config::ImuFailureConfig {
        imu: 0,
        kind: brant_cli::config::ImuFailureKind::Stops,
        begin_s: 2.0,
        duration_s: None,
        gyro_rad_s: [0.0; 3],
        accel_m_s2: [0.0; 3],
    }];
    // No fixes from 4 to 10 s, so that the velocities that the fog adds count, long after the IMU stopped.
    let summary = run_extended(&config, &Fog, fog("from_s = 4.0\nuntil_s = 10.0")).unwrap();
    assert_eq!(summary.imu_switches.len(), 1, "{summary}");
    let added = summary
        .measurements
        .iter()
        .find(|summary| matches!(summary.kind, MeasurementKind::Velocity(_)))
        .unwrap();
    assert!(added.counts.accepted > 0 && added.counts.rejected == 0, "{added:?}");
}

/// An extension of this name that never begins.
struct Called(&'static str);

impl Extension for Called {
    fn name(&self) -> &'static str {
        self.0
    }

    fn begin(&self, _: Table, _: &RunStart) -> Result<Box<dyn Participant>, Cause> {
        Err("it only has a name".into())
    }
}

#[test]
fn a_name_that_a_config_file_uses_itself_is_refused() {
    let folder = folder("extension_reserved");
    // The file has no `[mission]`, and `map`, `goal` and `zone` are only in that of a drive.
    let path = write(&folder.join("flight.toml"), &file(VehicleKind::Multirotor, &folder));
    for name in [
        "arming",
        "controller",
        "estimator",
        "goal",
        "guidance",
        "leg",
        "map",
        "mavlink",
        "mission",
        "navigation",
        "output",
        "sensors",
        "source",
        "vehicle",
        "zone",
    ] {
        let errors = [
            FlightConfig::read_extended(&path, None, &Called(name)).unwrap_err(),
            DriveFile::read_extended(&path, None, &Called(name)).unwrap_err(),
            SailConfig::read_extended(&path, None, &Called(name)).unwrap_err(),
        ];
        for error in errors {
            assert!(
                matches!(&error, ConfigError::ReservedName { name: said } if said == name),
                "{error}"
            );
        }
    }
}
