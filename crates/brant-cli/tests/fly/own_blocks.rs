//! Flights whose filter has a block of states that the program brings.

use std::fs;
use std::path::PathBuf;

use brant_cli::config::{
    ConfigError, FlightConfig, LocalFrameConfig, MissionSource, PoseSensorConfig, SailConfig, SensorsConfig,
    VehicleKind,
};
use brant_cli::extension::{BlockKind, Cause, Extension, OwnBlock, Participant, RunStart, Table};
use brant_cli::fly::check;
use brant_cli::{settings, states, timing};
use serde::Deserialize;
use serde_json::json;
use strapdown::nalgebra::Matrix1;
use strapdown::uom::si::f64::Time;
use strapdown::{NoCustom, OutsideBlock, OutsideStates, StateBlock};
use strapdown_cli::config::BlockRole;

use crate::common::{file, folder};

/// Something slow that nothing shows.
#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(default, deny_unknown_fields)]
struct Drift {
    start_m: f64,
}

impl Default for Drift {
    fn default() -> Self {
        Self { start_m: 0.5 }
    }
}

impl OutsideBlock<1> for Drift {
    const STATES: &'static OutsideStates = &OutsideStates {
        name: "drift",
        states: &[("far", "m")],
    };

    fn start_covariance(&self) -> Matrix1<f64> {
        Matrix1::new(self.start_m * self.start_m)
    }

    fn process_noise(&self, _: Time) -> Matrix1<f64> {
        Matrix1::zeros()
    }
}

impl OwnBlock<1> for Drift {
    type Measurement = NoCustom;

    const SEEN_WITH: &'static [StateBlock] = &[];
}

/// A program with two blocks of these names, and nothing else.
struct With([&'static str; 2]);

impl Extension for With {
    fn name(&self) -> &'static str {
        "drifts"
    }

    fn blocks(&self) -> Vec<BlockKind> {
        let schema = json!({"properties": {"start_m": {"type": "number"}}});
        self.0
            .map(|key| BlockKind::new::<Drift, 1>(key).with_schema(schema.clone()))
            .into()
    }

    fn begin(&self, _: Table, _: &RunStart) -> Result<Box<dyn Participant>, Cause> {
        Err("it doesn't take part".into())
    }
}

const DRIFTS: With = With(["drift", "other_drift"]);

/// The file of a flight with an EKF, whose `[estimator.blocks]` has this `text`.
fn flight(name: &str, text: &str) -> PathBuf {
    let folder = folder(name);
    let path = folder.join("flight.toml");
    let plain = file(VehicleKind::Multirotor, &folder).replace("kind = \"ukf\"", "kind = \"ekf\"");
    fs::write(&path, format!("{plain}\n{text}")).unwrap();
    path
}

fn read(name: &str, text: &str) -> Result<FlightConfig, ConfigError> {
    FlightConfig::read_extended(&flight(name, text), None, &DRIFTS).map(|read| read.config)
}

#[test]
fn a_config_names_the_block_like_any_other() {
    let config = read(
        "own_block_named",
        "[estimator.blocks.drift]\nrole = \"considered\"\nstart_m = 0.25\n",
    )
    .unwrap();
    let own = config.estimator.own_states.as_ref().unwrap();
    assert_eq!((own.states().name, own.role()), ("drift", BlockRole::Considered));
    assert!(format!("{own:?}").contains("0.25"), "{own:?}");
    // Every IMU has a filter with it.
    let estimators = config.estimators();
    assert!(estimators.iter().all(|estimator| estimator.own_states.is_some()));

    let plain = read("own_block_none", "").unwrap();
    assert_eq!(plain.estimator.own_states, None);
    let usual = read("own_block_usual", "[estimator.blocks.drift]\n").unwrap();
    assert_eq!(usual.estimator.own_states.unwrap().role(), BlockRole::Estimated);
}

#[test]
fn what_cannot_be_used_is_refused_by_name() {
    let refusal = |name, text| read(name, text).unwrap_err().to_string();
    let error = refusal("own_block_key", "[estimator.blocks.drift]\nstart = 1.0\n");
    assert!(
        error.contains("[estimator.blocks.drift]: unknown field `start`"),
        "{error}"
    );
    let error = refusal("own_block_role", "[estimator.blocks.drift]\nrole = \"guessed\"\n");
    assert!(
        error.contains("[estimator.blocks.drift]: unknown variant `guessed`"),
        "{error}"
    );
    let error = refusal(
        "own_block_two",
        "[estimator.blocks.drift]\n[estimator.blocks.other_drift]\n",
    );
    assert!(error.contains("`drift` is one too"), "{error}");
    // Another program doesn't know it.
    let path = flight("own_block_unknown", "[estimator.blocks.drift]\n");
    let error = FlightConfig::read(&path).unwrap_err().to_string();
    assert!(error.contains("unknown field `drift`"), "{error}");
}

#[test]
fn a_key_that_the_config_has_itself_is_refused() {
    let path = flight("own_block_reserved", "");
    let taken = With(["drift", "wind"]);
    let errors = [
        FlightConfig::read_extended(&path, None, &taken).unwrap_err(),
        SailConfig::read_extended(&path, None, &taken).unwrap_err(),
    ];
    for error in errors {
        assert!(
            matches!(&error, ConfigError::ReservedBlock { key } if key == "wind"),
            "{error}"
        );
    }
}

#[test]
fn the_lists_of_the_filter_have_it() {
    let path = flight("own_block_lists", "[estimator.blocks.drift]\n");
    let filters = states::read(&path, Some(&DRIFTS)).unwrap();
    let is_there = |filter: &states::FilterOfImu| filter.filter.states.iter().any(|state| state.block == "drift");
    assert!(filters.iter().all(is_there), "{filters:?}");
    let settings = settings::read(&path, Some(&DRIFTS)).unwrap();
    assert_eq!(settings[0].own_states.unwrap().name, "drift");
    timing::read(&path, Some(&DRIFTS)).unwrap();
}

/// The navigator for a room has its own states, so the block would be in the config and in nothing else.
#[test]
fn a_vehicle_in_a_room_has_no_use_for_it() {
    let config = read("own_block_room", "[estimator.blocks.drift]\n").unwrap();
    let mission = folder("own_block_room_mission").join("mission.toml");
    let items = "[[item]]\nkind = \"take-off\"\nheight_m = 1.5\n[[item]]\nkind = \"land\"\n";
    fs::write(&mission, items).unwrap();
    let mut config = FlightConfig {
        local_frame: Some(LocalFrameConfig::seen_by(PoseSensorConfig::motion_capture())),
        sensors: Some(SensorsConfig::indoors()),
        mission: Some(MissionSource { file: mission }),
        leg: Vec::new(),
        ..config
    };
    let refused = check(&config).unwrap_err().to_string();
    assert!(
        refused.contains("[estimator]: blocks") && refused.contains("`drift`"),
        "{refused}"
    );
    config.estimator.own_states = None;
    check(&config).unwrap();
}
