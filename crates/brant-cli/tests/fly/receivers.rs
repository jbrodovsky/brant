//! Vehicles with several GNSS receivers, and the navigators that use them.

use brant_cli::config::{
    EstimatorKind, FlightConfig, FlightSource, GnssDriftConfig, OutageConfig, Scheme, VehicleKind,
};
use brant_cli::fly::{self, FlightRecord, FlightSummary};
use brant_cli::results;
use brant_msgs::message::OutsideStatus;
use serde_json::Value;
use strapdown::uom::si::length::meter;
use strapdown::{Micros, SensorSample};
use strapdown_cli::log::LogItem;

use crate::common::{assert_all_kinds_accepted, change_receiver, change_sensors, folder, one_line, read_log};

const VEHICLES: [VehicleKind; 2] = [VehicleKind::Multirotor, VehicleKind::FixedWing];
const SCHEMES: [Scheme; 3] = [Scheme::Single, Scheme::Federated, Scheme::Cascaded];

/// So many seconds straight ahead with three receivers and this scheme.
fn with_receivers(vehicle: VehicleKind, scheme: Scheme, seconds: f64, name: &str) -> FlightConfig {
    let mut config = one_line(vehicle, seconds, &folder(name));
    change_receiver(&mut config, |gnss| gnss.receivers = 3);
    config.estimator.kind = EstimatorKind::Ekf;
    config.estimator.scheme = scheme;
    // As a config file has it that says nothing of errors that last. Without this, the first receiver alone is taken to have them.
    config.estimator.gnss_lasting_error_ned_m = Some([0.0; 3]);
    config
}

fn largest_error(summary: &FlightSummary) -> f64 {
    summary.position_error.size.largest.get::<meter>()
}

/// The time and the receiver of each position of GNSS in the log.
fn fixes(config: &FlightConfig) -> Vec<(Micros, u8)> {
    let items = read_log(&config.output.folder.join("flight.mcap"));
    let fix = |item: &LogItem| match item {
        LogItem::Event(event) => match event.sample {
            SensorSample::Gnss(_) => Some((event.measured_at, 0)),
            SensorSample::Position(fix) => Some((event.measured_at, fix.source.0)),
            _ => None,
        },
        _ => None,
    };
    items.iter().filter_map(fix).collect()
}

/// The last thing that the log says of the sources of positions.
fn last_sources(config: &FlightConfig) -> OutsideStatus {
    let items = read_log(&config.output.folder.join("flight.mcap"));
    let sources = |item: &LogItem| match FlightRecord::from_item(item).unwrap() {
        Some(FlightRecord::Sources(sources)) => Some(sources),
        _ => None,
    };
    items.iter().rev().find_map(sources).unwrap()
}

fn refusal(config: &FlightConfig) -> String {
    fly::run(config).unwrap_err().to_string()
}

#[test]
fn a_vehicle_with_three_receivers_flies_with_each_scheme() {
    for vehicle in VEHICLES {
        for scheme in SCHEMES {
            let name = format!("receivers_{vehicle:?}_{scheme:?}");
            let config = with_receivers(vehicle, scheme, 12.0, &name);
            let summary = fly::run(&config).unwrap();
            assert!(largest_error(&summary) < 6.0, "{name}: {summary}");
            assert_all_kinds_accepted(&config, &summary);
            let fixes = fixes(&config);
            for receiver in 0..3 {
                let count = fixes.iter().filter(|(_, sender)| *sender == receiver).count();
                assert!(count >= 11, "{name}: {count} of receiver {receiver}");
            }
        }
    }
}

#[test]
fn an_outage_silences_every_receiver() {
    let mut config = with_receivers(VehicleKind::Multirotor, Scheme::Single, 12.0, "receivers_outage");
    let FlightSource::Simulator { gnss_outage, .. } = &mut config.source else {
        panic!("expected simulator source");
    };
    *gnss_outage = Some(OutageConfig {
        begin_s: 3.0,
        duration_s: 6.0,
    });
    fly::run(&config).unwrap();
    let outage = Micros(3_000_000)..Micros(9_000_000);
    let fixes = fixes(&config);
    assert_ne!(fixes.len(), 0);
    assert!(!fixes.iter().any(|(time, _)| outage.contains(time)), "{fixes:?}");
}

/// Together, all receivers are weighed alike. One navigator for each can tell which one is wrong.
#[test]
fn only_a_federation_leaves_out_a_receiver_that_goes_wrong() {
    for receiver in [0, 1] {
        let [single, federated] = [Scheme::Single, Scheme::Federated].map(|scheme| {
            let name = format!("receivers_drift_{receiver}_{scheme:?}");
            let mut config = with_receivers(VehicleKind::Multirotor, scheme, 60.0, &name);
            let FlightSource::Simulator { gnss_drift, .. } = &mut config.source else {
                panic!("expected simulator source");
            };
            *gnss_drift = Some(GnssDriftConfig {
                receiver,
                drift_ned_m_s: [1.0, 0.0, 0.0],
                begin_s: 10.0,
                duration_s: None,
            });
            (fly::run(&config).unwrap(), config)
        });
        let ((single, _), (federated, config)) = (single, federated);
        assert_eq!(single.receivers_left_out, []);
        let [left_out] = federated.receivers_left_out[..] else {
            panic!("{federated}");
        };
        assert_eq!((left_out.receiver, left_out.until), (receiver, None));
        assert!((10.0..30.0).contains(&left_out.since.as_seconds()), "{federated}");
        assert!(federated.to_string().contains(&left_out.to_string()), "{federated}");
        let results = &results::flight(&federated, None)["receivers_left_out"][0];
        assert_eq!(
            (&results["receiver"], &results["until_s"]),
            (&receiver.into(), &Value::Null)
        );
        let mut expected = [None; 3];
        expected[usize::from(receiver)] = Some(left_out.since.0);
        assert_eq!(last_sources(&config).receivers_left_out_us, expected);

        let [single, federated] = [single, federated].map(|summary| summary.position_error.size.rms.get::<meter>());
        assert!(federated < 1.5 && single > 2.0 * federated, "{single} {federated}");
    }
}

#[test]
fn a_scheme_without_its_receivers_is_refused() {
    let name = "receivers_refused";
    for (scheme, receivers, needed) in [(Scheme::Federated, 2, 3), (Scheme::Cascaded, 1, 2)] {
        let mut config = with_receivers(VehicleKind::Multirotor, scheme, 1.0, name);
        change_receiver(&mut config, |gnss| gnss.receivers = receivers);
        let expected = format!(
            "scheme: `{}` needs {needed} GNSS receivers, and the vehicle has {receivers}",
            scheme.name()
        );
        assert!(refusal(&config).contains(&expected), "{}", refusal(&config));
    }
    let mut config = with_receivers(VehicleKind::Multirotor, Scheme::Federated, 1.0, name);
    change_sensors(&mut config, |sensors| sensors.imu = vec![sensors.imu[0]; 2]);
    let problem = refusal(&config);
    assert!(problem.contains("scheme: `federated` is for one IMU"), "{problem}");
}

#[test]
fn receivers_that_do_not_exist_are_refused() {
    let mut config = with_receivers(VehicleKind::Multirotor, Scheme::Single, 1.0, "receivers_missing");
    for receivers in [0, 4] {
        change_receiver(&mut config, |gnss| gnss.receivers = receivers);
        let problem = refusal(&config);
        assert!(problem.contains("receivers: it has to be from 1 to 3"), "{problem}");
    }
    change_receiver(&mut config, |gnss| gnss.receivers = 2);
    let FlightSource::Simulator { gnss_drift, .. } = &mut config.source else {
        panic!("expected simulator source");
    };
    *gnss_drift = Some(GnssDriftConfig {
        receiver: 2,
        drift_ned_m_s: [0.1, 0.0, 0.0],
        begin_s: 0.0,
        duration_s: None,
    });
    let problem = refusal(&config);
    assert!(problem.contains("receiver: the vehicle has 2"), "{problem}");
}

#[test]
fn an_estimator_on_the_full_state_flies() {
    for vehicle in VEHICLES {
        let mut config = with_receivers(vehicle, Scheme::Single, 12.0, &format!("full_state_{vehicle:?}"));
        config.estimator.kind = EstimatorKind::FullStateEkf;
        let summary = fly::run(&config).unwrap();
        assert!(largest_error(&summary) < 6.0, "{summary}");
        assert_all_kinds_accepted(&config, &summary);
    }
}
