//! What the sections `[route]`, `[mapping]`, `[localization]` and `[manoeuvres]` say, as the settings of the crates that do it.

use brant_flight::DifferentialRobotManoeuvres;
use brant_map::{GridConfig, LocalizerConfig, MapperConfig, ScanOdometryConfig};
use brant_route::{GuideConfig, Unseen};
use brant_world::LidarRobot;
use strapdown::NavError;
use strapdown::uom::si::acceleration::meter_per_second_squared;
use strapdown::uom::si::angle::degree;
use strapdown::uom::si::angular_acceleration::radian_per_second_squared;
use strapdown::uom::si::angular_velocity::radian_per_second;
use strapdown::uom::si::f64::{Acceleration, Angle, AngularAcceleration, AngularVelocity, Length, Time, Velocity};
use strapdown::uom::si::length::meter;
use strapdown::uom::si::time::second;
use strapdown::uom::si::velocity::meter_per_second;

use super::DriveError;
use crate::config::{DriveRouteConfig, LocalizationConfig, ManoeuvresConfig, MappingConfig, UnseenGround};

/// What is wrong with a `section`.
fn wrong(section: &str, problem: impl Into<String>) -> DriveError {
    DriveError::Sensor {
        section: format!("[{section}]"),
        problem: problem.into(),
    }
}

/// Refuses each number that isn't finite and more than zero.
fn check_positive(section: &str, numbers: &[(&str, f64)]) -> Result<(), DriveError> {
    let is_wrong = |(_, number): &&(&str, f64)| !(number.is_finite() && *number > 0.0);
    numbers.iter().find(is_wrong).map_or(Ok(()), |(key, _)| {
        Err(wrong(section, format!("{key}: it must be finite and more than zero")))
    })
}

/// Refuses what no part of a scan can be.
fn check_overlap(section: &str, overlap: f64) -> Result<(), DriveError> {
    if overlap > 0.0 && overlap <= 1.0 {
        return Ok(());
    }
    Err(wrong(section, "smallest_overlap: it must be more than 0 and at most 1"))
}

fn as_whole(section: &'static str) -> impl Fn(NavError) -> DriveError {
    move |error| wrong(section, error.to_string())
}

/// What the guide of the robot goes by.
pub(super) fn guide(route: &DriveRouteConfig) -> Result<GuideConfig, DriveError> {
    let usual = GuideConfig::new(LidarRobot::radius());
    let margin = route.margin_m.map_or(usual.margin, Length::new::<meter>);
    let numbers = [
        ("clearance_m", route.clearance_m),
        ("margin_m", margin.get::<meter>()),
        ("speed_m_s", route.speed_m_s),
        ("turn_rate_rad_s", route.turn_rate_rad_s),
        ("acceleration_m_s2", route.acceleration_m_s2),
        ("braking_m_s2", route.braking_m_s2),
        ("turn_acceleration_rad_s2", route.turn_acceleration_rad_s2),
        ("nearness_m", route.nearness_m),
        ("alignment_deg", route.alignment_deg),
        ("replan_s", route.replan_s),
        ("patience_s", route.patience_s),
        ("look_ahead_s", route.look_ahead_s),
    ];
    check_positive("route", &numbers)?;
    let config = GuideConfig {
        speed: Velocity::new::<meter_per_second>(route.speed_m_s),
        turn_rate: AngularVelocity::new::<radian_per_second>(route.turn_rate_rad_s),
        acceleration: Acceleration::new::<meter_per_second_squared>(route.acceleration_m_s2),
        braking: Acceleration::new::<meter_per_second_squared>(route.braking_m_s2),
        turn_acceleration: AngularAcceleration::new::<radian_per_second_squared>(route.turn_acceleration_rad_s2),
        margin,
        room: Length::new::<meter>(route.clearance_m),
        nearness: Length::new::<meter>(route.nearness_m),
        alignment: Angle::new::<degree>(route.alignment_deg),
        replan: Time::new::<second>(route.replan_s),
        patience: Time::new::<second>(route.patience_s),
        speeds_tried: route.speeds_tried,
        turns_tried: route.turns_tried,
        look_ahead: Time::new::<second>(route.look_ahead_s),
        unseen: match route.unseen_ground {
            UnseenGround::Closed => Unseen::Closed,
            UnseenGround::Open => Unseen::Open,
        },
        ..usual
    };
    config.check().map_err(as_whole("route"))?;
    Ok(config)
}

/// What the robot maps with.
pub(super) fn mapper(mapping: &MappingConfig) -> Result<MapperConfig, DriveError> {
    let numbers = [
        ("cell_m", mapping.cell_m),
        ("drift_m", mapping.drift_m),
        ("heading_drift_deg", mapping.heading_drift_deg),
        ("smallest_loop_m", mapping.smallest_loop_m),
    ];
    check_positive("mapping", &numbers)?;
    check_overlap("mapping", mapping.smallest_overlap)?;
    let config = MapperConfig {
        odometry: ScanOdometryConfig {
            smallest_overlap: mapping.smallest_overlap,
            ..ScanOdometryConfig::default()
        },
        grid: GridConfig {
            cell: Length::new::<meter>(mapping.cell_m),
            hit: mapping.hit_probability,
            miss: mapping.miss_probability,
            surest: mapping.surest_probability,
            ..GridConfig::default()
        },
        drift: Length::new::<meter>(mapping.drift_m),
        heading_drift: Angle::new::<degree>(mapping.heading_drift_deg),
        smallest_loop: Length::new::<meter>(mapping.smallest_loop_m),
    };
    config.check().map_err(as_whole("mapping"))?;
    Ok(config)
}

/// What the robot finds itself with on a map that it has.
pub(super) fn localizer(localization: &LocalizationConfig) -> Result<LocalizerConfig, DriveError> {
    let numbers = [
        ("drift_m", localization.drift_m),
        ("heading_drift_deg", localization.heading_drift_deg),
        ("map_error_m", localization.map_error_m),
    ];
    check_positive("localization", &numbers)?;
    check_overlap("localization", localization.smallest_overlap)?;
    Ok(LocalizerConfig {
        drift: Length::new::<meter>(localization.drift_m),
        heading_drift: Angle::new::<degree>(localization.heading_drift_deg),
        map_error: Length::new::<meter>(localization.map_error_m),
        smallest_overlap: localization.smallest_overlap,
        ..LocalizerConfig::default()
    })
}

/// How the autopilot of the robot drives.
pub(super) fn manoeuvres(config: &ManoeuvresConfig) -> Result<DifferentialRobotManoeuvres, DriveError> {
    let numbers = [
        ("line_speed_m_s", config.line_speed_m_s),
        ("slowing_time_s", config.slowing_time_s),
        ("arrival_distance_m", config.arrival_distance_m),
        ("still_speed_m_s", config.still_speed_m_s),
        ("still_time_s", config.still_time_s),
        ("waiting_time_s", config.waiting_time_s),
    ];
    check_positive("manoeuvres", &numbers)?;
    Ok(to_manoeuvres(config))
}

pub(super) fn to_manoeuvres(config: &ManoeuvresConfig) -> DifferentialRobotManoeuvres {
    let seconds = Time::new::<second>;
    DifferentialRobotManoeuvres {
        line_speed: Velocity::new::<meter_per_second>(config.line_speed_m_s),
        slowing_time: seconds(config.slowing_time_s),
        arrival_distance: Length::new::<meter>(config.arrival_distance_m),
        still_speed: Velocity::new::<meter_per_second>(config.still_speed_m_s),
        still_time: seconds(config.still_time_s),
        waiting_time: seconds(config.waiting_time_s),
    }
}

#[cfg(test)]
mod tests {
    use brant_map::{LocalizerConfig, MapperConfig};
    use brant_route::GuideConfig;
    use brant_world::LidarRobot;

    use super::{guide, localizer, manoeuvres, mapper};
    use crate::config::{DriveRouteConfig, LocalizationConfig, ManoeuvresConfig, MappingConfig};

    /// To the last bit, or each drive would change.
    #[test]
    fn a_config_that_says_nothing_is_what_the_crates_have() {
        let usual = GuideConfig::new(LidarRobot::radius());
        assert_eq!(guide(&DriveRouteConfig::default()).unwrap(), usual);
        assert_eq!(mapper(&MappingConfig::default()).unwrap(), MapperConfig::default());
        let localization = LocalizationConfig::default();
        assert_eq!(localizer(&localization).unwrap(), LocalizerConfig::default());
    }

    #[test]
    fn each_wrong_number_is_refused_by_its_name() {
        let route = |change: fn(&mut DriveRouteConfig)| {
            let mut config = DriveRouteConfig::default();
            change(&mut config);
            guide(&config).unwrap_err().to_string()
        };
        assert_eq!(
            route(|config| config.braking_m_s2 = 0.0),
            "[route]: braking_m_s2: it must be finite and more than zero"
        );
        assert!(route(|config| config.margin_m = Some(f64::NAN)).starts_with("[route]: margin_m:"));
        assert!(route(|config| config.turns_tried = 2).contains("from 3 to 100"));
        let mapping = MappingConfig {
            hit_probability: 0.4,
            ..MappingConfig::default()
        };
        let error = mapper(&mapping).unwrap_err().to_string();
        assert!(
            error.starts_with("[mapping]: ") && error.contains("grid probabilities"),
            "{error}"
        );
        let localization = LocalizationConfig {
            smallest_overlap: 1.5,
            ..LocalizationConfig::default()
        };
        assert_eq!(
            localizer(&localization).unwrap_err().to_string(),
            "[localization]: smallest_overlap: it must be more than 0 and at most 1"
        );
        let slow = ManoeuvresConfig {
            line_speed_m_s: -1.0,
            ..ManoeuvresConfig::default()
        };
        assert!(manoeuvres(&slow).unwrap_err().to_string().contains("line_speed_m_s"));
    }
}
