//! What the vehicle has to be able to do before it goes onto a board. Set the limits to what you need.

use vehicle::autopilot::navigation;
use vehicle::flight::{FlightError, Summary, fly, fly_in};
use vehicle::numbers::VELOCITY_TIME_S;
use vehicle::world::{sensor_errors, standing_with};

#[test]
fn it_flies_the_square_and_lands_with_any_sensor_errors() {
    for seed in 1..=8 {
        let summary = fly(seed, VELOCITY_TIME_S, navigation, |_| {}).unwrap();
        assert!(summary.off_the_lines_m < 5.0, "{seed}: {summary:?}");
        assert!(summary.landed_off_m < 5.0, "{seed}: {summary:?}");
        assert!(summary.touchdown_m_s < 1.0, "{seed}: {summary:?}");
        assert!(summary.at_the_limit_percent < 5.0, "{seed}: {summary:?}");
    }
}

/// Without this, a wrong number can't be told from bad luck.
#[test]
fn the_same_seed_gives_the_same_flight() {
    let [first, second] = [(); 2].map(|()| fly(3, VELOCITY_TIME_S, navigation, |_| {}).unwrap());
    assert_eq!(first, second);
}

/// Flies with an IMU that has so many times the noise that the navigation is told in `world.rs`.
fn fly_with_noise(times: f64, seed: u64) -> Result<Summary, FlightError> {
    let mut errors = sensor_errors();
    errors.imu.accel_noise = errors.imu.accel_noise * times;
    errors.imu.gyro_noise = errors.imu.gyro_noise * times;
    fly_in(standing_with(errors, seed)?, VELOCITY_TIME_S, navigation, |_| {})
}

#[test]
fn it_flies_with_a_noisier_imu_and_says_so() {
    assert_eq!(fly_with_noise(1.0, 1).unwrap().noisy_imu, None);
    for seed in 1..=4 {
        let summary = fly_with_noise(4.0, seed).unwrap();
        let excess = summary.noisy_imu.unwrap().excess;
        assert!((excess.gyro - 4.0).abs() < 1.0, "{seed}: {excess}");
        assert!(summary.off_the_lines_m < 7.0, "{seed}: {summary:?}");
        assert!(summary.landed_off_m < 7.0, "{seed}: {summary:?}");
        assert!(summary.touchdown_m_s < 1.5, "{seed}: {summary:?}");
    }
}

#[test]
fn it_stays_on_the_ground_with_an_imu_that_is_much_too_noisy() {
    let error = fly_with_noise(8.0, 1).unwrap_err();
    assert!(matches!(error, FlightError::Refused(_)), "{error}");
    assert!(error.to_string().contains("IMU"), "{error}");
}
