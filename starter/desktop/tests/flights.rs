//! What the vehicle has to be able to do before it goes onto a board. Set the limits to what you need.

use vehicle::autopilot::navigation;
use vehicle::flight::fly;
use vehicle::numbers::VELOCITY_TIME_S;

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
