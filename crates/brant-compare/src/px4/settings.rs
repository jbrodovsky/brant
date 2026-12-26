//! Which of PX4's parameters differ from its own for the x500, and why.

use brant_cli::config::FlightConfig;

/// PX4's number for its x500.
pub(super) const AIRFRAME: &str = "4001";

/// The speeds of a rotor at a command of 0 and of 1, in rad/s. They are `SIM_GZ_EC_MIN1` and `SIM_GZ_EC_MAX1` of PX4's
/// x500, which its own simulation uses in the same way.
pub(super) const ROTOR_SPEEDS: [f64; 2] = [150.0, 1000.0];

/// PX4's own `EKF2_DELAY_MAX`, in milliseconds.
const LONGEST_DELAY: f64 = 200.0;

/// A parameter of PX4 that a comparison sets.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Setting {
    /// Its name.
    pub name: &'static str,
    /// Its value.
    pub value: String,
    /// Why it isn't what it is by itself.
    pub reason: &'static str,
}

/// All that a flight in the world of `config` sets. **No gain, limit or noise is among them:** PX4 flies its own x500
/// with its own tuning.
pub fn settings(config: &FlightConfig) -> Vec<Setting> {
    let receiver = config.sensors_on_board().gnss.unwrap_or_default();
    let [forward, right, down] = receiver.lever_arm_m;
    let setting = |name, value: String, reason| Setting { name, value, reason };
    let motor = "the motors go to this simulator, in PX4's own order";
    let antenna = "where the antenna is, which Brant is told too";
    let delay = receiver.delay_s * 1000.0;
    let mut settings = vec![
        setting("PWM_MAIN_FUNC1", "101".to_owned(), motor),
        setting("PWM_MAIN_FUNC2", "102".to_owned(), motor),
        setting("PWM_MAIN_FUNC3", "103".to_owned(), motor),
        setting("PWM_MAIN_FUNC4", "104".to_owned(), motor),
        setting(
            "SENS_GPS0_DELAY",
            format!("{delay:.0}"),
            "how late the fixes come, which Brant reads from their time stamps",
        ),
        setting("SENS_GPS0_OFFX", forward.to_string(), antenna),
        setting("SENS_GPS0_OFFY", right.to_string(), antenna),
        setting("SENS_GPS0_OFFZ", down.to_string(), antenna),
    ];
    if delay > LONGEST_DELAY {
        settings.push(setting(
            "EKF2_DELAY_MAX",
            format!("{delay:.0}"),
            "PX4 says that it has to be at least as long as the delay of the latest sensor",
        ));
    }
    settings
}
