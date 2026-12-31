//! How often a log gets what is on the wires of the control loops.

use serde::Deserialize;
use strapdown::Micros;

/// Writes the signals of the control loops into the log, for a program that shows them as a block diagram.
///
/// [`signals`](mod@crate::signals) says what the log has then. The vehicle does the same with and without it.
///
/// # Examples
///
/// ```
/// use brant_cli::config::SignalsConfig;
///
/// let config: SignalsConfig = toml::from_str("rate_hz = 20.0")?;
/// assert_eq!(config, SignalsConfig { rate_hz: 20.0 });
/// # Ok::<(), toml::de::Error>(())
/// ```
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SignalsConfig {
    /// How many times per second of the run the signals are written. More than the vehicle takes steps is no use: 250 for
    /// one that flies. At 10, a minute of flight adds about 3 MB.
    /// Unit: hertz. Default: required.
    pub rate_hz: f64,
}

impl SignalsConfig {
    /// The time from one writing to the next, or `None` if the rate can't be used.
    pub(crate) fn interval(self) -> Option<Micros> {
        (self.rate_hz.is_finite() && self.rate_hz > 0.0).then(|| Micros::from_seconds(1.0 / self.rate_hz))?
    }
}
