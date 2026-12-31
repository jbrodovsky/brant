//! What makes a comparison harder than one in which every sensor works.

use std::ops::Range;

use brant_cli::config::{FlightConfig, FlightSource, ImuFailureConfig, ImuFailureKind, OutageConfig};
use strapdown::{Micros, SensorEvent, SensorSample};

use crate::CompareError;
use crate::flight::Flight;

/// PX4 can't be told of a receiver that is later than this, in seconds.
const LATEST: f64 = 0.3;
/// A loss that lasts to the end of the flight is this long, in seconds: more than any flight.
const TO_THE_END: f64 = 10_000.0;

/// How the sensors are worse than the config says, for both autopilots alike. They can be combined, and the default is no
/// change.
///
/// A sensor that is lost is lost **in flight**. Brant is told its heading at the start, within 2 degrees, and PX4 finds
/// it with the magnetometer. So a flight without one from the beginning would say nothing.
#[derive(Clone, Copy, Debug, PartialEq, clap::Args)]
pub struct Degradation {
    /// GNSS is lost for so many seconds.
    #[arg(long, value_name = "SECONDS")]
    pub gnss_outage: Option<f64>,
    /// The magnetometer is lost until the end.
    #[arg(long)]
    pub no_mag: bool,
    /// How long after the lift-off a sensor is lost, in seconds.
    #[arg(long, value_name = "SECONDS", default_value_t = 40.0)]
    pub lost_after: f64,
    /// The factor on the noise of the IMU, all the time, in place of the `noise_scale` of the config's IMU. If the config
    /// states the noise itself, that grows as much as the factor does. Neither autopilot is told, but for `tell_noise`.
    #[arg(long, value_name = "FACTOR")]
    pub noisy_imu: Option<f64>,
    /// Tells Brant's estimator of the noisy IMU, as its owner would from the data sheet. PX4 stays as it is, because its
    /// own settings already allow for more noise than that.
    #[arg(long, requires = "noisy_imu")]
    pub tell_noise: bool,
    /// How many IMUs the vehicle carries, from 1 to 3, in place of the config's: all like the config's first, each with
    /// errors of its own. Each autopilot has a filter for each.
    #[arg(long, value_name = "NUMBER", value_parser = clap::value_parser!(u8).range(1..=3))]
    pub imus: Option<u8>,
    /// The first IMU fails in flight, until the end.
    #[arg(long, value_name = "KIND")]
    pub imu_failure: Option<ImuFailure>,
    /// How late the fixes come, in seconds, in place of the `delay_s` of the config's receiver. Both autopilots are told.
    #[arg(long, value_name = "SECONDS")]
    pub late_gnss: Option<f64>,
}

impl Default for Degradation {
    fn default() -> Self {
        Self {
            gnss_outage: None,
            no_mag: false,
            lost_after: 40.0,
            noisy_imu: None,
            tell_noise: false,
            imus: None,
            imu_failure: None,
            late_gnss: None,
        }
    }
}

impl Degradation {
    /// What the results call it, such as `gnss-outage-30s`.
    pub fn name(&self) -> String {
        let parts = [
            self.gnss_outage.map(|seconds| format!("gnss-outage-{seconds}s")),
            self.no_mag.then(|| "no-mag".to_owned()),
            self.noisy_imu
                .map(|factor| format!("noisy-imu-{factor}x{}", if self.tell_noise { "-told" } else { "" })),
            self.imus.map(|imus| format!("imus-{imus}")),
            self.imu_failure.map(|failure| format!("imu-{}", failure.name())),
            self.late_gnss
                .map(|seconds| format!("late-gnss-{:.0}ms", seconds * 1000.0)),
        ];
        let parts: Vec<_> = parts.into_iter().flatten().collect();
        if parts.is_empty() {
            "all-sensors".to_owned()
        } else {
            parts.join("+")
        }
    }

    /// `config` with everything that is worse from the start.
    ///
    /// # Errors
    ///
    /// Returns a [`CompareError`] if the config has an outage of its own, which is at another place of the route for each
    /// autopilot, or if PX4 can't be told how late the fixes are.
    pub fn apply(&self, config: &FlightConfig) -> Result<FlightConfig, CompareError> {
        let mut config = config.clone();
        let FlightSource::Simulator {
            gnss_outage,
            mag_outage,
            imu_failure,
            ..
        } = &config.source
        else {
            return Err(CompareError::Mission(
                "comparison needs a simulated flight, not a recording",
            ));
        };
        if gnss_outage.is_some() || mag_outage.is_some() || !imu_failure.is_empty() {
            return Err(CompareError::Mission(
                "leave the outages and failures to this program, which counts from the lift-off of each autopilot",
            ));
        }
        let mut sensors = config.sensors_on_board();
        if let Some(factor) = self.noisy_imu {
            let more = factor / sensors.imu.first().copied().unwrap_or_default().noise_scale;
            for imu in &mut sensors.imu {
                // Noise that the config states itself already has its factor in it.
                let more = factor / imu.noise_scale;
                multiply(&mut imu.accel_noise_m_s2_per_sqrt_hz, more);
                multiply(&mut imu.gyro_noise_rad_s_per_sqrt_hz, more);
                imu.noise_scale = factor;
            }
            if self.tell_noise {
                let estimator = &mut config.estimator;
                multiply(&mut estimator.accel_noise_m_s2_per_sqrt_hz, more);
                multiply(&mut estimator.gyro_noise_rad_s_per_sqrt_hz, more);
                multiply(&mut estimator.imu_noise_scale, more);
            }
        }
        if let Some(receiver) = &mut sensors.gnss {
            receiver.delay_s = self.late_gnss.unwrap_or(receiver.delay_s);
            if receiver.delay_s > LATEST {
                return Err(CompareError::Mission(
                    "PX4 takes no fixes that are more than 0.3 s late",
                ));
            }
        }
        if let Some(imus) = self.imus {
            let first = sensors.imu.first().copied().unwrap_or_default();
            sensors.imu = vec![first; usize::from(imus)];
        }
        if self.imu_failure.is_some() && sensors.imu.len() < 2 {
            return Err(CompareError::Mission(
                "an IMU can only fail if there is another one, so add `--imus 3`",
            ));
        }
        config.sensors = Some(sensors);
        Ok(config)
    }

    /// Whether a sensor is lost in flight.
    pub const fn has_losses(&self) -> bool {
        self.gnss_outage.is_some() || self.no_mag || self.imu_failure.is_some()
    }

    /// Adds the losses of a flight that lifts off at `lift_off` to `config`.
    pub(crate) fn lose(&self, config: &mut FlightConfig, lift_off: Micros) {
        let begin_s = lift_off.as_seconds() + self.lost_after;
        let outage = |duration_s| OutageConfig { begin_s, duration_s };
        if let FlightSource::Simulator {
            gnss_outage,
            mag_outage,
            imu_failure,
            ..
        } = &mut config.source
        {
            *gnss_outage = self.gnss_outage.map(outage);
            *mag_outage = self.no_mag.then(|| outage(TO_THE_END));
            *imu_failure = self.imu_failure.iter().map(|failure| failure.from(begin_s)).collect();
        }
    }

    /// Whether `event` is lost in a flight that lifted off at `lift_off`. It is the same as what [`lose`](Self::lose)
    /// does to Brant.
    pub(crate) fn withholds(&self, event: &SensorEvent, lift_off: Micros) -> bool {
        let duration = match event.sample {
            SensorSample::Gnss(_) => self.gnss_outage,
            SensorSample::Mag(_) => self.no_mag.then_some(TO_THE_END),
            _ => None,
        };
        let begin = lift_off.as_seconds() + self.lost_after;
        let lost = |duration: f64| -> Option<Range<Micros>> {
            Some(Micros::from_seconds(begin)?..Micros::from_seconds(begin + duration)?)
        };
        duration
            .and_then(lost)
            .is_some_and(|lost| lost.contains(&event.measured_at))
    }
}

/// Multiplies `number` by `factor`, if there is one.
fn multiply(number: &mut Option<f64>, factor: f64) {
    if let Some(number) = number {
        *number *= factor;
    }
}

/// How an IMU fails.
#[derive(Clone, Copy, Debug, PartialEq, Eq, clap::ValueEnum)]
pub enum ImuFailure {
    /// It sends nothing any more.
    Stops,
    /// It sends its last sample again and again.
    Sticks,
    /// Its gyroscope is off by 0.2 rad/s, or 11 degrees per second.
    Jumps,
    /// Its gyroscope gets worse by 0.01 rad/s every second.
    Drifts,
}

impl ImuFailure {
    const fn name(self) -> &'static str {
        match self {
            Self::Stops => "stops",
            Self::Sticks => "sticks",
            Self::Jumps => "jumps",
            Self::Drifts => "drifts",
        }
    }

    /// The failure of the first IMU from `begin_s` on.
    const fn from(self, begin_s: f64) -> ImuFailureConfig {
        let (kind, roll_rate) = match self {
            Self::Stops => (ImuFailureKind::Stops, 0.0),
            Self::Sticks => (ImuFailureKind::Sticks, 0.0),
            Self::Jumps => (ImuFailureKind::Jumps, 0.2),
            Self::Drifts => (ImuFailureKind::Drifts, 0.01),
        };
        ImuFailureConfig {
            imu: 0,
            kind,
            begin_s,
            duration_s: None,
            gyro_rad_s: [roll_rate, 0.0, 0.0],
            accel_m_s2: [0.0; 3],
        }
    }
}

/// When `flight` left the ground.
pub(crate) fn lift_off(flight: &Flight) -> Option<Micros> {
    flight
        .truth
        .iter()
        .find(|point| point.has_lifted_off())
        .map(|point| point.time)
}

#[cfg(test)]
mod tests {
    use strapdown::uom::si::f64::MagneticFluxDensity;
    use strapdown::{MagSample, Vec3};

    use super::*;

    fn config() -> FlightConfig {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/comparisons/box.toml");
        FlightConfig::read(path.as_ref()).unwrap()
    }

    fn seconds(seconds: f64) -> Micros {
        Micros::from_seconds(seconds).unwrap()
    }

    #[test]
    fn the_name_says_all_that_is_worse() {
        let mut degradation = Degradation::default();
        assert_eq!(degradation.name(), "all-sensors");
        degradation.gnss_outage = Some(30.0);
        assert_eq!(degradation.name(), "gnss-outage-30s");
        degradation.no_mag = true;
        degradation.noisy_imu = Some(20.0);
        degradation.late_gnss = Some(0.3);
        assert_eq!(
            degradation.name(),
            "gnss-outage-30s+no-mag+noisy-imu-20x+late-gnss-300ms"
        );
    }

    #[test]
    fn both_autopilots_lose_a_sensor_equally_long_after_their_lift_off() {
        let degradation = Degradation {
            no_mag: true,
            gnss_outage: Some(30.0),
            ..Degradation::default()
        };
        let mut config = config();
        degradation.lose(&mut config, seconds(14.0));
        let FlightSource::Simulator {
            gnss_outage,
            mag_outage,
            ..
        } = &config.source
        else {
            panic!("expected simulator source");
        };
        let (gnss, mag) = (gnss_outage.unwrap(), mag_outage.unwrap());
        assert!((gnss.begin_s - 54.0).abs() < 1e-9 && (gnss.duration_s - 30.0).abs() < 1e-9);
        assert!((mag.begin_s - 54.0).abs() < 1e-9);

        let is_lost = |time| {
            let sample = SensorSample::Mag(MagSample {
                field: Vec3::zeros(),
                sigma: MagneticFluxDensity::default(),
            });
            let event = SensorEvent {
                measured_at: seconds(time),
                available_at: seconds(time),
                sample,
            };
            degradation.withholds(&event, seconds(70.0))
        };
        assert_eq!([109.9, 110.0, 500.0].map(is_lost), [false, true, true]);
    }

    #[test]
    fn what_is_worse_from_the_start_is_in_the_config() {
        let degradation = Degradation {
            noisy_imu: Some(20.0),
            late_gnss: Some(0.25),
            ..Degradation::default()
        };
        let sensors = degradation.apply(&config()).unwrap().sensors.unwrap();
        let (imu, receiver) = (sensors.imu[0], sensors.gnss.unwrap());
        assert_eq!([imu.noise_scale, receiver.delay_s], [20.0, 0.25]);
    }

    #[test]
    fn only_brant_is_told_of_the_noise_and_only_if_asked() {
        let mut degradation = Degradation {
            noisy_imu: Some(20.0),
            ..Degradation::default()
        };
        let noise = |degradation: &Degradation| {
            let estimator = degradation.apply(&config()).unwrap().estimator;
            estimator.accel_noise_m_s2_per_sqrt_hz.unwrap()
        };
        let plain = config().estimator.accel_noise_m_s2_per_sqrt_hz.unwrap();
        assert!((noise(&degradation) - plain).abs() < 1e-12);
        degradation.tell_noise = true;
        // The config's sensors have a factor of 5.
        assert!((noise(&degradation) - 4.0 * plain).abs() < 1e-12);
        assert_eq!(degradation.name(), "noisy-imu-20x-told");
    }

    /// A config may state the noise itself, for the sensor, the estimator or both.
    #[test]
    fn noise_that_the_config_states_itself_is_scaled_too() {
        let mut config = config();
        let mut sensors = config.sensors_on_board();
        let stated = &mut sensors.imu[0];
        stated.accel_noise_m_s2_per_sqrt_hz = Some(0.01);
        stated.gyro_noise_rad_s_per_sqrt_hz = Some(0.002);
        config.sensors = Some(sensors);
        let degradation = Degradation {
            noisy_imu: Some(20.0),
            ..Degradation::default()
        };
        let imu = degradation.apply(&config).unwrap().sensors.unwrap().imu[0];
        // The config's sensors have a factor of 5.
        assert!((imu.accel_noise_m_s2_per_sqrt_hz.unwrap() - 0.04).abs() < 1e-12);
        assert!((imu.gyro_noise_rad_s_per_sqrt_hz.unwrap() - 0.008).abs() < 1e-12);
    }

    #[test]
    fn an_estimator_that_knows_its_imu_by_name_is_told_too() {
        let mut config = config();
        config.estimator.imu = Some(strapdown_physics::ImuModel::Bmi088.into());
        config.estimator.accel_noise_m_s2_per_sqrt_hz = None;
        config.estimator.gyro_noise_rad_s_per_sqrt_hz = None;
        config.estimator.imu_noise_scale = Some(5.0);
        let mut degradation = Degradation {
            noisy_imu: Some(20.0),
            ..Degradation::default()
        };
        for (is_told, scale) in [(false, 5.0), (true, 20.0)] {
            degradation.tell_noise = is_told;
            let told = degradation.apply(&config).unwrap().estimator;
            assert_eq!(told.imu_noise_scale, Some(scale));
        }
    }

    #[test]
    fn the_first_of_several_imus_fails_after_the_lift_off() {
        let mut degradation = Degradation {
            imus: Some(3),
            imu_failure: Some(ImuFailure::Drifts),
            ..Degradation::default()
        };
        assert_eq!(degradation.name(), "imus-3+imu-drifts");
        assert!(degradation.has_losses());
        let mut config = degradation.apply(&config()).unwrap();
        assert_eq!(config.sensors_on_board().imu.len(), 3);
        degradation.lose(&mut config, seconds(14.0));
        let FlightSource::Simulator { imu_failure, .. } = &config.source else {
            panic!("expected simulator source");
        };
        let [failure] = imu_failure[..] else {
            panic!("there is one failure");
        };
        assert_eq!((failure.imu, failure.kind), (0, ImuFailureKind::Drifts));
        assert!((failure.begin_s - 54.0).abs() < 1e-9 && failure.duration_s.is_none());

        // With one IMU, both would only fall.
        degradation.imus = None;
        assert!(degradation.apply(&self::config()).is_err());
    }

    #[test]
    fn without_a_degradation_the_config_stays() {
        assert_eq!(Degradation::default().apply(&config()).unwrap(), config());
    }

    #[test]
    fn what_would_not_be_the_same_for_both_is_refused() {
        let too_late = Degradation {
            late_gnss: Some(0.4),
            ..Degradation::default()
        };
        assert!(too_late.apply(&config()).is_err());
        let mut with_an_outage = config();
        if let FlightSource::Simulator { mag_outage, .. } = &mut with_an_outage.source {
            *mag_outage = Some(OutageConfig {
                begin_s: 60.0,
                duration_s: 10.0,
            });
        }
        assert!(Degradation::default().apply(&with_an_outage).is_err());
    }
}
