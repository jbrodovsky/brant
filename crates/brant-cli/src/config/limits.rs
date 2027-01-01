//! How well a vehicle has to know its own state before it sets out, and on its way.

use serde::Deserialize;
use strapdown::HealthLimits;
use strapdown::uom::si::angle::degree;
use strapdown::uom::si::length::meter;
use strapdown::uom::si::velocity::meter_per_second;

/// How well a waiting vehicle has to know its own state, by its own account, before it takes off or sets out. Each limit is a standard
/// deviation.
///
/// **It is the only thing that counts: no limit asks which sensors there are.** A vehicle without GNSS, or with an IMU alone, can go if
/// its state is certain enough. If it isn't, the vehicle says which part of it is too uncertain.
///
/// A key that is left out has the limit of the vehicle. Outdoors, that is one which an ordinary receiver meets. A worse one is off by more
/// for minutes on end. The estimator states that, by its `gnss_lasting_error_ned_m`, and then the vehicle only takes off if these numbers
/// allow for it. In a local frame, the limits are those of a room or a harbour, which are much stricter.
///
/// It also says how much noisier than stated the IMU may be.
#[derive(Clone, Copy, Debug, Default, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct ArmingConfig {
    /// The largest standard deviation of the position on the level, to the north and to the east together, in metres.
    /// Unit: metres. Default: 3 m, 10 cm for a flight in a local frame, 47 cm for a robot.
    pub position_m: Option<f64>,
    /// The largest standard deviation of the height, in metres. Not for a robot, which stays on its floor.
    /// Unit: metres. Default: 5 m, or 15 cm for a flight in a local frame.
    pub height_m: Option<f64>,
    /// The largest standard deviation of the velocity, in m/s.
    /// Unit: m/s. Default: 0.5 m/s, or 0.2 m/s for a flight in a local frame.
    pub velocity_m_s: Option<f64>,
    /// The largest standard deviation of how it leans, in degrees. Not for a robot.
    /// Unit: degrees. Default: 2 degrees.
    pub tilt_deg: Option<f64>,
    /// The largest standard deviation of the heading, in degrees. A vehicle that nothing shows its heading, and that was told none,
    /// is uncertain by 104 degrees. **It only goes if you allow that here and in `[failsafe]`, and it goes in any direction.**
    /// Unit: degrees. Default: 15 degrees, or 10 degrees for a flight in a local frame.
    pub heading_deg: Option<f64>,
    /// How many times the noise that `[estimator]` states each IMU may have, while the vehicle stands. The estimator is
    /// told the noise that was measured then, if that is more. With 1, no noise is measured, and an IMU that
    /// is clearly noisier keeps the vehicle on the ground. `None` is [5](Self::USUAL_MOST_IMU_NOISE).
    ///
    /// It can't be set in a local frame or for a robot, because no noise is measured there.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub most_imu_noise: Option<f64>,
}

impl ArmingConfig {
    /// The limits of the vehicle.
    pub const USUAL: Self = Self {
        position_m: None,
        height_m: None,
        velocity_m_s: None,
        tilt_deg: None,
        heading_deg: None,
        most_imu_noise: None,
    };

    /// The [`most_imu_noise`](Self::most_imu_noise) on the Earth if nobody says another.
    pub const USUAL_MOST_IMU_NOISE: f64 = 5.0;

    /// How many times its stated noise an IMU may have on the Earth.
    pub(crate) fn most_noise(&self) -> f64 {
        self.most_imu_noise.unwrap_or(Self::USUAL_MOST_IMU_NOISE)
    }

    /// Whether every number is the usual one of a flight on the Earth, also if it is written out.
    pub(crate) fn is_usual(&self) -> bool {
        let usual = HealthLimits::default();
        [
            (self.position_m, usual.position.get::<meter>()),
            (self.height_m, usual.height.get::<meter>()),
            (self.velocity_m_s, usual.velocity.get::<meter_per_second>()),
            (self.tilt_deg, usual.tilt.get::<degree>()),
            (self.heading_deg, usual.heading.get::<degree>()),
            (self.most_imu_noise, Self::USUAL_MOST_IMU_NOISE),
        ]
        .into_iter()
        .all(|(number, usual)| number.is_none_or(|number| (number - usual).abs() < 1e-9))
    }
}

/// How uncertain the navigation of a vehicle can get on its way until it counts as lost. An aircraft then comes down where it is, and
/// a boat or a robot stops. Each limit is a standard deviation.
///
/// A key that is left out has the limit of the vehicle, which depends on whether it is in a local frame. Nothing here may be stricter
/// than its counterpart in `[arming]`, or the vehicle would set out and be lost at once.
///
/// **Wider limits keep a vehicle going that knows less and less where it is.** Its fences move with that error.
#[derive(Clone, Copy, Debug, Default, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct FailsafeConfig {
    /// Of the position on the level, to the north and to the east together, in metres.
    /// Unit: metres. Default: 50 m for an aircraft, 10 m for a boat. In a local frame 15 cm and 2 m. For a robot 51 cm, or 50 m if
    /// `unseen_ground` is `"open"`.
    pub position_m: Option<f64>,
    /// Of the height, in metres. Not for a robot, which stays on its floor.
    /// Unit: metres. Default: 20 m, or 25 cm for a flight in a local frame.
    pub height_m: Option<f64>,
    /// Of the velocity, in m/s.
    /// Unit: m/s. Default: 5 m/s. In a local frame 0.5 m/s. For a robot 1 m/s, or 5 m/s if `unseen_ground` is `"open"`.
    pub velocity_m_s: Option<f64>,
    /// Of how it leans, in degrees. Not for a robot.
    /// Unit: degrees. Default: 5 degrees.
    pub tilt_deg: Option<f64>,
    /// Of the heading, in degrees.
    /// Unit: degrees. Default: 45 degrees, or 20 degrees in a local frame and for a robot whose `unseen_ground` is `"closed"`.
    pub heading_deg: Option<f64>,
    /// How long it has to be that uncertain, without a break, in seconds.
    /// Unit: seconds. Default: 5 s, or 1 s for an aircraft or a boat in a local frame.
    pub lasting_s: Option<f64>,
}

impl FailsafeConfig {
    /// The limits of the vehicle.
    pub const USUAL: Self = Self {
        position_m: None,
        height_m: None,
        velocity_m_s: None,
        tilt_deg: None,
        heading_deg: None,
        lasting_s: None,
    };
}
