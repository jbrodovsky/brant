//! What can be wrong with each sensor, and what to do about it.

use crate::logs::Measurement;

/// The likely causes, and then what to do, if the predictions for this kind of measurement stay off to one side.
pub(super) const fn for_offset(measurement: Measurement) -> (&'static [&'static str], &'static [&'static str]) {
    match measurement {
        Measurement::GnssVelocity | Measurement::GnssPosition => (
            &[
                "The delay that is set for the receiver is wrong, which looks like an offset at steady speed.",
                "The position of the antenna on the vehicle isn't set, or is wrong.",
                "The heading is off, so accelerations point the wrong way.",
            ],
            &[
                "Look at rule 10, on the delay of the receiver.",
                "Measure where the antenna is from the IMU, and set it.",
            ],
        ),
        Measurement::GnssHeight | Measurement::BaroHeight | Measurement::RangeHeight | Measurement::OutsideHeight => (
            &[
                "Two sources of height disagree, such as a barometer that drifts with temperature and GNSS.",
                "Air that flows over the barometer changes its pressure.",
                "The bias of the vertical accelerometer isn't learned yet.",
            ],
            &[
                "Look at rule 9, on the barometer.",
                "Cover the barometer with foam, and keep it away from the propellers' air and from sunlight.",
            ],
        ),
        Measurement::MagneticField
        | Measurement::MagneticHeading
        | Measurement::Magnetometer
        | Measurement::GnssHeading
        | Measurement::OutsideHeading => (
            &[
                "The compass isn't calibrated, or something magnetic was added since.",
                "Currents near the compass disturb it.",
                "The compass isn't mounted in the direction that is set.",
            ],
            &[
                "Calibrate the compass outdoors, away from steel, with everything mounted as in flight.",
                "Look at rule 8, on the magnetometer and the motors.",
            ],
        ),
        Measurement::Airspeed => (
            &[
                "The scale of the airspeed sensor is off, often because of where the tube is.",
                "The zero of the sensor wasn't set before the flight.",
                "The tube or its hoses leak or are blocked.",
            ],
            &[
                "Set the zero of the sensor with the tube covered, before each flight.",
                "Fly circles in steady wind, so that the autopilot can learn the scale, or set it by hand.",
            ],
        ),
        _ => (
            &[
                "The sensor isn't aligned with the vehicle as it is set.",
                "The delay that is set for the sensor is wrong.",
            ],
            &["Check the mounting, the scale and the delay that are set for the sensor."],
        ),
    }
}
