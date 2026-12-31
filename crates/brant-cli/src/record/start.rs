//! Where a recording has its start from: from the config, from the receiver or from motion capture.

use strapdown::uom::si::acceleration::meter_per_second_squared;
use strapdown::uom::si::angle::degree;
use strapdown::uom::si::angular_velocity::degree_per_second;
use strapdown::uom::si::f64::{Acceleration, Angle, AngularVelocity, Length, MagneticFluxDensity};
use strapdown::uom::si::length::meter;
use strapdown::{
    Alignment, AlignmentConfig, BiasSigmas, Geodetic, HeadingOrigin, InsConfig, LatitudeLongitude, NavSolution,
    PositionOrigin, StatedHeading, StatedPosition,
};

use super::RecordError;
use super::mocap::CAMERA;
use crate::config::{KnownStartConfig, RecordConfig};

/// A chip that nobody calibrated can be off by so much, by its datasheet and after it was soldered.
const ACCEL_BIAS: f64 = 0.2;
const GYRO_BIAS: f64 = 0.5;

/// A vehicle whose navigation says that it is faster, in m/s, moves. An estimator says less of one that stands.
const MOVING: f64 = 0.5;

/// What to tell somebody whose vehicle nothing gives a place to start from.
pub(super) fn warning(config: &RecordConfig) -> Option<&'static str> {
    let states_a_place = config.start.is_some_and(|start| start.latitude_deg.is_some());
    (config.gnss.is_none() && config.mocap.is_none() && !states_a_place).then_some(
        "Nothing shows where the vehicle is, so this logs the measurements without navigating. To navigate, state \
         latitude_deg, longitude_deg, height_m and position_sigma_m in the start section.",
    )
}

/// What gives the position and the heading at the start.
pub(super) struct Origins {
    /// Of the first start.
    position: PositionOrigin,
    heading: HeadingOrigin,
    /// Of a start after the vehicle has moved while nothing followed it.
    measured_position: Option<PositionOrigin>,
    measured_heading: HeadingOrigin,
}

impl Origins {
    /// Takes what `config` states first, then the receiver, then motion capture.
    pub(super) fn new(config: &RecordConfig) -> Result<Self, RecordError> {
        let start = config.start.unwrap_or_default();
        let (has_receiver, has_cameras) = (config.gnss.is_some(), config.mocap.is_some());
        let measured_position = if has_receiver {
            Some(PositionOrigin::Gnss)
        } else {
            has_cameras.then_some(PositionOrigin::Other(CAMERA))
        };
        let measured_heading = if has_cameras && !has_receiver {
            HeadingOrigin::Other(CAMERA)
        } else {
            unknown_heading()
        };
        let stated_position = stated_position(&start)?.map(PositionOrigin::Stated);
        Ok(Self {
            position: stated_position.or(measured_position).unwrap_or_default(),
            heading: stated_heading(&start)?.map_or(measured_heading, HeadingOrigin::Stated),
            measured_position,
            measured_heading,
        })
    }

    /// What finds the start of a vehicle that stands.
    pub(super) fn alignment(&self, config: &RecordConfig) -> Result<Alignment, RecordError> {
        for (is_used, sensor) in [
            (config.estimator.baro, "baro: no barometer"),
            (config.estimator.mag, "mag: no magnetometer"),
        ] {
            if is_used {
                return Err(RecordError::Setting {
                    section: "[estimator]",
                    problem: format!("{sensor} can be recorded yet"),
                });
            }
        }
        let refused = RecordError::setting("[estimator]");
        let ins: InsConfig = config.estimator.ins_config().map_err(&refused)?;
        let biases = BiasSigmas {
            accel: Acceleration::new::<meter_per_second_squared>(ACCEL_BIAS),
            gyro: AngularVelocity::new::<degree_per_second>(GYRO_BIAS),
            // There is neither.
            baro: Length::default(),
            mag: MagneticFluxDensity::default(),
        };
        let settings = AlignmentConfig {
            position_from: self.position,
            heading_from: self.heading,
            needs_barometer: false,
            ..AlignmentConfig::new(&ins.noise, biases)
        };
        Alignment::new(ins, settings).map_err(RecordError::setting("[start]"))
    }

    /// The `first` alignment again, after a run that ended with `end`.
    ///
    /// A vehicle that stood is still where the run left it. One that moved has gone on without an estimator, so what was stated
    /// doesn't hold any more, and only a sensor can say where it is.
    pub(super) fn again(&self, first: &Alignment, end: &NavSolution) -> Alignment {
        let mut alignment = first.clone();
        alignment.start_over_after(end);
        // Also if the speed isn't a number.
        let stood = end.velocity.si().norm() <= MOVING;
        let is_lost = |sigma: f64| !stood || !sigma.is_finite();
        if let PositionOrigin::Stated(stated) = alignment.position_from()
            && is_lost(stated.sigma.value)
        {
            alignment.take_positions_from(self.measured_position.unwrap_or_else(|| nowhere(stated)));
        }
        if let HeadingOrigin::Stated(stated) = alignment.heading_from()
            && is_lost(stated.sigma.value)
        {
            // Its numbers are ours or none, so none is refused.
            alignment.take_heading_from(self.measured_heading).ok();
        }
        alignment
    }
}

/// A place that can't be used, so that the alignment waits and says why.
fn nowhere(stated: StatedPosition) -> PositionOrigin {
    PositionOrigin::Stated(StatedPosition {
        sigma: Length::new::<meter>(f64::INFINITY),
        ..stated
    })
}

/// Any heading is as good as another then.
fn unknown_heading() -> HeadingOrigin {
    HeadingOrigin::Stated(StatedHeading {
        heading: Angle::default(),
        sigma: Angle::new::<degree>(180.0),
    })
}

fn stated_heading(start: &KnownStartConfig) -> Result<Option<StatedHeading>, RecordError> {
    match (start.heading_deg, start.heading_sigma_deg) {
        (None, None) => Ok(None),
        (Some(heading), Some(sigma)) => Ok(Some(StatedHeading {
            heading: Angle::new::<degree>(heading),
            sigma: Angle::new::<degree>(sigma),
        })),
        _ => Err(refused("a heading needs heading_deg and heading_sigma_deg")),
    }
}

fn stated_position(start: &KnownStartConfig) -> Result<Option<StatedPosition>, RecordError> {
    let place = [
        start.latitude_deg,
        start.longitude_deg,
        start.height_m,
        start.position_sigma_m,
    ];
    if place.iter().all(Option::is_none) {
        return Ok(None);
    }
    let [Some(latitude), Some(longitude), Some(height), Some(sigma)] = place else {
        return Err(refused(
            "a place needs latitude_deg, longitude_deg, height_m and position_sigma_m",
        ));
    };
    let on_the_map = LatitudeLongitude {
        latitude: Angle::new::<degree>(latitude),
        longitude: Angle::new::<degree>(longitude),
    };
    let place = Geodetic::new(on_the_map, Length::new::<meter>(height))
        .map_err(|error| refused(&format!("latitude_deg, longitude_deg or height_m: {error}")))?;
    Ok(Some(StatedPosition {
        place,
        sigma: Length::new::<meter>(sigma),
    }))
}

fn refused(problem: &str) -> RecordError {
    RecordError::Setting {
        section: "[start]",
        problem: problem.to_owned(),
    }
}
