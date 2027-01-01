//! Where a recording has its start from: from the config, from the receiver or from motion capture.

use strapdown::nalgebra::Vector3;
use strapdown::uom::si::acceleration::meter_per_second_squared;
use strapdown::uom::si::angle::degree;
use strapdown::uom::si::angular_velocity::degree_per_second;
use strapdown::uom::si::f64::{Acceleration, Angle, AngularVelocity, Length, MagneticFluxDensity};
use strapdown::uom::si::length::meter;
use strapdown::{
    Aligner, AlignmentConfig, BiasSigmas, Geodetic, HeadingOrigin, ImuIncrement, InsConfig, LatitudeLongitude, Micros,
    NavSolution, PositionOrigin, SelfAlignment, SensorEvent, SensorSample, StatedHeading, StatedPosition,
};

use super::RecordError;
use super::mocap::CAMERA;
use crate::config::{KnownStartConfig, RecordConfig};

/// A chip that nobody calibrated can be off by so much, by its datasheet and after it was soldered.
const ACCEL_BIAS: f64 = 0.2;
const GYRO_BIAS: f64 = 0.5;

/// A vehicle whose navigation says that it is faster, in m/s, moves. An estimator says less of one that stands.
const MOVING: f64 = 0.5;
/// So long after its estimator failed, a vehicle that has stood since can start again, with some time to spare and
/// half a second until somebody looks for the start.
const STOOD_ALL_THE_TIME: Micros = Micros(13_500_000);
/// A vehicle that has turned by more than this many degrees since then doesn't point where it did.
const TURNED: f64 = 1.0;
/// In a hole of this length in the data of the IMU, the vehicle can have done anything.
const LONG_HOLE: Micros = Micros(50_000);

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

    /// What finds the start of a vehicle, whether it stands or moves.
    pub(super) fn alignment(&self, config: &RecordConfig) -> Result<SelfAlignment, RecordError> {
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
        SelfAlignment::new(ins, settings).map_err(RecordError::setting("[start]"))
    }

    /// The `first` alignment again, after a run that ended with `end`. What was stated counts for the place and the heading that the run
    /// left the vehicle with, as long as [`SinceFailure`] doesn't show that it has moved.
    pub(super) fn again(&self, first: &SelfAlignment, end: &NavSolution) -> SelfAlignment {
        let mut alignment = first.clone();
        alignment.start_over_after(end);
        if let PositionOrigin::Stated(stated) = alignment.position_from()
            && !stated.sigma.value.is_finite()
        {
            self.forget_place(&mut alignment);
        }
        if let HeadingOrigin::Stated(stated) = alignment.at_rest().heading_from()
            && !stated.sigma.value.is_finite()
        {
            self.forget_heading(&mut alignment);
        }
        alignment
    }

    /// The vehicle isn't where it was, so only a sensor can say where it is. Without one, the alignment waits and says why.
    pub(super) fn forget_place(&self, alignment: &mut SelfAlignment) {
        if let PositionOrigin::Stated(stated) = alignment.position_from() {
            alignment.take_positions_from(self.measured_position.unwrap_or_else(|| nowhere(stated)));
        }
    }

    /// The vehicle may have turned, so the heading is measured, or else any is as good as another.
    pub(super) fn forget_heading(&self, alignment: &mut SelfAlignment) {
        if matches!(alignment.at_rest().heading_from(), HeadingOrigin::Stated(_)) {
            // Its numbers are ours or none, so none is refused.
            alignment.take_heading_from(self.measured_heading).ok();
        }
    }
}

/// What the vehicle may have done since its estimator failed. No estimator follows it then, but the IMU goes on.
pub(super) struct SinceFailure {
    failed_at: Micros,
    /// How far it has turned since, about each axis, in radians.
    turned: Vector3<f64>,
    gyro_bias: Vector3<f64>,
    may_have_moved: bool,
    may_have_turned: bool,
}

impl SinceFailure {
    /// The run ended with `end`, and the estimator failed with `event`.
    pub(super) fn new(end: &NavSolution, event: &SensorEvent) -> Self {
        let moved = exceeds(end.velocity.si().norm(), MOVING);
        let mut since = Self {
            failed_at: event.measured_at,
            turned: Vector3::zeros(),
            gyro_bias: *end.gyro_bias.si(),
            may_have_moved: moved,
            may_have_turned: moved,
        };
        since.add_hole(end.time, event);
        since.handle(event);
        since
    }

    /// Before the failure, samples may be missing. The vehicle can have turned in that time as fast as it did after it.
    fn add_hole(&mut self, last: Micros, event: &SensorEvent) {
        let SensorSample::Imu(increment) = &event.sample else {
            return;
        };
        let covered = Micros(last.0.saturating_add(increment.interval.0));
        let hole = event.measured_at.since(covered).unwrap_or_default();
        self.turned += self.turn(increment) * (hole.as_seconds() / increment.interval.as_seconds());
        self.may_have_turned |= hole > LONG_HOLE;
        self.may_have_moved |= hole > LONG_HOLE;
    }

    /// Without the bias of the gyroscope. The Earth turns by too little to matter.
    fn turn(&self, increment: &ImuIncrement) -> Vector3<f64> {
        increment.angle.si() - self.gyro_bias * increment.interval.as_seconds()
    }

    pub(super) fn handle(&mut self, event: &SensorEvent) {
        match &event.sample {
            SensorSample::Imu(increment) => {
                self.turned += self.turn(increment);
                self.may_have_turned |= exceeds(self.turned.norm().to_degrees(), TURNED);
            }
            SensorSample::ImuGap { .. } => {
                self.may_have_moved = true;
                self.may_have_turned = true;
            }
            _ => {}
        }
    }

    /// Makes `alignment` forget what doesn't hold for certain any more. A vehicle that stands all the time can start after 10 s. If that
    /// takes longer, it has moved, and starts by what the sensors show at rest or on the way.
    pub(super) fn check(&mut self, now: Micros, origins: &Origins, alignment: &mut SelfAlignment) {
        if now
            .since(self.failed_at)
            .is_none_or(|waited| waited > STOOD_ALL_THE_TIME)
        {
            self.may_have_moved = true;
            self.may_have_turned = true;
        }
        if self.may_have_moved {
            origins.forget_place(alignment);
        }
        if self.may_have_turned {
            origins.forget_heading(alignment);
        }
    }
}

/// Whether it is more than the limit. What isn't a number could be.
fn exceeds(value: f64, limit: f64) -> bool {
    value.is_nan() || value > limit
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
