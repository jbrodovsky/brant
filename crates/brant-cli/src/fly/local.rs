//! A mission in a frame that is nowhere on the Earth: where the vehicle waits, how it navigates, and what it dares to do there.

use brant_flight::{LocalAlignment, LocalAlignmentConfig, LocalPose, LostLimits};
use strapdown::uom::si::f64::{Angle, Length, Velocity};
use strapdown::uom::si::{angle, length};
use strapdown::{
    BiasSigmas, Covariance, HealthLimits, InsNoise, LocalConfig, LocalNavigator, NavError, PlanarNavigator,
    SensorEvent, SensorSample, SourceId, StartSigmas, StartState, TangentPlane,
};
use strapdown_cli::config::Scheme;
use strapdown_physics::{BodyState, PoseErrors, SensorSuite, StartPlace};

use super::error::{FlightError, Section};
use super::sensors;
use super::world::Outages;
use crate::config::{
    ArmingConfig, BlocksConfig, EstimatorConfig, EstimatorKind, LocalFrameConfig, MavlinkConfig, NavigationStartConfig,
    PoseSensorConfig, SensorsConfig,
};
use crate::planar::start_on;

/// What the fixes of the [`PoseSensorConfig`] say that they are from. The odometry has 1 and 2.
pub(super) const POSE: SourceId = SourceId(3);

/// The settings of a [`LocalFrameConfig`], checked.
#[derive(Clone, Copy, Debug)]
pub(super) struct LocalFrame {
    pub(super) north: Length,
    pub(super) east: Length,
    /// The height of the floor or the water.
    pub(super) ground: Length,
    pub(super) heading: Angle,
    is_assigned: bool,
    pose: Option<PoseErrors>,
    shows_height: bool,
    /// Whether a program beside the vehicle tells it where it is.
    has_outside_source: bool,
    outages: Outages,
}

impl LocalFrame {
    pub(super) fn new(config: &LocalFrameConfig, mavlink: Option<&MavlinkConfig>) -> Result<Self, FlightError> {
        let section = Section::new("[navigation.start]");
        let start = &config.start;
        let meters = |key, number| {
            let furthest = NavigationStartConfig::FURTHEST_M;
            let number = section.within(key, number, &(-furthest..=furthest))?;
            Ok::<_, FlightError>(Length::new::<length::meter>(number))
        };
        let [north, east, ground] = [
            meters("north_m", start.north_m)?,
            meters("east_m", start.east_m)?,
            meters("ground_m", start.ground_m)?,
        ];
        NavigationStartConfig::check_distance([start.north_m, start.east_m, start.ground_m])
            .map_err(|problem| section.refuse(problem))?;
        let has_outside_source = MavlinkConfig::gives_positions(mavlink);
        let largest = NavigationStartConfig::LARGEST_HEADING_DEG;
        let heading = section.within("heading_deg", start.heading_deg, &(-largest..=largest))?;
        Ok(Self {
            north,
            east,
            ground,
            heading: Angle::new::<angle::degree>(heading),
            is_assigned: config.is_assigned,
            pose: config.pose.as_ref().map(sensors::pose_errors).transpose()?,
            shows_height: config
                .pose
                .map_or(has_outside_source, |pose: PoseSensorConfig| pose.shows_height),
            has_outside_source,
            outages: Outages::without(config.pose_outage, config.height_outage)?,
        })
    }

    pub(super) const fn place(&self) -> StartPlace {
        StartPlace::Local {
            north: self.north,
            east: self.east,
        }
    }

    pub(super) const fn outages(&self) -> Outages {
        self.outages
    }

    /// Refuses a fault of a sensor that only exists on the Earth.
    pub(super) fn check_faults(faults: &[(&str, bool)]) -> Result<(), FlightError> {
        for (key, is_asked_for) in faults {
            if *is_asked_for {
                let problem = format!("{key}: a vehicle in a local frame has no such sensor. Remove it");
                return Err(Section::new("[source]").refuse(problem));
            }
        }
        Ok(())
    }

    /// The simulated sensors: those of `config`, and what shows the position.
    pub(super) fn suite(&self, config: &SensorsConfig, seed: u64) -> Result<SensorSuite, FlightError> {
        Self::check_sensors(config)?;
        sensors::suite_with(config, self.pose, seed)
    }

    /// Refuses a sensor that only means something on the Earth, and more than one IMU.
    pub(super) fn check_sensors(config: &SensorsConfig) -> Result<(), FlightError> {
        let section = Section::new("[sensors]");
        for (key, exists) in [
            ("gnss", config.gnss.is_some()),
            ("mag", config.mag.is_some()),
            ("airspeed", config.airspeed.is_some()),
        ] {
            if exists {
                return Err(section.refuse(format!(
                    "{key}: a vehicle in a local frame has no use for it. Remove it, or all of `[sensors]` for the usual ones"
                )));
            }
        }
        if config.imu.len() > 1 {
            return Err(section.refuse("imu: a vehicle in a local frame can't use more than one yet"));
        }
        Ok(())
    }

    /// Whether a local frame would take what a config for the Earth has beside its vehicle and its mission. A source of poses, which it
    /// then needs, isn't asked for.
    pub(super) fn would_take(
        estimator: &EstimatorConfig,
        arming: &ArmingConfig,
        sensors: Option<&SensorsConfig>,
        faults: &[(&str, bool)],
    ) -> bool {
        LocalNavigation::noise(estimator).is_ok()
            && arming.most_imu_noise.is_none()
            && sensors.is_none_or(|sensors| Self::check_sensors(sensors).is_ok())
            && Self::check_faults(faults).is_ok()
    }

    /// Refuses a start that nothing shows: the autopilot only looks for it in the poses of the `[navigation.pose]`.
    fn check_outside_source(&self) -> Result<(), FlightError> {
        if self.has_outside_source && self.pose.is_none() && !self.is_assigned {
            let problem = "assigned: with positions from `[mavlink.odometry]`, the vehicle has to be told its start. Remove `assigned = \
                           false`";
            return Err(Section::new("[navigation.start]").refuse(problem));
        }
        Ok(())
    }

    /// Refuses a vehicle in the air that nothing shows its height or its place. It would never take off.
    pub(super) fn check_in_the_air(&self, sensors: &SensorsConfig) -> Result<(), FlightError> {
        self.check_outside_source()?;
        if self.pose.is_none() && !self.has_outside_source {
            let problem = "it is missing. In a local frame, a multirotor needs something that shows its position all the time. \
                           Its `kind` is `motion-capture`, `tags` or `flat-lidar`. Or let another program send the position, with \
                           `[mavlink.odometry]`";
            return Err(Section::new("[navigation.pose]").refuse(problem));
        }
        if !self.shows_height && sensors.range.is_none() && sensors.baro.is_none() {
            let problem = "range: nothing shows the height. Add `[sensors.range]` or `[sensors.baro]`";
            return Err(Section::new("[sensors]").refuse(problem));
        }
        Ok(())
    }

    /// Refuses a boat that can't find its start, or that only has its IMU.
    pub(super) fn check_afloat(&self, sensors: &SensorsConfig) -> Result<(), FlightError> {
        self.check_outside_source()?;
        if self.pose.is_none() && !self.is_assigned {
            let problem = "it is missing. In a local frame, a boat finds its start with it: its `kind` is `motion-capture`, `tags` \
                           or `flat-lidar`. Or tell the boat its start in `[navigation.start]`, with `assigned = true`, and add \
                           `[[sensors.odometry]]`";
            return Err(Section::new("[navigation.pose]").refuse(problem));
        }
        if self.pose.is_none() && sensors.odometry.is_empty() && !self.has_outside_source {
            let problem = "odometry: with an IMU alone, the boat is lost within seconds. Add `[[sensors.odometry]]` \
                           or `[navigation.pose]`";
            return Err(Section::new("[sensors]").refuse(problem));
        }
        Ok(())
    }
}

/// How a vehicle finds its way there.
#[derive(Clone, Copy, Debug)]
pub(super) enum LocalNavigation {
    /// In three dimensions, over a floor at this height.
    AboveFloor(Length),
    /// Along the water.
    OnWater,
}

/// How a vehicle goes on missions where there is little room, and when it doesn't trust itself there.
#[derive(Debug)]
pub(super) struct LocalStyle<P> {
    pub(super) pilot: P,
    /// Of the missions.
    pub(super) speed: Velocity,
    /// `[arming]` can only make them stricter.
    pub(super) health: HealthLimits,
    pub(super) lost: LostLimits,
    /// How high above the start it returns at least.
    pub(super) return_height: Length,
    pub(super) navigation: LocalNavigation,
}

/// Where a vehicle waits for a mission in a local frame, and how it will go on it.
#[derive(Debug)]
pub(super) struct LocalSite<P> {
    pub(super) style: LocalStyle<P>,
    /// Has its origin where the vehicle truly is.
    pub(super) plane: TangentPlane,
    /// Where the vehicle truly is.
    pose: LocalPose,
    /// Which source shows the start, if the autopilot isn't told.
    source: Option<SourceId>,
    pub(super) hides_height: bool,
}

impl<P> LocalSite<P> {
    /// That of a vehicle which is at `truth`.
    pub(super) fn new(frame: &LocalFrame, truth: &BodyState, style: LocalStyle<P>) -> Result<Self, NavError> {
        let plane = TangentPlane::local();
        Ok(Self {
            style,
            plane: TangentPlane::local_at(truth.position)?,
            pose: LocalPose {
                position: plane.to_local(&truth.position),
                heading: (plane.axes().inverse() * truth.attitude).roll_pitch_heading().heading,
                ..LocalPose::default()
            },
            source: (!frame.is_assigned).then_some(POSE),
            hides_height: !frame.shows_height,
        })
    }

    pub(super) fn alignment(&self, noise: &InsNoise, biases: BiasSigmas) -> Result<LocalAlignment, NavError> {
        let assigned = match self.style.navigation {
            LocalNavigation::AboveFloor(_) => LocalAlignmentConfig::spatial(self.pose, noise, biases),
            LocalNavigation::OnWater => LocalAlignmentConfig::planar(self.pose),
        };
        LocalAlignment::new(LocalAlignmentConfig {
            position_from: self.source,
            heading_from: self.source,
            ..assigned
        })
    }
}

impl LocalNavigation {
    /// The noise of the sensors in the `settings`, if these are for it.
    pub(super) fn noise(settings: &EstimatorConfig) -> Result<InsNoise, FlightError> {
        let section = Section::new("[estimator]");
        if settings.kind != EstimatorKind::Ekf {
            return Err(section.refuse("kind: in a local frame, there is only `ekf`"));
        }
        if settings.blocks != BlocksConfig::NONE {
            let problem = "blocks: the navigator for a local frame always has the same states. Remove this";
            return Err(section.refuse(problem));
        }
        if let Some(own) = &settings.own_states {
            let name = own.states().name;
            let problem =
                format!("blocks: the navigator for a local frame can't have the states of `{name}`. Remove them");
            return Err(section.refuse(problem));
        }
        if settings.scheme != Scheme::Single {
            return Err(section.refuse("scheme: a local frame has no GNSS receivers, so there is only `single`"));
        }
        settings
            .ins_config()
            .map(|config| config.noise)
            .map_err(|error| section.refuse(error))
    }

    /// The navigation of a vehicle on the water, from `start`.
    pub(super) fn on_water(start: &StartState) -> Result<PlanarNavigator, NavError> {
        let plane = TangentPlane::local();
        PlanarNavigator::new(brant_flight::otter::planar_config(plane), start_on(&plane, start))
    }

    /// The same of one in the air, whose IMU has this `noise`.
    pub(super) fn above(floor: Length, noise: InsNoise, start: &StartState) -> Result<LocalNavigator, NavError> {
        let config = LocalConfig {
            floor: Some(floor),
            ..LocalConfig::new(noise)
        };
        LocalNavigator::new(config, *start)
    }
}

/// Those of the biases among the `sigmas` of a start.
pub(super) const fn bias_sigmas(sigmas: &StartSigmas) -> BiasSigmas {
    BiasSigmas {
        accel: sigmas.accel_bias,
        gyro: sigmas.gyro_bias,
        baro: sigmas.baro_bias,
        mag: sigmas.mag_bias,
    }
}

/// Makes `event` say that its source didn't see the height, if it is a position. The height in it then means nothing.
pub(super) fn hide_height(event: &mut SensorEvent) {
    if let SensorSample::Position(fix) = &mut event.sample {
        let mut covariance = *fix.covariance.si();
        covariance.m33 = f64::INFINITY;
        fix.covariance = Covariance::from_si(covariance);
    }
}
