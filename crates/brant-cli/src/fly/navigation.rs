//! The estimator of a flight: one for each IMU, and the choice between them if there are several.

use strapdown::uom::si::f64::Length;
use strapdown::{
    AngularRate, Body, Estimator, ImuId, ImuTrouble, MeasurementReport, Micros, NavError, NavSolution,
    RedundancyConfig, RedundantIns, SensorEvent, StartState, Vec3,
};
use strapdown_cli::config::Date;
use strapdown_cli::replay::AnyIns;

use super::error::{FlightError, Section};
use super::recorder;
use crate::config::{EstimatorConfig, FlightConfig};

/// The estimator for the IMUs that the vehicle has.
#[derive(Clone, Debug)]
pub(super) enum Navigation {
    /// It is nothing but the one estimator, so a flight with one IMU is as if there was no choice.
    One(Box<AnyIns>),
    Two(Box<RedundantIns<AnyIns, 1>>),
    Three(Box<RedundantIns<AnyIns, 2>>),
}

impl Navigation {
    /// The estimators with these `settings`, one for each IMU, that all begin at `start`.
    pub(super) fn new(settings: &[EstimatorConfig], start: &StartState, date: Date) -> Result<Self, NavError> {
        let make = |settings: &EstimatorConfig| AnyIns::new(settings, start, Some(date));
        let config = RedundancyConfig::default();
        match settings {
            [one] => Ok(Self::One(Box::new(make(one)?))),
            [one, two] => Ok(Self::Two(Box::new(RedundantIns::new(
                make(one)?,
                [make(two)?],
                config,
            )?))),
            [one, two, three] => {
                let spares = [make(two)?, make(three)?];
                Ok(Self::Three(Box::new(RedundantIns::new(make(one)?, spares, config)?)))
            }
            _ => Err(NavError::Invalid { what: "number of imus" }),
        }
    }

    /// Which IMU the solution goes by.
    pub(super) fn selected(&self) -> ImuId {
        match self {
            Self::One(_) => ImuId::FIRST,
            Self::Two(ins) => ins.selected(),
            Self::Three(ins) => ins.selected(),
        }
    }

    /// What is wrong with an IMU, if it is known.
    pub(super) fn trouble(&self, imu: ImuId) -> Option<ImuTrouble> {
        match self {
            Self::One(_) => None,
            Self::Two(ins) => ins.trouble(imu),
            Self::Three(ins) => ins.trouble(imu),
        }
    }

    fn estimator(&self) -> &dyn Estimator {
        match self {
            Self::One(ins) => ins.as_ref(),
            Self::Two(ins) => ins.as_ref(),
            Self::Three(ins) => ins.as_ref(),
        }
    }

    fn estimator_mut(&mut self) -> &mut dyn Estimator {
        match self {
            Self::One(ins) => ins.as_mut(),
            Self::Two(ins) => ins.as_mut(),
            Self::Three(ins) => ins.as_mut(),
        }
    }
}

impl Estimator for Navigation {
    fn handle(&mut self, event: &SensorEvent, report: &mut dyn FnMut(MeasurementReport)) -> Result<(), NavError> {
        self.estimator_mut().handle(event, report)
    }

    fn solution(&self) -> NavSolution {
        self.estimator().solution()
    }

    fn advance(&mut self, now: Micros) -> Result<(), NavError> {
        self.estimator_mut().advance(now)
    }

    fn finish(&mut self, report: &mut dyn FnMut(MeasurementReport)) -> Result<(), NavError> {
        self.estimator_mut().finish(report)
    }

    fn lasting_position_error(&self) -> [Length; 3] {
        self.estimator().lasting_position_error()
    }

    fn rate(&self) -> Option<Vec3<Body, AngularRate>> {
        self.estimator().rate()
    }

    fn goes_by_imu(&self) -> bool {
        self.estimator().goes_by_imu()
    }
}

/// The estimator that `config` asks for, at `start`.
pub(super) fn estimator(config: &FlightConfig, start: &StartState) -> Result<Navigation, FlightError> {
    let section = Section::new("[estimator]");
    let name = config.estimator.name();
    if name.trim().is_empty() {
        return Err(section.refuse("name: it is empty"));
    }
    if recorder::OTHER_LINES.contains(&name) {
        return Err(section.refuse(format!("name: the plots have another line called `{name}`")));
    }
    let sensors = config.sensors_on_board();
    for (sensor, is_used, exists) in [
        ("baro", config.estimator.baro, sensors.baro.is_some()),
        ("mag", config.estimator.mag, sensors.mag.is_some()),
    ] {
        if is_used && !exists {
            return Err(section.refuse(format!("{sensor}: `[sensors]` has no such sensor")));
        }
    }
    let settings = sensors.estimators(&config.estimator);
    Navigation::new(&settings, start, config.source.date).map_err(|error| section.refuse(error))
}
