//! The autopilot of a mission, made from its [`Settings`].

use core::fmt;

use brant_flight::orientate::GuidanceError;
use brant_flight::orientate::vehicle::path::{IntegralLineOfSight, LineOfSight, PurePursuit, VectorField};
use brant_flight::regulate::ControlError;
use brant_flight::{
    Commander, CommanderConfig, ControlFault, Fences, FixedWing, FixedWingActuators, FixedWingPilot, FromPath,
    Geofence, GeofenceError, HeightLimits, HeightLimitsError, LostLimits, MOST_FENCES, Manoeuvres, MeasuredAlignment,
    MeasuredStart, MotionLaw, Multirotor, MultirotorPilot, NavigationFrame, OutsideLimits, PathFollower, Vehicle,
    aerosonde, x500,
};
use brant_msgs::VehicleEnd;
use strapdown::uom::si::f64::{AngularVelocity, Length};
use strapdown::uom::si::length::meter;
use strapdown::{
    Alignment, AlignmentConfig, Estimator, HeadingOrigin, Micros, NavError, PositionOrigin, SensorEvent, StatedPosition,
};

use crate::laws::{AnyAttitudeLaw, AnyCourseLaw};
use crate::settings::{
    ControllerSettings, FenceSettings, GuidanceSettings, Settings, ToldPosition, fixed_wing_response,
    multirotor_response, place,
};
use crate::step_values::StepValues;

/// As the `brant` program flies: after how many samples of the IMU the outer loops run, and how high a return is flown at least.
const SAMPLES_PER_COMMAND: u32 = 5;
const RETURN_HEIGHT_M: f64 = 80.0;

/// Why there is no autopilot with these settings.
#[derive(Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub enum SetupError {
    /// A setting of the control.
    Control(ControlFault),
    /// A setting of the navigation.
    Navigation(NavError),
    /// A setting of the path law.
    Guidance(GuidanceError),
    /// A fence.
    Fence(GeofenceError),
    /// A limit of the height.
    Heights(HeightLimitsError),
    /// This program isn't for that vehicle with these sensors, or has no room for what it needs.
    Unsupported,
}

impl fmt::Display for SetupError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Control(fault) => fault.fmt(formatter),
            Self::Navigation(error) => error.fmt(formatter),
            Self::Guidance(error) => error.fmt(formatter),
            Self::Fence(error) => error.fmt(formatter),
            Self::Heights(error) => error.fmt(formatter),
            Self::Unsupported => formatter.write_str(
                "this program can't fly these settings. On a chip without much memory, use `late_measurements = \
                 \"delayed_horizon\"`",
            ),
        }
    }
}

impl core::error::Error for SetupError {}

macro_rules! from {
    ($($error:ident: $case:ident),*) => {$(
        impl From<$error> for SetupError {
            fn from(error: $error) -> Self {
                Self::$case(error)
            }
        }
    )*};
}
from!(ControlFault: Control, NavError: Navigation, GuidanceError: Guidance, GeofenceError: Fence, HeightLimitsError: Heights);

/// An autopilot on its mission, and its end of the line to the computer beside it.
pub(crate) struct Flight<E, V, F>
where
    V: Manoeuvres<Command: FromPath> + Clone,
    AnyAttitudeLaw: MotionLaw<V::Motion>,
    F: Fn(&MeasuredStart) -> Result<E, NavError>,
    E: Estimator,
{
    commander: Commander<E, AnyCourseLaw, AnyAttitudeLaw, V, F, MeasuredAlignment>,
    line: VehicleEnd,
    now: Micros,
}

impl<E, V, F> fmt::Debug for Flight<E, V, F>
where
    V: Manoeuvres<Command: FromPath> + Clone,
    AnyAttitudeLaw: MotionLaw<V::Motion>,
    F: Fn(&MeasuredStart) -> Result<E, NavError>,
    E: Estimator,
{
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter
            .debug_struct("Flight")
            .field("now", &self.now)
            .finish_non_exhaustive()
    }
}

impl<E, V, F> Flight<E, V, F>
where
    V: Manoeuvres<Command: FromPath> + Clone,
    V::Actuators: Plain,
    AnyAttitudeLaw: MotionLaw<V::Motion> + Clone,
    F: Fn(&MeasuredStart) -> Result<E, NavError>,
    E: Estimator,
{
    /// The autopilot with these `settings` and `parts`, on the ground.
    pub(crate) fn new(
        settings: &Settings,
        parts: Parts<V>,
        fences: &Fences,
        make_navigation: F,
    ) -> Result<Self, SetupError> {
        let metres = Length::new::<meter>;
        let (estimator, arming) = (&settings.estimator, &settings.arming);
        let heading_from = arming.heading.origin();
        let ins = estimator.at_rest();
        let alignment = AlignmentConfig {
            needs_barometer: arming.needs_barometer,
            most_noise: arming.most_imu_noise,
            position_from: position_from(arming.position.as_ref())?,
            heading_from,
            ..AlignmentConfig::new(&ins.noise, estimator.bias_sigmas())
        };
        let config = CommanderConfig {
            frame: NavigationFrame::Geodetic,
            actuators_off: parts.actuators_off,
            samples_per_command: SAMPLES_PER_COMMAND,
            health_limits: arming.to_take_off.limits(),
            lost_limits: LostLimits {
                uncertainty: arming.to_go_on.limits(),
                lasting: Micros(arming.lasting_us),
            },
            return_height: metres(RETURN_HEIGHT_M),
            outside: OutsideLimits::default(),
        };
        let mut commander = Commander::new(
            MeasuredAlignment::from(Alignment::new(ins, alignment)?),
            make_navigation,
            PathFollower::new(course_law(&settings.guidance)?),
            parts.law,
            parts.pilot,
            config,
        )?;
        commander.wait_for_heading(heading_from == HeadingOrigin::EarthRate);
        commander.set_fences(*fences).map_err(|_| SetupError::Unsupported)?;
        Ok(Self {
            commander,
            line: VehicleEnd::new(),
            now: Micros(0),
        })
    }

    /// Takes in the `bytes` that came over the line after the last step.
    pub(crate) fn hear(&mut self, bytes: &[u8]) {
        for byte in bytes {
            // The answer would go to the computer beside the vehicle. What it asks for next is in the record already, and a broken
            // frame was as broken on the desktop.
            self.line.receive(*byte, self.now, &mut self.commander).ok();
        }
    }

    /// One step of the autopilot, and what came of it.
    pub(crate) fn step(&mut self, now: Micros, events: &[SensorEvent]) -> StepValues {
        self.now = now;
        let output = self.commander.step(now, events, &mut |_| {});
        let solution = self.commander.estimator().map(Estimator::solution);
        StepValues::new(now, &output.status, output.actuators.plain(), solution.as_ref())
    }
}

/// What a flight does, whatever flies.
pub(crate) trait Fly {
    fn hear(&mut self, bytes: &[u8]);
    fn step(&mut self, now: Micros, events: &[SensorEvent]) -> StepValues;
}

impl<E, V, F> Fly for Flight<E, V, F>
where
    V: Manoeuvres<Command: FromPath> + Clone,
    V::Actuators: Plain,
    AnyAttitudeLaw: MotionLaw<V::Motion> + Clone,
    F: Fn(&MeasuredStart) -> Result<E, NavError>,
    E: Estimator,
{
    fn hear(&mut self, bytes: &[u8]) {
        Self::hear(self, bytes);
    }

    fn step(&mut self, now: Micros, events: &[SensorEvent]) -> StepValues {
        Self::step(self, now, events)
    }
}

/// Settings of actuators as four numbers in SI units.
pub trait Plain {
    /// These numbers.
    fn plain(&self) -> [f64; 4];
}

impl Plain for [AngularVelocity; 4] {
    fn plain(&self) -> [f64; 4] {
        self.map(|speed| speed.value)
    }
}

impl Plain for FixedWingActuators {
    fn plain(&self) -> [f64; 4] {
        [
            self.elevator.value,
            self.aileron.value,
            self.rudder.value,
            self.throttle,
        ]
    }
}

/// What of an autopilot belongs to the vehicle.
pub(crate) struct Parts<V: Vehicle> {
    pilot: V,
    law: AnyAttitudeLaw,
    actuators_off: V::Actuators,
}

pub(crate) fn multirotor(
    controller: &ControllerSettings,
    times_s: [f64; 3],
    approach_speed_m_s: f64,
) -> Result<Parts<MultirotorPilot>, SetupError> {
    let response = multirotor_response(times_s, approach_speed_m_s);
    let tuning = controller.tuning();
    Ok(Parts {
        pilot: MultirotorPilot::new(Multirotor::new(&x500::properties(), &response)?, x500::manoeuvres())?,
        law: match controller {
            ControllerSettings::Geometric { .. } => AnyAttitudeLaw::Geometric(x500::geometric_with(&tuning)?),
            ControllerSettings::Pid { .. } => AnyAttitudeLaw::Pid(x500::pid_with(&tuning)?),
        },
        actuators_off: [AngularVelocity::default(); 4],
    })
}

pub(crate) fn fixed_wing(
    controller: &ControllerSettings,
    times_s: [f64; 4],
    climb_gain: f64,
) -> Result<Parts<FixedWingPilot>, SetupError> {
    let response = fixed_wing_response(times_s, climb_gain);
    let tuning = controller.tuning();
    Ok(Parts {
        pilot: FixedWingPilot::new(
            FixedWing::new(&aerosonde::properties(), &response)?,
            aerosonde::procedures(),
        )?,
        law: match controller {
            ControllerSettings::Geometric { .. } => AnyAttitudeLaw::Geometric(aerosonde::geometric_with(&tuning)?),
            ControllerSettings::Pid { .. } => AnyAttitudeLaw::Pid(aerosonde::pid_with(&tuning)?),
        },
        actuators_off: FixedWingActuators::default(),
    })
}

/// The GNSS receiver, or the place that the vehicle is `told`.
fn position_from(told: Option<&ToldPosition>) -> Result<PositionOrigin, NavError> {
    told.map_or(Ok(PositionOrigin::Gnss), |told| {
        Ok(PositionOrigin::Stated(StatedPosition {
            place: place(told.place)?,
            sigma: Length::new::<meter>(told.sigma),
        }))
    })
}

fn course_law(settings: &GuidanceSettings) -> Result<AnyCourseLaw, GuidanceError> {
    Ok(match *settings {
        GuidanceSettings::VectorField { approach_angle, gain } => {
            AnyCourseLaw::VectorField(VectorField::new(approach_angle, gain)?)
        }
        GuidanceSettings::LineOfSight { lookahead } => AnyCourseLaw::LineOfSight(LineOfSight::new(lookahead)?),
        GuidanceSettings::IntegralLineOfSight {
            lookahead,
            integral_gain,
        } => AnyCourseLaw::IntegralLineOfSight(IntegralLineOfSight::new(lookahead, integral_gain)?),
        GuidanceSettings::PurePursuit { lookahead } => AnyCourseLaw::PurePursuit(PurePursuit::new(lookahead)?),
    })
}

/// Collects the fences of a mission.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct FenceList {
    fences: [Option<Geofence>; MOST_FENCES],
}

impl FenceList {
    pub(crate) fn add(&mut self, fence: &FenceSettings) -> Result<(), SetupError> {
        let free = self.fences.iter_mut().find(|place| place.is_none());
        *free.ok_or(SetupError::Unsupported)? = Some(fence.fence()?);
        Ok(())
    }

    /// All of them, with the limits of the height.
    pub(crate) fn finish(&self, settings: &Settings) -> Result<Fences, SetupError> {
        let origin = place(settings.origin)?;
        // `Fences` takes a list without holes, and there is no heap to make one of any length on.
        let fences = match self.fences.iter().flatten().next() {
            None => Fences::default(),
            Some(first) => {
                let mut list = [*first; MOST_FENCES];
                let count = self.fences.iter().flatten().count();
                for (to, from) in list.iter_mut().zip(self.fences.iter().flatten()) {
                    *to = *from;
                }
                Fences::new(origin, list.get(..count).unwrap_or(&[]))?
            }
        };
        let [floor, ceiling] = settings.heights_m.map(|height| height.map(Length::new::<meter>));
        Ok(fences.with_height_limits(HeightLimits::new(floor, ceiling)?))
    }
}

impl From<ControlError> for SetupError {
    fn from(error: ControlError) -> Self {
        Self::Control(error.into())
    }
}
