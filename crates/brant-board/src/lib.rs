#![doc = include_str!("../README.md")]
#![no_std]

mod flight;
mod laws;
mod navigator;
mod program;
mod record;
mod settings;
mod step_values;

pub use flight::{Plain, SetupError};
pub use laws::{AnyAttitudeLaw, AnyCourseLaw};
pub use navigator::{LateMeasurements, Sensors};
pub use program::{Answer, ProgramError, Read, Write, run};
pub use record::{Item, LONGEST_ITEM, MOST_BYTES, Measured, Unsupported, write_item};
pub use settings::{
    ArmingSettings, ControllerSettings, EstimatorSettings, FenceSettings, GuidanceSettings, HeadingSettings,
    InsSettings, LimitSettings, Settings, ToldPosition, VehicleSettings,
};
pub use step_values::{STEP_BYTES, StepValues, VALUE_NAMES, VALUES};
