//! The settings that a ground station can read, and set while the vehicle is disarmed.

use core::fmt;

use crate::mavlink::reader::Peer;

/// How many parameters an [`Adapter`](crate::mavlink::Adapter) can hold, besides the system id.
pub const MOST_PARAMETERS: usize = 32;
/// How many bytes MAVLink has for a name.
const LONGEST_NAME: usize = 16;
/// The vehicle's system id. It can be read, and not set. A ground station such as QGroundControl asks for a list of
/// parameters first of all, and MAVLink can't say that a list is empty. Without an answer it asks again and again for
/// two minutes, and doesn't get to the mission in that time.
pub(super) const SYSTEM_ID: &str = "MAV_SYS_ID";

/// One setting of the vehicle, as a ground station sees it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Parameter {
    /// Its name in MAVLink: at most 16 bytes, and not `MAV_SYS_ID`, which the adapter has itself.
    pub name: &'static str,
    /// What it is now, in the unit that the vehicle's config file has it in.
    pub value: f32,
    /// Whether a ground station may set it while the vehicle is disarmed.
    pub can_be_set: bool,
}

/// A ground station wants a [`Parameter`] to have another value, and the vehicle was disarmed when it was last heard.
///
/// It can be armed since then. So the vehicle has to look again before it takes the value.
///
/// Whoever has the vehicle answers with [`Adapter::accept_parameter`](crate::mavlink::Adapter::accept_parameter) or
/// [`Adapter::refuse_parameter`](crate::mavlink::Adapter::refuse_parameter). Until then the ground station hears nothing, and
/// asks again.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ParameterWish {
    /// The name of the parameter.
    pub name: &'static str,
    /// The value that is wanted. It is a number, and nothing else has been checked.
    pub value: f32,
    /// Who wants it.
    pub(super) from: Peer,
}

/// Why the vehicle doesn't do what a [`ParameterWish`] asked for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ParameterRefusal {
    /// It can't work with the value.
    Value,
    /// It is armed by now, or takes no parameters any more.
    NotNow,
}

/// Why an [`Adapter`](crate::mavlink::Adapter) doesn't take a list of parameters.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ParametersError {
    /// There are more than [`MOST_PARAMETERS`].
    TooMany,
    /// This name is empty, longer than 16 bytes, there twice, or `MAV_SYS_ID`.
    Name(&'static str),
    /// The value of the parameter with this name is no number.
    Value(&'static str),
}

impl fmt::Display for ParametersError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::TooMany => write!(f, "there are more than {MOST_PARAMETERS} parameters"),
            Self::Name(name) => write!(
                f,
                "the parameter `{name}` needs a name of its own, of 1 to 16 bytes, which isn't {SYSTEM_ID}"
            ),
            Self::Value(name) => write!(f, "the value of the parameter `{name}` is no number"),
        }
    }
}

impl core::error::Error for ParametersError {}

/// The parameters of a vehicle, in the order that they were given in.
#[derive(Debug, Clone, Copy)]
pub(super) struct Parameters {
    list: [Option<Parameter>; MOST_PARAMETERS],
}

impl Parameters {
    pub(super) const fn none() -> Self {
        Self {
            list: [None; MOST_PARAMETERS],
        }
    }

    /// Those of `given`, if a ground station can be told all of them.
    pub(super) fn new(given: &[Parameter]) -> Result<Self, ParametersError> {
        if given.len() > MOST_PARAMETERS {
            return Err(ParametersError::TooMany);
        }
        let mut parameters = Self::none();
        for (parameter, place) in given.iter().zip(&mut parameters.list) {
            let name = parameter.name;
            let is_taken = given.iter().filter(|other| other.name == name).count() > 1;
            if name.is_empty() || name.len() > LONGEST_NAME || name == SYSTEM_ID || is_taken {
                return Err(ParametersError::Name(name));
            }
            if !parameter.value.is_finite() {
                return Err(ParametersError::Value(name));
            }
            *place = Some(*parameter);
        }
        Ok(parameters)
    }

    /// Those that there are, each with its place.
    pub(super) fn all(&self) -> impl Iterator<Item = (usize, Parameter)> + '_ {
        self.list.iter().flatten().copied().enumerate()
    }

    pub(super) fn count(&self) -> usize {
        self.list.iter().flatten().count()
    }

    pub(super) fn at(&self, place: usize) -> Option<Parameter> {
        self.list.get(place).copied().flatten()
    }

    pub(super) fn named(&self, name: &str) -> Option<(usize, Parameter)> {
        self.all().find(|(_, parameter)| parameter.name == name)
    }

    /// The parameter with this name has this value from now on. Returns its place and what it is now, or `None` if it isn't there or
    /// the value isn't finite.
    pub(super) fn set(&mut self, name: &str, value: f32) -> Option<(usize, Parameter)> {
        if !value.is_finite() {
            return None;
        }
        let mut all = self.list.iter_mut().flatten().enumerate();
        let (place, parameter) = all.find(|(_, parameter)| parameter.name == name)?;
        parameter.value = value;
        Some((place, *parameter))
    }
}
