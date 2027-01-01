//! What the refusals and doubts say to a person. Where `strapdown` or the autopilot has words for it, these are the same, and the
//! tests of `brant::msgs` compare them.

use core::fmt;

use strapdown::NavQuantity;

use crate::convert::excess_noise;
use crate::message::{Doubts, Failsafe, Fault, Missing, MissionRefusal, Mode, NoisyImu, NotReady, Obstacle, Refusal};

/// Writes each of `items`, with "; " in between.
fn write_list(f: &mut fmt::Formatter<'_>, items: impl Iterator<Item: fmt::Display>) -> fmt::Result {
    for (index, item) in items.enumerate() {
        let separator = if index == 0 { "" } else { "; " };
        write!(f, "{separator}{item}")?;
    }
    Ok(())
}

impl fmt::Display for Refusal {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Disarmed => write!(f, "the vehicle is disarmed"),
            Self::Armed => write!(f, "the vehicle is already armed"),
            Self::OnTheGround => write!(f, "the vehicle is on the ground"),
            Self::InTheAir => write!(f, "the vehicle is in the air"),
            Self::Committed => write!(f, "the vehicle can't break off what it does now"),
            Self::NothingHeld => write!(f, "the vehicle holds nothing that could go on"),
            Self::OutsideFence => write!(f, "the vehicle is on the wrong side of a fence, or too high or too low"),
            Self::Already(mode) => write!(f, "the vehicle is already {mode}"),
            Self::NotReady(reasons) => write!(f, "the vehicle isn't ready: {reasons}"),
            Self::Fault(fault) => write!(f, "the vehicle can't do that: {fault}"),
        }
    }
}

impl core::error::Error for Refusal {}

impl fmt::Display for MissionRefusal {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::WrongChecksum => write!(f, "the mission was damaged on the way"),
            Self::Invalid { item: Some(item) } => write!(f, "item {item} of the mission is wrong"),
            Self::Invalid { item: None } => write!(f, "the mission as a whole is wrong"),
            Self::NotNow(refusal) => write!(f, "{refusal}"),
        }
    }
}

impl core::error::Error for MissionRefusal {}

impl NotReady {
    /// Each reason.
    pub fn reasons(&self) -> impl Iterator<Item = &Obstacle> {
        self.0.iter().flatten()
    }
}

impl fmt::Display for NotReady {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write_list(f, self.reasons())
    }
}

impl core::error::Error for NotReady {}

impl fmt::Display for Obstacle {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Alignment(missing) => write!(f, "{missing}"),
            Self::NoMission => write!(f, "there is no mission"),
            Self::CannotFly { stage, fault } => {
                let way_back = if stage.mode == Mode::Return {
                    "the way back from "
                } else {
                    ""
                };
                write!(
                    f,
                    "{way_back}item {} of the mission can't be flown: {fault}",
                    stage.item
                )
            }
            Self::CrossesFence { item, fence } => write!(f, "item {item} of the mission leads across fence {fence}"),
            Self::BelowFloor { item } => write!(f, "item {item} of the mission isn't above the floor"),
            Self::AboveCeiling { item } => write!(f, "item {item} of the mission isn't below the ceiling"),
            Self::ReturnsAcrossFence { item, fence } => {
                write!(
                    f,
                    "the way back from item {item} of the mission leads across fence {fence}"
                )
            }
            Self::ReturnsAboveCeiling => write!(f, "the height of the way back isn't below the ceiling"),
            Self::FencesInOtherFrame => {
                write!(f, "the fences are in another navigation frame than the vehicle")
            }
            Self::StartInOtherFrame => write!(
                f,
                "the start is no place in the navigation frame of the vehicle (in a local frame, within 100 km of the origin)"
            ),
            Self::StartUnknown => write!(f, "nobody knows where the vehicle is since its last flight"),
            Self::HeadingTooUncertain { sigma_deg, limit_deg } => write!(
                f,
                "the heading at the start is uncertain by {sigma_deg:.0} degrees, and {limit_deg:.0} are allowed"
            ),
        }
    }
}

impl fmt::Display for Failsafe {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::PartFails(failure) => write!(f, "a part of the autopilot fails: {}", failure.fault),
            Self::NavigationLost => write!(f, "the navigation is lost"),
            Self::CannotFollow(failure) => write!(f, "the vehicle can't follow its path: {}", failure.fault),
            Self::LosesHeight => write!(f, "the vehicle can't hold its height"),
            Self::OutsideFence { fence } => write!(f, "the vehicle is on the wrong side of fence {fence}"),
            Self::AboveCeiling => write!(f, "the vehicle is above its ceiling"),
            Self::BelowFloor => write!(f, "the vehicle is below its floor"),
        }
    }
}

impl fmt::Display for NoisyImu {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let excess = excess_noise(self.accel, self.gyro);
        write!(f, "IMU {} is noisier than stated: the noise of {excess}", self.imu)
    }
}

impl fmt::Display for Missing {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.as_strapdown() {
            Some(missing) => write!(f, "{missing}"),
            None => write!(
                f,
                "something is missing that this version of the protocol has no word for"
            ),
        }
    }
}

impl fmt::Display for Fault {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Control => "a controller or the allocation failed",
            Self::Guidance => "a guidance law failed",
            Self::Navigation => "the navigation solution or a sensor event can't be used",
            Self::Path => "there is no leg to follow, or one that the vehicle can't fly",
            Self::Setting => "a setting can't work",
            Self::AirspeedMissing => "there is no reading of the airspeed, or only an old one",
            Self::AirspeedNotBelieved => "the vehicle doesn't believe the reading of the airspeed",
        })
    }
}

impl fmt::Display for Mode {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::TakeOff => "taking off",
            Self::Mission => "on its mission",
            Self::Hold => "holding",
            Self::Return => "returning",
            Self::Land => "landing",
            Self::Descend => "coming down",
        })
    }
}

/// A doubt, and what it is about.
struct Sentence(NavQuantity, strapdown::Doubt);

impl fmt::Display for Sentence {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "the {} {}", self.0, self.1)
    }
}

/// It prints as nothing if there is no doubt.
impl fmt::Display for Doubts {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let all = [
            (NavQuantity::Position, self.position),
            (NavQuantity::Height, self.height),
            (NavQuantity::Velocity, self.velocity),
            (NavQuantity::Tilt, self.tilt),
            (NavQuantity::Heading, self.heading),
        ];
        let sentences = all.into_iter().filter_map(|(quantity, doubted)| {
            let doubted = doubted?;
            Some(Sentence(quantity, doubted.doubt.into()))
        });
        write_list(f, sentences)
    }
}
