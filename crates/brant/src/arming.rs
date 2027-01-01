//! What a vehicle needs before it can be armed: a state to start from, and a mission that it can fly.

use core::fmt;

use strapdown::uom::si::angle::degree;
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::{HealthLimits, Missing, NotAligned, StartState};

use crate::stages::Route;
use crate::{ControlFault, Manoeuvres, Mission, Mode, NavigationFrame, Stage};

/// The largest standard deviation of a start heading that later measurements can still correct, in degrees. An alignment with a
/// magnetometer or another source of headings refuses one with more.
const CORRECTABLE_HEADING: f64 = 30.0;

/// One thing that keeps a vehicle from being armed. It prints as a sentence for whoever waits for it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Obstacle {
    /// The [`Aligner`](strapdown::Aligner) can't say yet where the vehicle is and how it stands.
    Alignment(Missing),
    /// No mission was loaded.
    NoMission,
    /// The vehicle can't fly a part of its mission, or of the way back from there. This is the first such part.
    CannotFly {
        /// The part.
        stage: Stage,
        /// What the vehicle says about it.
        fault: ControlFault,
    },
    /// The mission leads across a fence.
    CrossesFence {
        /// The number of the item that does. It is 1 if the start is in a forbidden place.
        item: usize,
        /// The number of the fence.
        fence: usize,
    },
    /// The mission leads to a height that isn't above the [floor](crate::HeightLimits).
    BelowFloor {
        /// The number of the item that does.
        item: usize,
    },
    /// The mission leads to a height that isn't below the [ceiling](crate::HeightLimits).
    AboveCeiling {
        /// The number of the item that does.
        item: usize,
    },
    /// The [`return_height`](crate::CommanderConfig::return_height) isn't below the [ceiling](crate::HeightLimits). The vehicle
    /// would climb there if something went wrong, also in a mission without a waypoint.
    ReturnsAboveCeiling,
    /// The way back from an item leads across a fence, though the way there doesn't. A vehicle flies back higher, no lower than at
    /// its [`return_height`](crate::CommanderConfig::return_height), and climbs there from any place on its way.
    ReturnsAcrossFence {
        /// The number of the item.
        item: usize,
        /// The number of the fence.
        fence: usize,
    },
    /// The fences are in another [frame](NavigationFrame) than the one that the vehicle navigates in: one is on the Earth, and the
    /// other is local. So nobody knows where they are.
    FencesInOtherFrame,
    /// The start is no place in the [frame](NavigationFrame) that the vehicle navigates in. It is more than 100 km from the
    /// origin of a local frame, or less than that from the centre of the Earth, or not a number. The
    /// [`Aligner`](strapdown::Aligner) may be for the other frame, or [the origin is far from the map](crate::navigation_frame).
    StartInOtherFrame,
    /// Nobody knows where the vehicle is or where it points: the start states no finite uncertainty. A
    /// [`LocalAlignment`](crate::LocalAlignment) with an assigned pose says so after a flight that ended without a solution. Make a
    /// new one, with the pose that the vehicle has.
    StartUnknown,
    /// The heading at the start is too uncertain, as for a vehicle that has no magnetometer and was told no heading either. Whoever
    /// wants to go all the same can allow more, with the heading of [`health_limits`](crate::CommanderConfig::health_limits).
    HeadingTooUncertain {
        /// Its standard deviation.
        sigma: Angle,
        /// The largest that is allowed.
        limit: Angle,
    },
}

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
            Self::HeadingTooUncertain { sigma, limit } => write!(
                f,
                "the heading at the start is uncertain by {:.0} degrees, and {:.0} are allowed",
                sigma.get::<degree>(),
                limit.get::<degree>()
            ),
        }
    }
}

/// All that keeps a vehicle from being armed. It is never empty.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NotReady {
    alignment: Option<NotAligned>,
    mission: Option<Obstacle>,
}

impl NotReady {
    /// Each thing that is in the way, once.
    pub fn reasons(&self) -> impl Iterator<Item = Obstacle> {
        let missing = self.alignment.iter().flat_map(NotAligned::reasons);
        missing.map(Obstacle::Alignment).chain(self.mission)
    }
}

impl fmt::Display for NotReady {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        for (index, reason) in self.reasons().enumerate() {
            let separator = if index == 0 { "" } else { "; " };
            write!(f, "{separator}{reason}")?;
        }
        Ok(())
    }
}

impl core::error::Error for NotReady {}

/// The largest standard deviation of the heading with which a vehicle with these `limits` starts. It may be more than they allow
/// if measurements can still bring it down before the take-off. That waits until they have.
pub(crate) fn most_start_heading(limits: &HealthLimits) -> Angle {
    limits.heading.max(Angle::new::<degree>(CORRECTABLE_HEADING))
}

/// What `vehicle` starts from and what it flies, or all that keeps it from that. `return_height` is above the start, and
/// `obstructing_fence` is what the fences have against the mission.
///
/// While the start isn't known, the mission is checked as if its height was zero in `frame`.
pub(crate) fn check<S: AsRef<StartState>>(
    aligned: Result<S, NotAligned>,
    frame: NavigationFrame,
    most_heading: Angle,
    mission: Option<&Mission>,
    obstructing_fence: Option<Obstacle>,
    return_height: Length,
    vehicle: &impl Manoeuvres,
) -> Result<(S, Route), NotReady> {
    let height = aligned.as_ref().map_or_else(
        |_| Ok(Length::default()),
        |start| height_of_start(start.as_ref(), frame, most_heading),
    );
    let route = height.and_then(|height| {
        let route = Route::new(mission.ok_or(Obstacle::NoMission)?, height, return_height);
        let cannot_fly = |(stage, fault)| Obstacle::CannotFly { stage, fault };
        route.check(vehicle).map_err(cannot_fly)?;
        obstructing_fence.map_or(Ok(route), Err)
    });
    match (aligned, route) {
        (Ok(start), Ok(route)) => Ok((start, route)),
        (aligned, route) => Err(NotReady {
            alignment: aligned.err(),
            mission: route.err(),
        }),
    }
}

/// How high the vehicle starts, if it can start there.
fn height_of_start(start: &StartState, frame: NavigationFrame, most_heading: Angle) -> Result<Length, Obstacle> {
    let StartState { position, sigmas, .. } = start;
    if !(sigmas.position.is_finite() && sigmas.heading.is_finite()) {
        return Err(Obstacle::StartUnknown);
    }
    // An alignment may allow exactly as much, and then a rounding error shouldn't count.
    if sigmas.heading > most_heading * (1.0 + 1e-9) {
        return Err(Obstacle::HeadingTooUncertain {
            sigma: sigmas.heading,
            limit: most_heading,
        });
    }
    let height = frame.height_of(position).ok();
    height
        .filter(|_| frame.can_start_at(position))
        .ok_or(Obstacle::StartInOtherFrame)
}
