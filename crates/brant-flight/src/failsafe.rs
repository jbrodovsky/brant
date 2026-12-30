//! What a vehicle does by itself when something goes wrong.
//!
//! | What goes wrong | What the vehicle does | Until |
//! |---|---|---|
//! | [A part fails](Failsafe::PartFails) for [`LASTING_FAILURE`]: there is no state, no attitude or no actuator setting | Its actuators go off, wherever it is | It is disarmed |
//! | [The navigation is lost](Failsafe::NavigationLost): for the [`lasting`](LostLimits::lasting) time of the [`lost_limits`] it has been more uncertain than they allow | It comes down level | It can be trusted again, or it is on the ground |
//! | [It can't follow its path](Failsafe::CannotFollow) for [`LASTING_FAILURE`] | It comes down level | It is on the ground |
//! | [It loses height](Failsafe::LosesHeight) and can't get back to its leg | It comes down level | It is on the ground |
//! | [It is on the wrong side of a fence](Failsafe::OutsideFence) | It returns | It is asked for something else |
//! | [It is above its ceiling](Failsafe::AboveCeiling) or [below its floor](Failsafe::BelowFloor) | It returns | It is asked for something else |
//!
//! If several go wrong at once, the first of them in the table counts. **A problem that isn't in the table changes
//! nothing:**
//!
//! - **GNSS is lost.** The vehicle flies on with its other sensors, until its position is uncertain by 50 m.
//!   With positions or velocities [from outside](crate::outside), that can take much longer.
//! - **A source from outside is wrong or silent.** The vehicle goes on without it.
//! - **Linux is silent.** The mission is stored in the vehicle, which flies it to its end and lands.
//!
//! On the ground, and while a vehicle [can't break off](crate::Progress::Committed) what it does, only a part that fails
//! counts. A vehicle that is outside of a fence and lands there, or is on its way back, goes on with that. The floor doesn't
//! hold for a vehicle that climbs, as in its take-off.
//!
//! # When the navigation is back
//!
//! A vehicle that came down because its navigation was lost goes on with what it did before, once everything that this
//! [needs](crate::Mode::needs) can be trusted. It may have drifted, and it is low. So it first climbs where it is, to
//! the height of what it goes on with or to that of a return, whichever is higher. From there it goes straight to its
//! line. **Nobody has checked that way:** it isn't one of the mission. The fences still hold.
//!
//! # In a room or a harbour
//!
//! In a [local frame](crate::NavigationFrame::Local), the table is the same. How soon the navigation is lost depends on the
//! `lost_limits`, and those for aircraft are far too wide for walls that are 3 m away. These times are from simulated vehicles with a
//! cheap IMU, without wind: an x500 that flies at 1 m/s and 1.5 m high with [`indoor_lost_limits`], and an Otter with
//! [`otter::harbour_lost`](crate::otter::harbour_lost). Both act once the navigation has been lost for [a second](LostLimits::lasting).
//!
//! | What is lost | x500 | Otter |
//! |---|---|---|
//! | The position and the heading | It comes down after 3 to 4 s, and stands after 6 to 8 s. | It stops its propellers after 2.5 s, or after 2 minutes with a log for its speed and its turns. |
//! | The height, beside a flat lidar | It comes down after 9 to 10 s, and stands after 12 to 14 s. | It needs none. |
//! | One of two sensors for the height | It flies on. | |
//! | All but the IMU | As for the position. | It stops its propellers after 3 s. |
//! | The IMU | Its motors go off after 0.14 s. | It sails on while cameras show its position and its heading. |
//! | Everything | The same. | Its propellers stop after 0.4 s. |
//!
//! **A vehicle needs room ahead of it and beside it.** It goes on with its mission until its navigation is lost, and is still
//! moving when it stops trying. Without a position, it doesn't know that it drifts either. This is how far away from the place of the
//! loss, along its line and across it, they came to a stop:
//!
//! | What is lost | x500 ahead | beside | Otter ahead | beside |
//! |---|---|---|---|---|
//! | The position and the heading | 7 m | 1.5 m | 4.5 m, in waves of 30 cm 6 m | 0.5 m, in waves 4 m |
//! | The height, beside a flat lidar | 13 m | 1 m | | |
//!
//! Without its height, the x500 still sees its place, so it follows its mission for those 9 s. With a log, the Otter goes on for 2
//! minutes and gets lost slowly: in waves it was up to 14 m beside its line by then.
//!
//! **A short gap changes nothing.** An x500 with a flat lidar flew on through gaps of 2 s in its fixes, and so did the Otter. With gaps
//! of 3 s they may stop, and go on when they see their place again. So give a multirotor at least two fixes per second.
//!
//! **A fence holds for as long as the navigation says where the vehicle is,** and that is until it is lost. In those seconds, it is
//! as exact as the navigation, which gets worse. Once the vehicle comes down or drifts, no fence turns it back.
//!
//! # What it doesn't notice
//!
//! - **An IMU that is wrong,** but goes on. The estimator believes it.
//! - **A heading that is wrong** by more than the estimator says, as beside a magnet.
//! - **A loss of height while it holds a command,** such as in a take-off or while another program
//!   [steers](crate::Commander::steer) it. Only a leg says how high it should be. In a room it notices none at all, because
//!   it looks for 20 m.
//! - **A table, if a range finder alone shows the height.** The navigation takes the table for the floor, and the vehicle climbs by
//!   itself. If a failsafe does bring it down, the descent goes by the same navigation: it can miss the landing, and the vehicle can
//!   climb again, for as long as its motors run. So it needs a barometer or another source of its height as well.
//! - **An empty battery.** There is none yet.

use core::fmt;

use strapdown::uom::si::f64::{Angle, Length, Velocity};
use strapdown::uom::si::{angle, length, velocity};
use strapdown::{HealthLimits, Micros};

use crate::fences::Breach;
use crate::mode::Activity;
use crate::{ControlFault, Doubted, Failure, LASTING_DOUBT, Mode, Status};

/// For how long a part may fail before a vehicle acts on it.
///
/// Meanwhile the vehicle keeps its last thrust, and isn't turned. In simulation, an x500 that got no IMU data for 140 ms
/// just after a corner caught itself in each of 300 flights.
pub const LASTING_FAILURE: Micros = Micros(140_000);

/// When the navigation of a vehicle is lost, for [`CommanderConfig::lost_limits`](crate::CommanderConfig::lost_limits).
///
/// There are numbers for [aircraft](lost_limits), for a [multirotor in a room](indoor_lost_limits), and for a boat on [open
/// water](crate::otter::lost) and [in a harbour](crate::otter::harbour_lost). For others, change the uncertainty of one of them. A
/// [`From`] adds the time of [`LASTING_DOUBT`]:
///
/// ```
/// use brant_flight::strapdown::HealthLimits;
/// use brant_flight::strapdown::uom::si::f64::Length;
/// use brant_flight::strapdown::uom::si::length::meter;
/// use brant_flight::{LASTING_DOUBT, LostLimits, lost_limits};
///
/// let of_a_robot = LostLimits::from(HealthLimits {
///     position: Length::new::<meter>(5.0),
///     ..lost_limits().uncertainty
/// });
/// assert_eq!(of_a_robot.lasting, LASTING_DOUBT);
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LostLimits {
    /// How uncertain it is at least then. The times without a measurement in here count for nothing.
    pub uncertainty: HealthLimits,
    /// For how long it has to be that uncertain, without a break: more than zero.
    ///
    /// The vehicle still goes on with its mission meanwhile. In a room, a second is a metre nearer to the wall. But a gap in the
    /// fixes that is over soon shouldn't bring it down. A very long time means that a lost navigation never stops the vehicle.
    pub lasting: Micros,
}

impl LostLimits {
    /// Checks that every number can be used.
    ///
    /// # Errors
    ///
    /// Returns a [`Navigation`](ControlFault::Navigation) if a limit of the `uncertainty` isn't a number above zero, and a
    /// [`Setting`](ControlFault::Setting) if `lasting` is zero.
    pub fn check(&self) -> Result<(), ControlFault> {
        self.uncertainty.check()?;
        if self.lasting == Micros(0) {
            return Err(ControlFault::Setting("lost_limits: lasting is zero"));
        }
        Ok(())
    }
}

impl From<HealthLimits> for LostLimits {
    /// It is lost after [`LASTING_DOUBT`].
    fn from(uncertainty: HealthLimits) -> Self {
        Self {
            uncertainty,
            lasting: LASTING_DOUBT,
        }
    }
}

/// When the navigation of an aircraft outdoors is lost.
///
/// The position may be off by 50 m, the height by 20 m, the velocity by 5 m/s, the tilt by 5 degrees and the heading by
/// 45 degrees (RMS), and for [`LASTING_DOUBT`] also by more. After a gap of the IMU data in a hard turn, the tilt can be uncertain
/// by more than that. Then it isn't sure that the estimator finds back.
///
/// The times without a measurement have no limit. What counts is how uncertain that has made the navigation.
///
/// **This is far too much for a room or a harbour.** [`indoor_lost_limits`] and [`otter::harbour_lost`](crate::otter::harbour_lost)
/// are for those.
pub fn lost_limits() -> LostLimits {
    LostLimits::from(HealthLimits {
        position: Length::new::<length::meter>(50.0),
        height: Length::new::<length::meter>(20.0),
        velocity: Velocity::new::<velocity::meter_per_second>(5.0),
        tilt: Angle::new::<angle::degree>(5.0),
        heading: Angle::new::<angle::degree>(45.0),
        silence: Micros(u64::MAX),
        attitude_silence: Micros(u64::MAX),
    })
}

/// The [`lost_limits`] of a multirotor in a room, where walls are a few metres away and a source shows its place to centimetres.
///
/// The position may be off by 15 cm, the height by 25 cm, the velocity by 0.5 m/s, the tilt by 5 degrees and the heading by 20
/// degrees (RMS), and by more for a second. The limits for the outdoors would let it fly on for half a minute without its source, and
/// by then it is far beyond the walls. [`indoor_health_limits`] go with these.
///
/// They are for a source that shows the place at least twice per second. With one fix per second, 2 of 30 simulated flights by a flat
/// lidar came down for nothing. How much room a loss takes is [above](self#in-a-room-or-a-harbour).
pub fn indoor_lost_limits() -> LostLimits {
    LostLimits {
        uncertainty: HealthLimits {
            position: Length::new::<length::meter>(0.15),
            height: Length::new::<length::meter>(0.25),
            velocity: Velocity::new::<velocity::meter_per_second>(0.5),
            heading: Angle::new::<angle::degree>(20.0),
            ..lost_limits().uncertainty
        },
        lasting: Micros(1_000_000),
    }
}

/// From when on the navigation of a multirotor in a room isn't trusted, for
/// [`CommanderConfig::health_limits`](crate::CommanderConfig::health_limits): so that it doesn't take off.
///
/// The position may be off by 10 cm, the height by 15 cm, the velocity by 0.2 m/s, the tilt by 2 degrees and the heading by 10 degrees
/// (RMS). It needs a measurement of each every 2 s, but for the tilt and the heading, which are good for a minute.
pub fn indoor_health_limits() -> HealthLimits {
    HealthLimits {
        position: Length::new::<length::meter>(0.1),
        height: Length::new::<length::meter>(0.15),
        velocity: Velocity::new::<velocity::meter_per_second>(0.2),
        heading: Angle::new::<angle::degree>(10.0),
        silence: Micros(2_000_000),
        ..HealthLimits::default()
    }
}

/// Why a vehicle does something else than it was asked to do. The [module](self) says what it does.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Failsafe {
    /// A part that the vehicle can't fly without has failed for too long.
    PartFails(Failure),
    /// A part of the navigation is too uncertain, also for a vehicle that has no other choice.
    NavigationLost(Doubted),
    /// The path fails, or the vehicle was given a leg that it can't follow.
    CannotFollow(Failure),
    /// The vehicle is far below its leg and doesn't come closer, also without its airspeed sensor. Its motor may have
    /// failed.
    LosesHeight,
    /// The vehicle is where a fence forbids it to be.
    OutsideFence {
        /// The number of the fence. The first one is number 1.
        fence: usize,
    },
    /// The vehicle isn't below its [ceiling](crate::HeightLimits).
    AboveCeiling,
    /// The vehicle isn't above its [floor](crate::HeightLimits), though it neither climbs nor lands.
    BelowFloor,
}

impl From<Breach> for Failsafe {
    fn from(breach: Breach) -> Self {
        match breach {
            Breach::Fence(fence) => Self::OutsideFence { fence },
            Breach::Ceiling => Self::AboveCeiling,
            Breach::Floor => Self::BelowFloor,
        }
    }
}

impl fmt::Display for Failsafe {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::PartFails(failure) => write!(f, "a part of the autopilot fails: {}", failure.fault),
            Self::NavigationLost(doubted) => write!(f, "the navigation is lost: {doubted}"),
            Self::CannotFollow(failure) => write!(f, "the vehicle can't follow its path: {}", failure.fault),
            Self::LosesHeight => write!(f, "the vehicle can't hold its height"),
            Self::OutsideFence { fence } => write!(f, "the vehicle is on the wrong side of fence {fence}"),
            Self::AboveCeiling => write!(f, "the vehicle is above its ceiling"),
            Self::BelowFloor => write!(f, "the vehicle is below its floor"),
        }
    }
}

/// What a vehicle does because of a [`Failsafe`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Reaction {
    SwitchOff,
    Descend,
    Return,
}

/// All that is wrong at one moment.
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct Problems {
    /// A part without which nothing can be flown has failed for long enough.
    pub(crate) part: Option<Failure>,
    pub(crate) navigation: Option<Doubted>,
    /// The path has failed for long enough.
    pub(crate) path: Option<Failure>,
    pub(crate) loses_height: bool,
    /// What forbids the place where the vehicle is.
    pub(crate) breach: Option<Breach>,
}

impl Problems {
    /// What a vehicle does about them. `None` is to go on with what it does. This is the table of the [module](self).
    pub(crate) fn reaction(&self, activity: Activity) -> Option<(Failsafe, Reaction)> {
        if let Some(failure) = self.part {
            return Some((Failsafe::PartFails(failure), Reaction::SwitchOff));
        }
        let mode = match activity {
            Activity::InTheAir(mode) => mode,
            Activity::Steered => Mode::Hold,
            Activity::Disarmed | Activity::OnTheGround | Activity::Committed => return None,
        };
        if mode == Mode::Descend {
            return None;
        }
        if let Some(failsafe) = self.reason_to_descend() {
            return Some((failsafe, Reaction::Descend));
        }
        let breach = self.breach.filter(|_| !matches!(mode, Mode::Return | Mode::Land))?;
        Some((breach.into(), Reaction::Return))
    }

    fn reason_to_descend(&self) -> Option<Failsafe> {
        let navigation = self.navigation.map(Failsafe::NavigationLost);
        let path = self.path.map(Failsafe::CannotFollow);
        let height = self.loses_height.then_some(Failsafe::LosesHeight);
        navigation.or(path).or(height)
    }
}

/// The part of an autopilot without which nothing can be flown, if one has failed for [`LASTING_FAILURE`].
pub(crate) fn lasting_failure(status: &Status, now: Micros) -> Option<Failure> {
    let parts = [status.state, status.command, status.attitude, status.allocation];
    parts.into_iter().flatten().find(|failure| has_lasted(failure, now))
}

/// Whether something has failed for [`LASTING_FAILURE`].
pub(crate) fn has_lasted(failure: &Failure, now: Micros) -> bool {
    now.since(failure.since).is_some_and(|time| time >= LASTING_FAILURE)
}

#[cfg(test)]
mod tests {
    use super::{Failsafe, Problems, Reaction, has_lasted, lasting_failure, lost_limits};
    use crate::fences::Breach;
    use crate::mode::Activity;
    use crate::{ControlFault, Doubted, Failure, Mode, Status};
    use std::string::ToString;
    use strapdown::{Doubt, Micros, NavQuantity};

    const FAILURE: Failure = Failure {
        since: Micros(1_000_000),
        fault: ControlFault::Path("there is no leg to follow"),
    };
    const DOUBTED: Doubted = Doubted {
        quantity: NavQuantity::Position,
        doubt: Doubt::TooUncertain,
        since: Micros(1_000_000),
    };

    /// Each problem alone, in the order in which they count, with what the vehicle does on its mission.
    fn each() -> [(Problems, Failsafe, Reaction); 5] {
        let none = Problems::default();
        [
            (
                Problems {
                    part: Some(FAILURE),
                    ..none
                },
                Failsafe::PartFails(FAILURE),
                Reaction::SwitchOff,
            ),
            (
                Problems {
                    navigation: Some(DOUBTED),
                    ..none
                },
                Failsafe::NavigationLost(DOUBTED),
                Reaction::Descend,
            ),
            (
                Problems {
                    path: Some(FAILURE),
                    ..none
                },
                Failsafe::CannotFollow(FAILURE),
                Reaction::Descend,
            ),
            (
                Problems {
                    loses_height: true,
                    ..none
                },
                Failsafe::LosesHeight,
                Reaction::Descend,
            ),
            (
                Problems {
                    breach: Some(Breach::Fence(2)),
                    ..none
                },
                Failsafe::OutsideFence { fence: 2 },
                Reaction::Return,
            ),
        ]
    }

    fn both(one: &Problems, other: &Problems) -> Problems {
        Problems {
            part: one.part.or(other.part),
            navigation: one.navigation.or(other.navigation),
            path: one.path.or(other.path),
            loses_height: one.loses_height || other.loses_height,
            breach: one.breach.or(other.breach),
        }
    }

    #[test]
    fn of_two_problems_the_first_in_the_table_counts() {
        for (index, (first, failsafe, reaction)) in each().iter().enumerate() {
            for (second, ..) in &each()[index..] {
                for problems in [both(first, second), both(second, first)] {
                    let found = problems.reaction(Activity::InTheAir(Mode::Mission));
                    assert_eq!(found, Some((*failsafe, *reaction)));
                }
            }
        }
        assert_eq!(Problems::default().reaction(Activity::InTheAir(Mode::Mission)), None);
    }

    #[test]
    fn what_the_vehicle_does_depends_on_what_it_does_already() {
        use Reaction::{Descend, Return, SwitchOff};
        let (off, down, back) = (Some(SwitchOff), Some(Descend), Some(Return));
        let in_the_air = Activity::InTheAir;
        // For a part, the navigation, the path, the height and a fence.
        let table = [
            (Activity::OnTheGround, [off, None, None, None, None]),
            (Activity::Committed, [off, None, None, None, None]),
            (in_the_air(Mode::TakeOff), [off, down, down, down, back]),
            (in_the_air(Mode::Mission), [off, down, down, down, back]),
            (in_the_air(Mode::Hold), [off, down, down, down, back]),
            (Activity::Steered, [off, down, down, down, back]),
            (in_the_air(Mode::Return), [off, down, down, down, None]),
            (in_the_air(Mode::Land), [off, down, down, down, None]),
            (in_the_air(Mode::Descend), [off, None, None, None, None]),
        ];
        for (activity, expected) in table {
            let found = each().map(|(problems, ..)| problems.reaction(activity).map(|(_, reaction)| reaction));
            assert_eq!(found, expected, "{activity:?}");
        }
    }

    #[test]
    fn a_forbidden_height_counts_as_a_fence_does() {
        for (breach, failsafe, words) in [
            (
                Breach::Ceiling,
                Failsafe::AboveCeiling,
                "the vehicle is above its ceiling",
            ),
            (Breach::Floor, Failsafe::BelowFloor, "the vehicle is below its floor"),
        ] {
            let problems = Problems {
                breach: Some(breach),
                ..Problems::default()
            };
            assert_eq!(problems.reaction(Activity::Steered), Some((failsafe, Reaction::Return)));
            assert_eq!(problems.reaction(Activity::InTheAir(Mode::Return)), None);
            assert_eq!(failsafe.to_string(), words);
        }
    }

    #[test]
    fn only_the_parts_that_are_always_needed_count_and_only_after_140_ms() {
        let (early, late) = (Micros(1_139_999), Micros(1_140_000));
        assert!(!has_lasted(&FAILURE, early) && has_lasted(&FAILURE, late));
        let failure = Some(FAILURE);
        let none = Status::default();
        let needed = [
            Status { state: failure, ..none },
            Status {
                command: failure,
                ..none
            },
            Status {
                attitude: failure,
                ..none
            },
            Status {
                allocation: failure,
                ..none
            },
        ];
        for status in needed {
            assert_eq!(lasting_failure(&status, early), None);
            assert_eq!(lasting_failure(&status, late), failure);
        }
        let others = Status {
            event: failure,
            path: failure,
            airspeed: failure,
            ..none
        };
        assert_eq!(lasting_failure(&others, late), None);
    }

    #[test]
    fn a_failsafe_says_why() {
        let words = each().map(|(_, failsafe, _)| failsafe.to_string());
        assert_eq!(
            words,
            [
                "a part of the autopilot fails: path: there is no leg to follow",
                "the navigation is lost: the position is too uncertain",
                "the vehicle can't follow its path: path: there is no leg to follow",
                "the vehicle can't hold its height",
                "the vehicle is on the wrong side of fence 2",
            ]
        );
        assert_eq!(lost_limits().check(), Ok(()));
    }
}
