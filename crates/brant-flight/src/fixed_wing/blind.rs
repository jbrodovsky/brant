//! How a fixed-wing comes down when its navigation knows neither its height nor how fast it sinks.
//!
//! That is so soon after the last sensor that shows the height is gone. An aircraft that flares by such a navigation does it far too high or not at all, and
//! without a flare a glide with the motor off ends at 11 m/s. So it comes down without any flare:
//!
//! 1. **It sinks slowly with its motor on,** at the [`blind_sink_rate`](LandingProcedure::blind_sink_rate), with the nose and the throttle where its properties say.
//!    With an IMU alone, its attitude is off by degrees after a minute or two, and then it might not sink at all. So after a minute it sinks faster and faster.
//! 2. **When something brakes it, it switches the motor off to see what that was.** The navigation may be wrong about the speed, but not about how
//!    much that changes within a second. The ground now brakes it harder than the air can. If nothing does, it was a gust, and the aircraft sinks on with its motor.
//!    Once it has been braked as hard for 2 s, it is down and the motor stays off.
//!    It also looks every 10 s without anything that brakes it, in case it missed the ground.
//! 3. **When its speed doesn't change any more, it stands still,** whatever speed the navigation shows.
//!
//! **This needs ground that brakes.** On ice, the aircraft slides on with its motor until one of these looks finds it at rest.

use strapdown::uom::si::f64::{Time, Velocity};
use strapdown::uom::si::velocity;
use strapdown::{LinearVelocity, Ltp, Vec3};

use super::manoeuvres::Told;
use super::{FixedWingCommand, LandingProcedure};
use crate::{Instruction, Progress, Situation};

/// The motor goes off when the aircraft gets slower by this much, in m/s, within a second. An Aerosonde that slides on its belly loses 2.3 m/s or
/// more while the motor pulls.
const BRAKED: f64 = 2.0;

/// With the motor off, an aircraft that loses at least this much speed in each second is on the ground, in m/s^2. An Aerosonde loses 4.5 there, and
/// 2.5 in level flight at 26 m/s.
const BRAKED_BY_THE_GROUND: f64 = 3.4;

/// How long one look at a slide takes, in s.
const LOOK: f64 = 0.5;

/// The aircraft sinks for at most this long before it switches the motor off for a look, in s.
const LONGEST_WITHOUT_A_LOOK: f64 = 10.0;

/// So many looks in a row that show the ground leave no doubt: 2 s, in which a gust would have to change the speed by 7 m/s.
const LOOKS_TO_BE_SURE: u8 = 4;

/// After so many seconds, the aircraft begins to sink faster.
const SINKS_FASTER_AFTER: f64 = 60.0;

/// By how much faster it sinks with each second after that, in m/s^2.
const SINKS_FASTER_BY: f64 = 0.02;

/// By how much faster it sinks at most, in m/s. That bounds how hard it comes down.
const SINKS_FASTER_AT_MOST: f64 = 1.5;

/// What a look at an aircraft shows whose motor is off.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Seen {
    /// Something brakes it harder than the air can.
    TheGround,
    /// Its velocity doesn't change.
    Standstill,
    /// It gets slower as in the air.
    TheAir,
}

/// A way down without a height.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub(super) struct BlindDescent {
    /// A moment not long ago, and the velocity that the navigation had then.
    before: Option<(Time, Vec3<Ltp, LinearVelocity>)>,
    /// Since when it has sunk with the motor on.
    sinks_since: Option<Time>,
    /// Since when the motor has been off.
    slides_since: Option<Time>,
    /// What the last look showed.
    last_seen: Option<Seen>,
    /// How many looks in a row have shown the ground.
    looks_at_the_ground: u8,
}

impl BlindDescent {
    /// What to do now, and how far the aircraft has got.
    pub(super) fn go_on(&mut self, now: &Situation, procedure: &LandingProcedure) -> Told {
        let progress = match self.slides_since {
            None => {
                self.sink(now);
                Progress::InTheAir
            }
            Some(since) if now.elapsed - since >= procedure.longest_slide => Progress::Done,
            Some(_) => self.slide(now, procedure),
        };
        let command = if self.slides_since.is_some() {
            FixedWingCommand::Slide
        } else {
            FixedWingCommand::Sink {
                airspeed: procedure.airspeed,
                sink_rate: procedure.blind_sink_rate + faster_after(now.elapsed),
            }
        };
        (Instruction::Command(command), progress)
    }

    fn sink(&mut self, now: &Situation) {
        let (duration, change) = self.change(now);
        let since = *self.sinks_since.get_or_insert(now.elapsed);
        let is_time_to_look = (now.elapsed - since).value >= LONGEST_WITHOUT_A_LOOK;
        if is_time_to_look || braked_along_the_nose(change, now) >= BRAKED {
            *self = Self {
                slides_since: Some(now.elapsed),
                ..Self::default()
            };
        } else if duration >= 1.0 {
            self.before = None;
        }
    }

    /// One look can be wrong, because the aircraft may come to rest in the middle of it, or a gust may hold it up. So two have to agree.
    fn slide(&mut self, now: &Situation, procedure: &LandingProcedure) -> Progress {
        let (duration, change) = self.change(now);
        if duration < LOOK {
            return Progress::Committed;
        }
        self.before = None;
        let seen = if change.si().norm() < procedure.standstill_speed.value * LOOK {
            Seen::Standstill
        } else if change.si().xy().norm() >= BRAKED_BY_THE_GROUND * duration {
            Seen::TheGround
        } else {
            Seen::TheAir
        };
        let is_sure = self.last_seen.replace(seen) == Some(seen);
        if self.looks_at_the_ground < LOOKS_TO_BE_SURE {
            self.looks_at_the_ground = if seen == Seen::TheGround {
                self.looks_at_the_ground.saturating_add(1)
            } else {
                0
            };
        }
        match seen {
            Seen::Standstill if is_sure => Progress::Done,
            Seen::TheAir if is_sure && self.looks_at_the_ground < LOOKS_TO_BE_SURE => {
                *self = Self::default();
                Progress::InTheAir
            }
            _ => Progress::Committed,
        }
    }

    /// For how many seconds it has been since the moment before, and how the velocity has changed.
    fn change(&mut self, now: &Situation) -> (f64, Vec3<Ltp, LinearVelocity>) {
        let velocity = now.state.velocity;
        let (since, before) = *self.before.get_or_insert((now.elapsed, velocity));
        ((now.elapsed - since).value, velocity - before)
    }
}

/// By how much faster than at first the aircraft sinks after this time.
fn faster_after(elapsed: Time) -> Velocity {
    let faster = (elapsed.value - SINKS_FASTER_AFTER) * SINKS_FASTER_BY;
    Velocity::new::<velocity::meter_per_second>(faster.clamp(0.0, SINKS_FASTER_AT_MOST))
}

/// How much slower the aircraft has got along its nose, in m/s. The nose points where it does now: an aircraft that only turns it in a gust isn't
/// braked.
fn braked_along_the_nose(change: Vec3<Ltp, LinearVelocity>, now: &Situation) -> f64 {
    -(now.state.attitude.inverse() * change).si().x
}

#[cfg(test)]
mod tests {
    use super::{BlindDescent, faster_after};
    use crate::testing::{meters, seconds};
    use crate::{FixedWingCommand, FlightState, Instruction, PathPoint, Progress, Situation, aerosonde};
    use std::vec::Vec;
    use strapdown::uom::si::f64::{Angle, Velocity};
    use strapdown::uom::si::{angle, velocity};
    use strapdown::{Micros, RollPitchHeading, Rot, Vec3};

    /// An aircraft whose navigation shows this speed to the north, in m/s, while its nose points so many degrees to the east of that.
    fn at(speed: f64, nose: f64, elapsed: f64) -> Situation {
        let attitude = RollPitchHeading {
            heading: Angle::new::<angle::degree>(nose),
            ..RollPitchHeading::default()
        };
        let place = PathPoint {
            north: meters(0.0),
            east: meters(0.0),
            height: meters(0.0),
        };
        Situation {
            state: FlightState {
                time: Micros(0),
                position: Vec3::zeros(),
                velocity: Vec3::north_east_down::<velocity::meter_per_second>(speed, 0.0, 0.0),
                attitude: Rot::from_roll_pitch_heading(attitude),
                rate: Vec3::zeros(),
                height: place.height,
                dynamic_pressure: None,
            },
            setpoint: None,
            height_above_ground: None,
            height_deviation: meters(50.0),
            sink_rate_deviation: Velocity::new::<velocity::meter_per_second>(2.0),
            start: place,
            start_heading: Angle::default(),
            elapsed: seconds(elapsed),
        }
    }

    /// What the aircraft is told at these moments of its way down, and how far it has got at the last of them.
    fn fly(moments: &[(f64, f64, f64)]) -> (bool, Progress) {
        let mut descent = BlindDescent::default();
        let mut last = (false, Progress::InTheAir);
        for &(speed, nose, elapsed) in moments {
            let (told, progress) = descent.go_on(&at(speed, nose, elapsed), &aerosonde::procedures().landing);
            let slides = matches!(told, Instruction::Command(FixedWingCommand::Slide));
            last = (slides, progress);
        }
        last
    }

    const IN_THE_AIR: [(f64, f64, f64); 2] = [(14.0, 0.0, 0.0), (13.8, 0.0, 1.0)];
    /// The motor goes off at 2 s.
    const BRAKED: [(f64, f64, f64); 2] = [(11.7, 0.0, 1.6), (9.5, 0.0, 2.0)];

    /// The navigation shows 12 m/s less than the true speed.
    #[test]
    fn it_slides_while_the_ground_brakes_it_and_is_done_once_its_speed_stays() {
        assert_eq!(fly(&IN_THE_AIR), (false, Progress::InTheAir));
        let mut slide = [&IN_THE_AIR[..], &BRAKED].concat();
        assert!(fly(&slide).0);
        slide.extend([(9.4, 0.0, 2.02), (7.2, 0.0, 2.53), (7.1, 0.0, 2.55), (4.9, 0.0, 3.06)]);
        assert_eq!(fly(&slide), (true, Progress::Committed));
        // It stops between two looks, and then stands still.
        slide.extend([(4.8, 0.0, 3.08), (3.9, 0.0, 3.59), (3.9, 0.0, 3.61), (3.8, 0.0, 4.12)]);
        assert_eq!(fly(&slide), (true, Progress::Committed));
        slide.extend([(3.8, 0.0, 4.14), (3.8, 0.0, 4.65)]);
        assert_eq!(fly(&slide), (true, Progress::Done));
    }

    #[test]
    fn a_gust_that_brakes_it_for_a_moment_is_not_the_ground() {
        let mut gust = [&IN_THE_AIR[..], &BRAKED].concat();
        gust.extend([(9.4, 0.0, 2.02), (8.2, 0.0, 2.53), (8.1, 0.0, 2.55), (6.9, 0.0, 3.06)]);
        assert_eq!(fly(&gust), (false, Progress::InTheAir));
    }

    #[test]
    fn it_notices_the_ground_when_it_slides_sideways() {
        let mut slide = [&IN_THE_AIR[..], &BRAKED].concat();
        slide.extend([
            (9.4, 80.0, 2.02),
            (7.2, 85.0, 2.53),
            (7.1, 90.0, 2.55),
            (4.9, 95.0, 3.06),
        ]);
        assert_eq!(fly(&slide), (true, Progress::Committed));
    }

    /// A navigation whose attitude is off shows an aircraft that gets faster while it stands still.
    #[test]
    fn it_stays_down_once_the_ground_has_braked_it_for_two_seconds() {
        let speeds = [(2.02, 9.4), (4.13, 0.6), (5.2, 1.7), (6.3, 2.8)];
        let mut slide = [&IN_THE_AIR[..], &BRAKED].concat();
        for pair in speeds.windows(2) {
            let [(begin, from), (end, to)] = [pair[0], pair[1]];
            let speed = |time: f64| from + (to - from) * (time - begin) / (end - begin);
            slide.extend(
                (0..50)
                    .map(|step| begin + (end - begin) * f64::from(step) / 50.0)
                    .map(|time| (speed(time), 0.0, time)),
            );
        }
        assert_eq!(fly(&slide), (true, Progress::Committed));
    }

    #[test]
    fn it_sinks_faster_after_a_minute() {
        let rates = [30.0, 60.0, 110.0, 1000.0].map(|elapsed| faster_after(seconds(elapsed)).value);
        assert_eq!(rates, [0.0, 0.0, 1.0, 1.5]);
    }

    #[test]
    fn it_finds_out_that_it_stands_still_even_if_it_missed_the_ground() {
        let mut waits: Vec<_> = (0..=10).map(|second| (3.0, 0.0, f64::from(second))).collect();
        assert_eq!(fly(&waits), (true, Progress::InTheAir));
        waits.extend([
            (3.0, 0.0, 10.02),
            (3.0, 0.0, 10.53),
            (3.0, 0.0, 10.55),
            (3.0, 0.0, 11.06),
        ]);
        assert_eq!(fly(&waits), (true, Progress::Done));
    }

    #[test]
    fn a_gust_that_turns_its_nose_does_not_brake_it() {
        let turned = [(26.0, 0.0, 0.0), (25.5, 30.0, 0.5)];
        assert_eq!(fly(&turned), (false, Progress::InTheAir));
    }
}
