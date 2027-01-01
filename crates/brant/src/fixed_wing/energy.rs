//! Energy control: from a height and an airspeed to a pitch and a thrust.
//!
//! The propeller's pull beyond the drag makes an aircraft climb, or fly faster, or some of both. As a power over the
//! weight, which is in m/s:
//!
//! ```text
//! (thrust - drag) * airspeed / weight  =  climb rate + airspeed * acceleration / gravity
//! ```
//!
//! So the thrust sets both together, and the pitch only sets how they share the power. Others call this a total energy
//! control system, or TECS. It is from A. A. Lambregts, *Vertical Flight Path and Speed Control Autopilot Design Using
//! Total Energy Principles*, AIAA paper 83-2239, 1983. All powers in this file are over the weight. [`EnergyLoop`]
//! wires up the steps:
//!
//! 1. **Learn** what the numbers of the aircraft get wrong, from what came of the last call.
//! 2. **Ask** for the climb rate that makes up the height, and for the power that brings the airspeed to the wanted
//!    one.
//! 3. **Share** the power that the motor has: the airspeed comes first, and the climb gets what is left.
//! 4. **The climb is the pitch, and the sum of both is the thrust.** When a climb ends, the nose needs a moment to come
//!    down. Until then the aircraft climbs on, and gets the power for that. If the last call didn't get the climb that it
//!    asked for, as in rising air, the nose goes farther at once.
//!
//! # The propeller
//!
//! A propeller pulls less the faster it flies. The first edition of Beard and McLain's *Small Unmanned Aircraft* has
//! this form for it in chapter 4:
//!
//! ```text
//! pull = static thrust * throttle^2 - number * airspeed^2
//! ```
//!
//! Both parts fall with the density of the air. The second one grows with the dynamic pressure, as the drag does. So it
//! counts as drag here, and the thrust is the first part alone.

use crate::blocks::control::ControlInput;
use crate::blocks::elements::{Delay, TimeStep};
use crate::blocks::{Enabled, EnabledInput, diagram};
use regulate::pid::{Gains, Pid};
use regulate::{ControlError, OutputLimits};

use super::{Airflow, FixedWingProperties, FixedWingResponse, GRAVITY, LEAST_AIRSPEED, Line};
use super::{LevelFlight, SEA_LEVEL_DENSITY, airspeed_at, pressure_at, sea_level_pressure};

/// The steepest path that is asked for, up or down, as the climb rate over the airspeed: 30 degrees. The motor's power
/// sets a lower limit in normal flight.
const STEEPEST: f64 = 0.5;

/// The part of the full thrust that a flight may count on. The rest is for gusts, and for holding the airspeed.
const THRUST_TO_COUNT_ON: f64 = 0.95;

/// The part of the drag that a descent may count on. With the throttle closed, the propeller of an Aerosonde brakes 8 N
/// less than the form above says, which is up to a fifth of the drag.
const DRAG_TO_COUNT_ON: f64 = 0.8;

/// The most drag that is learned, as a part of the static thrust: 16.5 N for an Aerosonde. Gliding with the throttle
/// closed takes half of it, since the propeller brakes 8 N less then than the form above says.
const MOST_LEARNED_DRAG: f64 = 0.25;

/// The most pitch that is learned, in degrees.
const MOST_LEARNED_PITCH: f64 = 5.0;

/// How much more climb a flare asks for, for each m/s that is missing. It has 2 s to get the sink rate right.
///
/// With 2, one landing in three was harder than 1.5 m/s in moderate gusts. With 6, the nose began to swing.
const FLARE_GAIN: f64 = 4.0;

/// For how long an error must last in a flare until its integral counts as much as the error itself, in s.
///
/// The aircraft gets slower all the time, so it needs ever more pitch. Without the integral, four times as many
/// landings were too hard.
const FLARE_INTEGRAL_TIME: f64 = 1.0;

diagram! {
    /// From a climb rate and an airspeed to a pitch and a thrust, as the four steps of this file say.
    #[derive(Debug, Clone, Copy, PartialEq)]
    pub(super) struct EnergyLoop {
        input goal: Goal;
        /// How fast the aircraft climbs, in m/s.
        input believed_climb: f64;
        input air: Airflow;
        /// How far the nose should be above the horizon, in rad.
        output pitch: f64;
        /// In N. Zero in a flare.
        output thrust: f64;

        parameter aircraft: EnergyNumbers;
        block elapsed: TimeStep;

        // Step 1: the drag in N and the pitch in rad that have to be added to what the numbers of the aircraft say.
        //
        // If the last call got less power than it asked for, there is more drag than it thought. If it got less climb,
        // the nose has to be higher. Limits don't disturb this, since what was asked for is always within them.
        state last_asked: Delay<Option<Asked>>;
        function asked: unless_it_flares(goal: Goal, asked: Option<Asked>) -> Option<Asked>;
        function present_climb: climb_to_go_by(goal: Goal, asked: Option<Asked>, believed: f64) -> f64;
        function missing_climb: climb_that_is_missing(asked: Option<Asked>, present_climb: f64) -> f64;
        function missing_slope: slope(climb: f64, air: Airflow) -> f64;
        function missing_thrust: EnergyNumbers::thrust_that_is_missing(
            aircraft: EnergyNumbers, asked: Option<Asked>, present_climb: f64, air: Airflow, elapsed: f64
        ) -> f64;
        function drag_to_learn: while_measured(
            air: Airflow, missing_thrust: f64
        ) -> EnabledInput<ControlInput<f64, f64>>;
        // These only integrate.
        block learned_drag: Enabled<Pid<f64>, f64>;
        function pitch_to_learn: while_the_climb_is_known(
            goal: Goal, missing_slope: f64
        ) -> EnabledInput<ControlInput<f64, f64>>;
        block learned_pitch: Enabled<Pid<f64>, f64>;
        wire goal -> asked.goal;
        wire last_asked -> asked.asked;
        wire goal -> present_climb.goal;
        wire asked -> present_climb.asked;
        wire believed_climb -> present_climb.believed;
        wire asked -> missing_climb.asked;
        wire present_climb -> missing_climb.present_climb;
        wire missing_climb -> missing_slope.climb;
        wire air -> missing_slope.air;
        wire aircraft -> missing_thrust.aircraft;
        wire asked -> missing_thrust.asked;
        wire present_climb -> missing_thrust.present_climb;
        wire air -> missing_thrust.air;
        wire elapsed -> missing_thrust.elapsed;
        wire air -> drag_to_learn.air;
        wire missing_thrust -> drag_to_learn.missing_thrust;
        wire drag_to_learn -> learned_drag;
        wire goal -> pitch_to_learn.goal;
        wire missing_slope -> pitch_to_learn.missing_slope;
        wire pitch_to_learn -> learned_pitch;

        // Step 2: the climb rate that makes up the height, and the power that brings the airspeed to the wanted one.
        function wanted_climb: EnergyNumbers::climb_for_height(aircraft: EnergyNumbers, goal: Goal) -> f64;
        function for_airspeed: EnergyNumbers::power_for_airspeed(
            aircraft: EnergyNumbers, goal: Goal, air: Airflow
        ) -> f64;
        wire aircraft -> wanted_climb.aircraft;
        wire goal -> wanted_climb.goal;
        wire aircraft -> for_airspeed.aircraft;
        wire goal -> for_airspeed.goal;
        wire air -> for_airspeed.air;

        // Step 3: the climb that the motor can give next to that.
        function motor: EnergyNumbers::power_of_motor(
            aircraft: EnergyNumbers, goal: Goal, air: Airflow, learned_drag: f64
        ) -> MotorPower;
        function climb: EnergyNumbers::share_for_climb(
            aircraft: EnergyNumbers, wanted: f64, for_airspeed: f64, motor: MotorPower, air: Airflow
        ) -> f64;
        function power: power_to_ask_for(
            climb: f64, present_climb: f64, for_airspeed: f64, motor: MotorPower
        ) -> f64;
        function to_remember: what_was_asked(goal: Goal, power: f64, climb: f64, air: Airflow) -> Option<Asked>;
        wire aircraft -> motor.aircraft;
        wire goal -> motor.goal;
        wire air -> motor.air;
        wire learned_drag -> motor.learned_drag;
        wire aircraft -> climb.aircraft;
        wire wanted_climb -> climb.wanted;
        wire for_airspeed -> climb.for_airspeed;
        wire motor -> climb.motor;
        wire air -> climb.air;
        wire climb -> power.climb;
        wire present_climb -> power.present_climb;
        wire for_airspeed -> power.for_airspeed;
        wire motor -> power.motor;
        wire goal -> to_remember.goal;
        wire power -> to_remember.power;
        wire climb -> to_remember.climb;
        wire air -> to_remember.air;
        wire to_remember -> last_asked;

        // Step 4: the pitch for the climb, and the thrust for the sum of both. In the last moments of a landing, there
        // is no thrust to share. A controller then follows the climb rate much more closely.
        function flare_input: while_it_flares(
            goal: Goal, present_climb: f64
        ) -> EnabledInput<ControlInput<f64, f64>>;
        /// How much more climb a flare asks for, in m/s, on top of the wanted one.
        block flare: Enabled<Pid<f64>, f64>;
        function climb_to_ask: EnergyNumbers::climb_to_ask_for(
            aircraft: EnergyNumbers, goal: Goal, climb: f64, missing_climb: f64, flare: f64, air: Airflow
        ) -> f64;
        function above_path: EnergyNumbers::nose_above_path(aircraft: EnergyNumbers, goal: Goal, air: Airflow) -> f64;
        function nose: nose_for(climb: f64, above_path: f64, learned_pitch: f64, air: Airflow) -> f64;
        function push: thrust_for(goal: Goal, power: f64, motor: MotorPower) -> f64;
        wire goal -> flare_input.goal;
        wire present_climb -> flare_input.present_climb;
        wire flare_input -> flare;
        wire aircraft -> climb_to_ask.aircraft;
        wire goal -> climb_to_ask.goal;
        wire climb -> climb_to_ask.climb;
        wire missing_climb -> climb_to_ask.missing_climb;
        wire flare -> climb_to_ask.flare;
        wire air -> climb_to_ask.air;
        wire aircraft -> above_path.aircraft;
        wire goal -> above_path.goal;
        wire air -> above_path.air;
        wire climb_to_ask -> nose.climb;
        wire above_path -> nose.above_path;
        wire learned_pitch -> nose.learned_pitch;
        wire air -> nose.air;
        wire goal -> push.goal;
        wire power -> push.power;
        wire motor -> push.motor;
        wire nose -> pitch;
        wire push -> thrust;
    }
}

impl EnergyLoop {
    /// The control of an aircraft with these `properties`, whose energy control has made `aircraft` of them.
    pub(super) fn of(
        aircraft: EnergyNumbers,
        properties: &FixedWingProperties,
        response: &FixedWingResponse,
    ) -> Result<Self, ControlError> {
        let learn = Gains::parallel(0.0, 1.0 / response.learning_time.value, 0.0)?;
        let flare = Gains::parallel(FLARE_GAIN, FLARE_GAIN / FLARE_INTEGRAL_TIME, 0.0)?;
        let most_drag = OutputLimits::symmetric(MOST_LEARNED_DRAG * aircraft.static_thrust)?;
        let most_pitch = OutputLimits::symmetric(MOST_LEARNED_PITCH.to_radians())?;
        let most_flare = OutputLimits::symmetric(STEEPEST * properties.stall_speed.value)?;
        Ok(Self::new(EnergyLoopBlocks {
            aircraft,
            elapsed: TimeStep,
            last_asked: Delay::new(None),
            learned_drag: Enabled::new(Pid::new(learn, most_drag), 0.0),
            learned_pitch: Enabled::new(Pid::new(learn, most_pitch), 0.0),
            flare: Enabled::new(Pid::new(flare, most_flare), 0.0),
        }))
    }
}

/// What the energy control should bring about.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Goal {
    /// The true airspeed, in m/s.
    pub(super) airspeed: f64,
    /// In m/s, on top of what makes up `height_to_go`.
    pub(super) climb_rate: f64,
    /// How far the wanted height is above the present one, in m.
    pub(super) height_to_go: f64,
    /// The bank with which the aircraft turns meanwhile, in rad.
    pub(super) bank: f64,
    /// The most thrust that the motor gives, in N.
    pub(super) most_thrust: f64,
    /// Whether only `climb_rate` counts, in straight flight, whatever this does to the airspeed.
    pub(super) is_flaring: bool,
    /// Whether the navigation knows how fast the aircraft climbs. If not, the nose goes where the numbers of the aircraft say, and
    /// nothing is learned or corrected.
    pub(super) knows_climb: bool,
}

/// What one call asked for, and how the air came at the aircraft then. The next call compares it with what came of it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Asked {
    /// For climbing and for getting faster together, in m/s.
    power: f64,
    /// In m/s.
    climb: f64,
    air: Airflow,
}

/// The power that the motor has for climbing and for getting faster, in m/s.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct MotorPower {
    /// With the throttle closed. It is below zero, because of the drag.
    least: f64,
    /// With the most thrust that it gives.
    most: f64,
    /// In N.
    drag: f64,
    /// In N for each m/s.
    thrust_per_power: f64,
}

/// What the energy control knows about the aircraft, and how quickly it should work.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct EnergyNumbers {
    /// In N.
    weight: f64,
    /// In s.
    height_time: f64,
    /// In s.
    airspeed_time: f64,
    climb_gain: f64,
    /// The dynamic pressure at the least airspeed that is flown, in Pa.
    least_pressure: f64,
    /// The thrust with full throttle at sea level, in N.
    static_thrust: f64,
    /// The drag in level flight in N, with that of the propeller, for each dynamic pressure in Pa.
    drag: Line,
    /// The angle of attack in rad, for each load over dynamic pressure in 1/Pa.
    angle_of_attack: Line,
}

impl EnergyNumbers {
    pub(super) fn new(properties: &FixedWingProperties, response: &FixedWingResponse) -> Self {
        let static_thrust = properties.static_thrust.value;
        // In level flight, the thrust is just as large as the drag.
        let drag = |flight: &LevelFlight| {
            [
                sea_level_pressure(flight.airspeed),
                static_thrust * flight.throttle * flight.throttle,
            ]
        };
        // In level flight, the nose is above the path by the angle of attack, and the wing carries the weight once.
        let angle_of_attack = |flight: &LevelFlight| [1.0 / sea_level_pressure(flight.airspeed), flight.pitch.value];
        let (cruise, fast) = (&properties.cruise, &properties.fast);
        Self {
            weight: properties.mass.value * GRAVITY,
            height_time: response.height_time.value,
            airspeed_time: response.airspeed_time.value,
            climb_gain: response.climb_gain,
            least_pressure: LEAST_AIRSPEED * LEAST_AIRSPEED * sea_level_pressure(properties.stall_speed),
            static_thrust,
            drag: Line::through(drag(cruise), drag(fast)),
            angle_of_attack: Line::through(angle_of_attack(cruise), angle_of_attack(fast)),
        }
    }

    /// The pitch in rad and the throttle of level flight at sea level with this `dynamic_pressure` in Pa.
    pub(super) fn level_flight(&self, dynamic_pressure: f64) -> (f64, f64) {
        let throttle = libm::sqrt(self.drag.at(dynamic_pressure) / self.static_thrust);
        (self.angle_of_attack.at(1.0 / dynamic_pressure), throttle.min(1.0))
    }

    /// The least airspeed that is flown in air of this `density`, in m/s and kg/m^3.
    pub(super) fn least_airspeed(&self, density: f64) -> f64 {
        airspeed_at(self.least_pressure, density)
    }

    /// The highest airspeed at which the motor can still hold the height, in the same units.
    pub(super) fn highest_airspeed(&self, density: f64) -> f64 {
        let spare = THRUST_TO_COUNT_ON * self.full_thrust(density) - self.drag.at_zero;
        if spare <= 0.0 {
            return 0.0;
        }
        // The drag grows with the airspeed. Properties in which it doesn't have no highest airspeed.
        let dynamic_pressure = spare / self.drag.slope.max(0.0);
        airspeed_at(dynamic_pressure, density)
    }

    /// The dynamic pressure in the fastest flight that the control could get into in air of this `density`, in Pa: down
    /// the steepest path that it asks for, with full throttle. There, the drag is the thrust and the pull of the weight
    /// together.
    pub(super) fn pressure_in_the_fastest_dive(&self, density: f64) -> f64 {
        // Properties in which the drag doesn't grow with the airspeed have no fastest dive.
        if self.drag.slope <= 0.0 {
            return f64::INFINITY;
        }
        let pull = self.full_thrust(density) + STEEPEST * self.weight;
        (pull - self.drag.at_zero) / self.drag.slope
    }

    /// The fastest steady climb at this `airspeed`, in the same units. It is below zero if the motor can't hold the
    /// height.
    pub(super) fn highest_climb_rate(&self, airspeed: f64, density: f64) -> f64 {
        let spare = THRUST_TO_COUNT_ON * self.full_thrust(density) - self.drag_at(airspeed, density);
        airspeed * (spare / self.weight).min(STEEPEST)
    }

    /// The fastest steady descent at this `airspeed`, in the same units and more than zero.
    pub(super) fn highest_descent_rate(&self, airspeed: f64, density: f64) -> f64 {
        let brake = DRAG_TO_COUNT_ON * self.drag_at(airspeed, density);
        airspeed * (brake / self.weight).min(STEEPEST)
    }

    /// The thrust in N that holds this `airspeed` in a steady descent at `sink_rate`, both in m/s.
    pub(super) fn thrust_to_sink(&self, sink_rate: f64, airspeed: f64, density: f64) -> f64 {
        let thrust = self.drag_at(airspeed, density) - self.weight * sink_rate / airspeed;
        thrust.max(0.0).min(self.full_thrust(density))
    }

    /// The drag in level flight at this `airspeed`, in N.
    fn drag_at(&self, airspeed: f64, density: f64) -> f64 {
        self.drag.at(pressure_at(airspeed, density))
    }

    /// Step 1: how much more thrust the power of the last call would have taken, in N.
    ///
    /// Without a reading of the airspeed, nobody knows how much power went into it, so this is zero.
    fn thrust_that_is_missing(self, asked: Option<Asked>, present_climb: f64, air: Airflow, elapsed: f64) -> f64 {
        let Some(asked) = asked.filter(|asked| asked.air.is_measured && air.is_measured) else {
            return 0.0;
        };
        let into_airspeed = power_between(asked.air.airspeed, air.airspeed, elapsed);
        let missing_power = asked.power - present_climb - into_airspeed;
        missing_power * self.weight / air.airspeed
    }

    /// Step 2: the climb rate that brings the aircraft to its height, in m/s.
    fn climb_for_height(self, goal: Goal) -> f64 {
        goal.climb_rate + goal.height_to_go / self.height_time
    }

    /// Step 2: the power that brings the airspeed to that of `goal`, or to the least one if that is higher.
    ///
    /// Without a reading there is no error to make up, so this is zero.
    fn power_for_airspeed(self, goal: Goal, air: Airflow) -> f64 {
        if !air.is_measured {
            return 0.0;
        }
        let wanted = goal.airspeed.max(self.least_airspeed(air.density));
        power_between(air.airspeed, wanted, self.airspeed_time)
    }

    /// Step 3: what the motor has.
    fn power_of_motor(self, goal: Goal, air: Airflow, learned_drag: f64) -> MotorPower {
        let drag = self.drag.at(air.dynamic_pressure) + learned_drag;
        let thrust_per_power = self.weight / air.airspeed;
        let [least, most] = [0.0, goal.most_thrust].map(|thrust| (thrust - drag) / thrust_per_power);
        MotorPower {
            least,
            most,
            drag,
            thrust_per_power,
        }
    }

    /// Step 3: the climb rate closest to the `wanted` one that the motor can give next to the power `for_airspeed`.
    ///
    /// If the motor has too little power even to hold the height, the airspeed stays below the wanted one: the aircraft
    /// sinks for the least airspeed only. In the same way, it doesn't climb to get slower. A glide with the motor off
    /// always sinks as fast as the wanted airspeed takes.
    ///
    /// This counts on a motor that works. If it is dead, its `most` is far too high, so the aircraft doesn't sink in
    /// time and gets slower than the least airspeed.
    fn share_for_climb(self, wanted: f64, for_airspeed: f64, motor: MotorPower, air: Airflow) -> f64 {
        let MotorPower { least, most, .. } = motor;
        let for_least_airspeed = power_between(air.airspeed, self.least_airspeed(air.density), self.airspeed_time);
        let left_at_wanted_airspeed = most - for_airspeed;
        let left_at_least_airspeed = most - for_least_airspeed;
        let glides = most <= least;
        let highest = if glides {
            left_at_wanted_airspeed
        } else {
            left_at_wanted_airspeed.max(left_at_least_airspeed.min(0.0))
        };
        let lowest = (least - for_airspeed).min(0.0);
        wanted.max(lowest).min(highest)
    }

    /// Step 4: the climb rate for which the nose is raised, in m/s.
    fn climb_to_ask_for(self, goal: Goal, climb: f64, missing_climb: f64, flare: f64, air: Airflow) -> f64 {
        if goal.is_flaring {
            return goal.climb_rate + flare;
        }
        // Without a reading, nobody would notice that the nose is too high for the motor.
        let gain = if air.is_measured { self.climb_gain } else { 0.0 };
        climb + gain * missing_climb
    }

    /// Step 4: how far the nose is above the path, in rad. That is the angle of attack. In a bank, only a part of that
    /// angle is upward.
    fn nose_above_path(self, goal: Goal, air: Airflow) -> f64 {
        let load = 1.0 / libm::cos(goal.bank);
        self.angle_of_attack.at(load / air.dynamic_pressure) * libm::cos(goal.bank)
    }

    /// Step 4: the throttle that comes closest to this `thrust`, in N.
    pub(super) fn throttle(&self, thrust: f64, air: Airflow) -> Result<f64, ControlError> {
        if !thrust.is_finite() {
            return Err(ControlError::NonFinite);
        }
        let full = self.full_thrust(air.density);
        let given = thrust.max(0.0).min(full);
        Ok(libm::sqrt(given / full))
    }

    /// The thrust with full throttle in air of this `density`, in N.
    pub(super) fn full_thrust(&self, density: f64) -> f64 {
        self.static_thrust * density / SEA_LEVEL_DENSITY
    }
}

/// What comes of a flare says nothing about the numbers of the aircraft, so it teaches nothing.
fn unless_it_flares(goal: Goal, asked: Option<Asked>) -> Option<Asked> {
    asked.filter(|_| !goal.is_flaring)
}

/// The climb rate that the navigation shows or, if that isn't to be believed, the one that was asked for.
fn climb_to_go_by(goal: Goal, asked: Option<Asked>, believed: f64) -> f64 {
    if goal.knows_climb {
        believed
    } else {
        asked.map_or(goal.climb_rate, |asked| asked.climb)
    }
}

fn climb_that_is_missing(asked: Option<Asked>, present_climb: f64) -> f64 {
    asked.map_or(0.0, |asked| asked.climb - present_climb)
}

/// The angle in rad that takes this much more climb, if it is small.
fn slope(climb: f64, air: Airflow) -> f64 {
    climb / air.airspeed
}

/// Without a reading, nobody knows how much power the airspeed takes. The sensor may have been wrong for long before
/// anybody noticed, so what it taught doesn't count any more.
const fn while_measured(air: Airflow, missing_thrust: f64) -> EnabledInput<ControlInput<f64, f64>> {
    EnabledInput {
        enabled: air.is_measured,
        input: ControlInput {
            setpoint: missing_thrust,
            measurement: 0.0,
        },
    }
}

/// What was learned from a climb rate that was wrong is wrong, too. So it doesn't count any more either.
const fn while_the_climb_is_known(goal: Goal, missing_slope: f64) -> EnabledInput<ControlInput<f64, f64>> {
    EnabledInput {
        enabled: goal.knows_climb,
        input: ControlInput {
            setpoint: missing_slope,
            measurement: 0.0,
        },
    }
}

const fn while_it_flares(goal: Goal, present_climb: f64) -> EnabledInput<ControlInput<f64, f64>> {
    EnabledInput {
        enabled: goal.is_flaring && goal.knows_climb,
        input: ControlInput {
            setpoint: goal.climb_rate,
            measurement: present_climb,
        },
    }
}

/// While the nose still comes down from a climb, the climb that is left takes its power too.
const fn power_to_ask_for(climb: f64, present_climb: f64, for_airspeed: f64, motor: MotorPower) -> f64 {
    (climb.max(present_climb) + for_airspeed)
        .max(motor.least)
        .min(motor.most)
}

fn what_was_asked(goal: Goal, power: f64, climb: f64, air: Airflow) -> Option<Asked> {
    unless_it_flares(goal, Some(Asked { power, climb, air }))
}

/// The pitch in rad with which the aircraft climbs at `climb` in m/s.
fn nose_for(climb: f64, above_path: f64, learned_pitch: f64, air: Airflow) -> f64 {
    path_angle(climb, air) + above_path + learned_pitch
}

const fn thrust_for(goal: Goal, power: f64, motor: MotorPower) -> f64 {
    if goal.is_flaring {
        0.0
    } else {
        motor.drag + motor.thrust_per_power * power
    }
}

/// How far the path points up in rad, in a climb at this rate in m/s.
fn path_angle(climb: f64, air: Airflow) -> f64 {
    libm::asin((climb / air.airspeed).clamp(-STEEPEST, STEEPEST))
}

/// The power over the weight that takes the airspeed `from` one `to` another, both in m/s, in `duration` seconds.
fn power_between(from: f64, to: f64, duration: f64) -> f64 {
    (to * to - from * from) / (2.0 * GRAVITY * duration)
}
