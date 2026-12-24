use brant_flight::strapdown::uom::si::f64::{AngularVelocity, Force, Length, Time, Torque, Velocity};
use brant_flight::strapdown::uom::si::{angular_velocity, force, length, torque};
use brant_flight::{Allocated, ControlFault, FlightState, HeadingSpeed, Vehicle, YawThrust};

#[derive(Clone)]
pub(crate) struct Boat {
    /// From the middle to each propeller.
    pub(crate) arm: Length,
    /// What each propeller can give, forward and backward.
    pub(crate) max_push: Force,
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct Propellers {
    pub(crate) left: Force,
    pub(crate) right: Force,
}

impl Vehicle for Boat {
    type Command = HeadingSpeed;
    type Motion = HeadingSpeed;
    type Actuators = Propellers;

    fn motion(
        &mut self,
        command: &HeadingSpeed,
        _now: &FlightState,
        _elapsed: Time,
    ) -> Result<HeadingSpeed, ControlFault> {
        Ok(*command)
    }

    fn allocate(
        &mut self,
        demand: &YawThrust,
        _now: &FlightState,
    ) -> Result<Allocated<Propellers, YawThrust>, ControlFault> {
        // More push on the left turns it to the right.
        let difference: Force = demand.torque / self.arm;
        let within_limits = |push: Force| push.max(-self.max_push).min(self.max_push);
        let left = within_limits((demand.thrust + difference) / 2.0);
        let right = within_limits((demand.thrust - difference) / 2.0);
        // A rest that comes only from rounding is none.
        let missing = |rest: Force| {
            let is_none = rest.abs() < Force::new::<force::newton>(1e-6);
            if is_none { Force::default() } else { rest }
        };
        let torque_of = |difference: Force| {
            let arm = self.arm.get::<length::meter>();
            Torque::new::<torque::newton_meter>(difference.get::<force::newton>() * arm)
        };
        Ok(Allocated {
            actuators: Propellers { left, right },
            missing: YawThrust {
                torque: torque_of(missing(difference - (left - right))),
                thrust: missing(demand.thrust - (left + right)),
            },
        })
    }

    fn max_course_rate(&self, _speed: Velocity, _height: Length) -> Result<AngularVelocity, ControlFault> {
        Ok(AngularVelocity::new::<angular_velocity::degree_per_second>(15.0))
    }
}
