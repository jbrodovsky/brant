//! A viewer can ask an autopilot for its control loops, for how they are wired and for what is on their wires.

#[cfg(test)]
mod tests {
    use brant_flight::brant_blocks::Diagram;
    use brant_flight::regulate::Controller;
    use brant_flight::regulate::geometric::{AttitudeReference, AttitudeState};
    use brant_flight::strapdown::nalgebra::{UnitQuaternion, Vector3};
    use brant_flight::strapdown::uom::si::f64::{AngularVelocity, Length, Time, Velocity};
    use brant_flight::strapdown::uom::si::{angular_velocity, length, time, velocity};
    use brant_flight::strapdown::{Micros, Rot, Vec3};
    use brant_flight::{
        AttitudeLaw, ControlLoop, FixedWing, FixedWingPilot, FlightState, Leg, MotionLaw, Multirotor, MultirotorPilot,
        PathFollower, PathPoint, Vehicle, aerosonde, otter, x500,
    };

    /// The loops that `look` shows, and the diagram of each.
    fn seen(look: impl FnOnce(&mut dyn FnMut(ControlLoop<'_>))) -> Vec<(&'static str, Option<&'static str>)> {
        let mut found = Vec::new();
        look(&mut |shown| found.push((shown.name, shown.diagram.map(|diagram| diagram.drawing().name))));
        found
    }

    fn signals_of(diagram: &dyn Diagram) -> Vec<(&'static str, String)> {
        let mut found = Vec::new();
        diagram.each_signal(&mut |name, value| found.push((name, format!("{value:?}"))));
        found
    }

    #[test]
    fn a_multirotor_shows_the_loop_in_its_loop() {
        let expected = [
            ("position", Some("PositionLoop")),
            ("position.against_wind", Some("AgainstWind")),
        ];
        let control = Multirotor::new(&x500::properties(), &x500::response()).unwrap();
        assert_eq!(seen(|see| control.each_loop(see)), expected);
        let pilot = MultirotorPilot::new(control, x500::manoeuvres()).unwrap();
        assert_eq!(seen(|see| pilot.each_loop(see)), expected);
    }

    #[test]
    fn a_fixed_wing_shows_its_energy_loop() {
        let expected = [("motion", Some("MotionLoop")), ("motion.energy", Some("EnergyLoop"))];
        let aircraft = FixedWing::new(&aerosonde::properties(), &aerosonde::response()).unwrap();
        assert_eq!(seen(|see| aircraft.each_loop(see)), expected);
        let pilot = FixedWingPilot::new(aircraft, aerosonde::procedures()).unwrap();
        assert_eq!(seen(|see| pilot.each_loop(see)), expected);
    }

    #[test]
    fn a_law_says_whether_it_is_a_diagram() {
        let pid = x500::pid().unwrap();
        assert_eq!(
            seen(|see| AttitudeLaw::each_loop(&pid, see)),
            [("attitude", Some("AttitudeLoops"))]
        );
        // The autopilot asks through the other trait.
        assert_eq!(
            seen(|see| MotionLaw::each_loop(&pid, see)),
            [("attitude", Some("AttitudeLoops"))]
        );
        let geometric = x500::geometric().unwrap();
        assert_eq!(seen(|see| MotionLaw::each_loop(&geometric, see)), [("attitude", None)]);
        let steering = otter::steering().unwrap();
        assert_eq!(
            seen(|see| steering.each_loop(see)),
            [("steering", Some("SteeringLoops"))]
        );
    }

    #[test]
    fn an_attitude_loop_shows_the_torque_that_it_asked_for() {
        let mut law = x500::pid().unwrap();
        let level = AttitudeReference::constant(UnitQuaternion::identity());
        let tilted = AttitudeState {
            attitude: UnitQuaternion::from_euler_angles(0.1, 0.0, 0.0),
            angular_velocity: Vector3::zeros(),
        };
        let torque = law.update(&level, &tilted, 0.004).unwrap();
        AttitudeLaw::each_loop(&law, &mut |shown| {
            let signals = signals_of(shown.diagram.unwrap());
            if cfg!(feature = "signals") {
                assert!(signals.contains(&("roll", format!("{:?}", torque.x))), "{signals:?}");
            } else {
                assert_eq!(signals, []);
            }
        });
    }

    #[test]
    fn a_path_follower_shows_every_signal_of_its_diagram() {
        let meters = Length::new::<length::meter>;
        let north = |north| PathPoint {
            north: meters(north),
            east: meters(0.0),
            height: meters(100.0),
        };
        let laws = x500::path_laws(Velocity::new::<velocity::meter_per_second>(5.0)).unwrap();
        let mut follower = PathFollower::new(laws.line_of_sight);
        assert_eq!(signals_of(&follower), []);
        let leg = Leg::Line {
            from: north(0.0),
            to: north(1000.0),
        };
        let speed = Velocity::new::<velocity::meter_per_second>(5.0);
        let turn = AngularVelocity::new::<angular_velocity::radian_per_second>(1.0);
        follower.start(leg, speed, turn).unwrap();
        let now = FlightState {
            time: Micros(0),
            position: Vec3::north_east_down::<length::meter>(400.0, 20.0, -100.0),
            velocity: Vec3::north_east_down::<velocity::meter_per_second>(5.0, 0.0, 0.0),
            attitude: Rot::level_north(),
            rate: Vec3::zeros(),
            height: meters(100.0),
            dynamic_pressure: None,
        };
        let setpoint = follower.update(&now, Time::new::<time::second>(0.02)).unwrap();
        let signals = signals_of(&follower);
        if !cfg!(feature = "signals") {
            assert_eq!(signals, []);
            return;
        }
        let names: Vec<_> = signals.iter().map(|(name, _)| *name).collect();
        // The wires that start at a node, but for the `parameter` and the `output`.
        let nodes = follower.drawing().nodes.iter();
        let drawn: Vec<_> = nodes
            .map(|node| node.name)
            .filter(|name| !["current", "setpoint"].contains(name))
            .collect();
        assert_eq!(names, drawn);
        assert!(signals.contains(&("along", format!("{setpoint:?}"))));
        follower.stop();
        assert_eq!(signals_of(&follower), []);
    }
}
