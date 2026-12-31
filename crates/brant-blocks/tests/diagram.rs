//! What `diagram!` makes does the same as code written by hand.
#![cfg(feature = "regulate")]

#[cfg(test)]
mod tests {
    use brant_blocks::control::{Inhibited, InhibitedInput, Simulated};
    use brant_blocks::elements::{Delay, Integrator, Limit};
    use brant_blocks::regulate::limits::Saturation;
    use brant_blocks::regulate::loops::Inhibit;
    use brant_blocks::regulate::pid::{Gains, Pid};
    use brant_blocks::regulate::plants::DcMotor;
    use brant_blocks::regulate::{ControlError, Controller, OutputLimits};
    use brant_blocks::{Atomic, Block, BlockError, Rate, StateBlock, diagram};

    const STEP: f64 = 0.001;

    /// Which way `voltage` is beyond what the supply gives.
    fn saturation(wanted: f64, given: f64) -> Saturation {
        Saturation::from_commands(wanted, given)
    }

    diagram! {
        /// The speed of a motor, with a slow loop for the speed and a fast one for the voltage.
        #[derive(Debug, Clone, PartialEq)]
        struct SpeedControl {
            rate outer = every 5;

            input wanted: f64;
            input speed: f64;
            output voltage: f64;
            output at_limit: Saturation;

            block speed_loop: Inhibited<Pid<f64>> @ outer;
            block supply: Limit<f64>;
            function limited: saturation(wanted: f64, given: f64) -> Saturation;
            state last_limited: Delay<Saturation>;

            wire wanted -> sample -> speed_loop.setpoint;
            wire speed -> sample -> speed_loop.measurement;
            wire last_limited -> sample -> speed_loop.saturation;
            wire speed_loop -> hold -> supply -> voltage;
            wire speed_loop -> hold -> limited.wanted;
            wire supply -> limited.given;
            wire limited -> last_limited;
            wire limited -> at_limit;
        }
    }

    diagram! {
        /// The controller above with the motor. It nests one diagram in another.
        #[derive(Debug, Clone)]
        struct ClosedLoop {
            input wanted: f64;
            output speed: f64;
            block controller: SpeedControl;
            state motor: Simulated<DcMotor<f64>, [f64; 2]>;
            wire wanted -> controller.wanted;
            wire motor -> controller.speed;
            wire controller.voltage -> motor;
            wire motor -> speed;
        }
    }

    fn pid() -> Pid<f64> {
        Pid::new(
            Gains::parallel(0.5, 2.0, 0.0).unwrap(),
            OutputLimits::symmetric(50.0).unwrap(),
        )
    }

    fn motor() -> Simulated<DcMotor<f64>, [f64; 2]> {
        Simulated::new(DcMotor::new(0.01, 0.1, 0.05, 1.0, 0.5).unwrap(), [0.0; 2])
    }

    fn closed_loop() -> ClosedLoop {
        ClosedLoop::new(ClosedLoopBlocks {
            controller: SpeedControl::new(SpeedControlBlocks {
                speed_loop: Inhibited(pid()),
                supply: Limit::new(-12.0, 12.0).unwrap(),
                last_limited: Delay::new(Saturation::Unsaturated),
            }),
            motor: motor(),
        })
    }

    /// The same loop without the macro.
    struct ByHand {
        speed_loop: Inhibited<Pid<f64>>,
        motor: Simulated<DcMotor<f64>, [f64; 2]>,
        last_limited: Saturation,
        command: f64,
        since: u32,
        elapsed: f64,
    }

    impl ByHand {
        fn step(&mut self, wanted: f64) -> Result<f64, ControlError> {
            let speed = self.motor.output();
            self.elapsed += STEP;
            if self.since == 0 {
                let input = InhibitedInput {
                    setpoint: wanted,
                    measurement: speed,
                    saturation: self.last_limited,
                };
                self.command = self.speed_loop.step(input, self.elapsed)?;
                self.elapsed = 0.0;
            }
            self.since = if self.since == 4 {
                0
            } else {
                self.since.saturating_add(1)
            };
            let voltage = self.command.clamp(-12.0, 12.0);
            self.last_limited = saturation(self.command, voltage);
            self.motor.update(voltage, STEP).unwrap();
            Ok(speed)
        }
    }

    #[test]
    fn it_gives_the_same_bits_as_code_written_by_hand() {
        let mut diagram = closed_loop();
        let mut by_hand = ByHand {
            speed_loop: Inhibited(pid()),
            motor: motor(),
            last_limited: Saturation::Unsaturated,
            command: 0.0,
            since: 0,
            // The first call gets the length of a whole period.
            elapsed: 5.0 * STEP - STEP,
        };
        let mut limited = 0;
        for step in 0..20_000 {
            let wanted = if step < 10_000 { 3.0 } else { -40.0 };
            let (speed, signals) = diagram.step_with_signals(wanted, STEP).unwrap();
            assert_eq!(
                speed.to_bits(),
                by_hand.step(wanted).unwrap().to_bits(),
                "in step {step}"
            );
            limited += u32::from(signals.controller.at_limit != Saturation::Unsaturated);
        }
        // The run has been to both sides of the limit.
        assert!((1_000..19_000).contains(&limited), "{limited} steps at the limit");
    }

    #[test]
    fn a_reset_goes_back_to_the_start() {
        let mut diagram = closed_loop();
        let first: Vec<_> = (0..23).map(|_| diagram.step(3.0, STEP).unwrap().to_bits()).collect();
        diagram.reset();
        let second: Vec<_> = (0..23).map(|_| diagram.step(3.0, STEP).unwrap().to_bits()).collect();
        assert_eq!(first, second);
    }

    #[test]
    fn an_error_names_the_block() {
        let mut diagram = closed_loop();
        let error = diagram.step(f64::NAN, STEP).unwrap_err();
        assert_eq!(
            error,
            ClosedLoopError::Controller(SpeedControlError::SpeedLoop(ControlError::NonFinite))
        );
        assert_eq!(
            error.to_string(),
            format!("block `controller`: block `speed_loop`: {}", ControlError::NonFinite)
        );
        assert!(std::error::Error::source(&error).is_some());
        for time_step in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            assert_eq!(diagram.step(1.0, time_step), Err(ClosedLoopError::TimeStep));
        }
    }

    #[test]
    fn the_step_after_an_error_is_the_one_that_failed() {
        let controller = closed_loop().blocks().controller.clone();
        let mut failing = Atomic(controller.clone());
        let bad = SpeedControlInput {
            wanted: f64::NAN,
            speed: 0.0,
        };
        assert!(failing.step(bad, STEP).is_err());
        assert_eq!(failing.0, controller);
    }

    #[test]
    fn the_blocks_can_be_tuned_between_steps() {
        let mut diagram = closed_loop();
        diagram.step(3.0, STEP).unwrap();
        let gains = Gains::parallel(0.0, 0.0, 0.0).unwrap();
        diagram
            .blocks_mut()
            .controller
            .blocks_mut()
            .speed_loop
            .0
            .set_gains(gains);
        assert_eq!(diagram.blocks().controller.blocks().speed_loop.0.gains(), gains);
    }

    diagram! {
        /// A state block, a function and a block at a slower rate.
        struct Slow {
            rate third = every 3;
            input u: f64;
            output delayed: f64;
            output tripled: f64;
            output total: f64;
            constant three: f64 = 3.0;
            state delay: Delay<f64> @ third;
            function triple: product(left: f64, right: f64) -> f64 @ third;
            state integral: Integrator @ third;
            wire u -> sample -> delay -> hold -> delayed;
            wire u -> sample -> triple.left;
            wire three -> triple.right;
            wire triple -> hold -> tripled;
            wire triple -> integral -> hold -> total;
        }
    }

    fn product(left: f64, right: f64) -> f64 {
        left * right
    }

    #[test]
    fn all_kinds_of_nodes_hold_their_output_at_a_slower_rate() {
        let mut diagram = Slow::new(SlowBlocks {
            delay: Delay::new(-1.0),
            integral: Integrator::new(0.0),
        });
        let outputs: Vec<_> = (1..=9_u32).map(|u| diagram.step(f64::from(u), 1.0).unwrap()).collect();
        let column = |of: fn(&SlowOutput) -> f64| outputs.iter().map(of).collect::<Vec<_>>();
        // A delay by one step of its own rate, which is three of the diagram.
        assert_eq!(
            column(|output| output.delayed),
            [-1.0, -1.0, -1.0, 1.0, 1.0, 1.0, 4.0, 4.0, 4.0]
        );
        assert_eq!(
            column(|output| output.tripled),
            [3.0, 3.0, 3.0, 12.0, 12.0, 12.0, 21.0, 21.0, 21.0]
        );
        // Each step of the integral is 3 s long: 3 * 3 and then 12 * 3 more.
        assert_eq!(
            column(|output| output.total),
            [0.0, 0.0, 0.0, 9.0, 9.0, 9.0, 45.0, 45.0, 45.0]
        );
    }

    #[test]
    fn a_diagram_is_no_larger_than_its_parts() {
        // The rate, and the last output of the only slow block.
        let parts = size_of::<SpeedControlBlocks>() + size_of::<Rate>() + size_of::<Option<f64>>();
        let signals = size_of::<Option<SpeedControlSignals>>();
        let parts = parts + if cfg!(feature = "signals") { signals } else { 0 };
        assert!(size_of::<SpeedControl>() <= parts);
    }

    diagram! {
        /// The speed of anything with any controller. `C` need not be `Copy`, and no block has the `S`.
        #[derive(Debug, Clone, PartialEq)]
        struct AnyControl<C: Controller<Scalar = f64, Setpoint = f64, Measurement = f64, Output = f64> + Inhibit, S>
        where
            S: Copy + core::fmt::Debug + Into<f64>,
        {
            rate slow = every 2;
            input wanted: S;
            input speed: S;
            output force: f64;
            output seen: S;
            function setpoint: S::into(wanted: S) -> f64;
            function measurement: S::into(speed: S) -> f64;
            constant free: Saturation = Saturation::Unsaturated;
            block controller: Inhibited<C> @ slow;
            wire wanted -> setpoint -> sample -> controller.setpoint;
            wire speed -> measurement -> sample -> controller.measurement;
            wire free -> controller.saturation;
            wire controller -> hold -> force;
            wire speed -> seen;
        }
    }

    diagram! {
        /// Hands any parameters on to a diagram inside.
        struct Outer<C: Controller<Scalar = f64, Setpoint = f64, Measurement = f64, Output = f64> + Inhibit> {
            input wanted: f32;
            output force: f64;
            constant still: f32 = 0.0;
            block inner: AnyControl<C, f32>;
            wire wanted -> inner.wanted;
            wire still -> inner.speed;
            wire inner.force -> force;
        }
    }

    diagram! {
        /// Any number of signals through any block.
        struct Channels<B, const N: usize>
        where
            B: Block<Input = [f64; N], Output = [f64; N]>,
        {
            input values: [f64; N];
            output changed: [f64; N];
            block change: B;
            wire values -> change -> changed;
        }
    }

    /// A type with a diagram in it. The bound of the diagram stands after `where`, so this needs none.
    struct Holder<B, const N: usize>(Channels<B, N>);

    /// A controller that can't be copied or compared.
    struct Heap(Vec<f64>);

    impl Controller for Heap {
        type Scalar = f64;
        type Setpoint = f64;
        type Measurement = f64;
        type Output = f64;

        fn update(&mut self, setpoint: &f64, measurement: &f64, _time_step: f64) -> Result<f64, ControlError> {
            if !setpoint.is_finite() {
                return Err(ControlError::NonFinite);
            }
            self.0.push(setpoint - measurement);
            Ok(self.0.iter().sum())
        }

        fn reset(&mut self) {
            self.0.clear();
        }
    }

    impl Inhibit for Heap {
        fn inhibit(&mut self, _saturation: Saturation) {}
    }

    #[test]
    fn a_diagram_takes_any_controller() {
        let mut heap = Outer::new(OuterBlocks {
            inner: AnyControl::new(AnyControlBlocks {
                controller: Inhibited(Heap(Vec::new())),
            }),
        });
        let forces = [1.0, 5.0, 2.0].map(|wanted| heap.step(wanted, 0.1).unwrap());
        assert_eq!(forces, [1.0, 1.0, 3.0]);

        let mut pid_control = AnyControl::<Pid<f64>, f32>::new(AnyControlBlocks {
            controller: Inhibited(pid()),
        });
        let input = AnyControlInput {
            wanted: 4.0,
            speed: 1.0,
        };
        let (output, signals) = pid_control.step_with_signals(input, 0.1).unwrap();
        assert_eq!(output.force.to_bits(), pid().update(&4.0, &1.0, 0.2).unwrap().to_bits());
        assert_eq!(signals.setpoint, 4.0);
        assert!(format!("{signals:?}").starts_with("AnyControlSignals { wanted: 4.0, speed: 1.0, setpoint: 4.0"));
    }

    #[test]
    fn the_error_of_a_diagram_with_any_controller_is_like_any_other() {
        let mut heap = Outer::new(OuterBlocks {
            inner: AnyControl::new(AnyControlBlocks {
                controller: Inhibited(Heap(Vec::new())),
            }),
        });
        let error = heap.step(f32::NAN, 0.1).unwrap_err();
        assert_eq!(
            error,
            OuterError::Inner(AnyControlError::Controller(ControlError::NonFinite))
        );
        assert_ne!(error, OuterError::TimeStep);
        assert_eq!(format!("{error:?}"), "Inner(Controller(NonFinite))");
        assert_eq!(
            error.to_string(),
            "block `inner`: block `controller`: non-finite value encountered"
        );
        assert!(std::error::Error::source(&error).is_some());
        assert_eq!(heap.step(1.0, 0.0), Err(OuterError::TimeStep));
    }

    #[test]
    fn a_parameter_can_be_a_block_or_a_number() {
        struct Backwards;
        impl Block for Backwards {
            type Input = [f64; 3];
            type Output = [f64; 3];
            type Error = core::convert::Infallible;

            fn step(&mut self, [a, b, c]: [f64; 3], _time_step: f64) -> Result<[f64; 3], Self::Error> {
                Ok([c, b, a])
            }

            fn reset(&mut self) {}
        }
        let mut holder = Holder(Channels::new(ChannelsBlocks { change: Backwards }));
        assert_eq!(holder.0.step([1.0, 2.0, 3.0], 0.1), Ok([3.0, 2.0, 1.0]));
    }

    /// Something that a block can be told to do with a `V`.
    trait Law<V>: Block {}

    /// What goes into a block with several ports, one of any type.
    #[derive(Debug, Clone, Copy, PartialEq)]
    struct Ports<S> {
        left: S,
        right: f64,
    }

    /// The type of a block without a state.
    #[derive(Debug, Clone, Copy, PartialEq)]
    struct Left<S>(core::marker::PhantomData<S>);

    impl<S: Copy + core::fmt::Debug> Block for Left<S> {
        type Input = Ports<S>;
        type Output = S;
        type Error = BlockError;

        fn step(&mut self, input: Ports<S>, _time_step: f64) -> Result<S, BlockError> {
            if input.right.is_finite() {
                Ok(input.left)
            } else {
                Err(BlockError::NonFinite)
            }
        }

        fn reset(&mut self) {}
    }

    impl<S: Copy + core::fmt::Debug> Law<u8> for Left<S> {}

    diagram! {
        /// `V` is only in a bound, and `S` only in a bound and in the ports.
        #[derive(Debug, Clone, PartialEq)]
        struct Follow<A, S, V>
        where
            A: Law<V> + Block<Input = Ports<S>, Output = S>,
            S: Copy + core::fmt::Debug,
        {
            input left: S;
            input right: f64;
            output chosen: S;
            block law: A;
            wire left -> law.left;
            wire right -> law.right;
            wire law -> chosen;
        }
    }

    diagram! {
        /// The same with the bound of the block between the angle brackets.
        struct Bracketed<A: Law<V, Input = f64, Output = f64>, V> {
            input u: f64;
            output y: f64;
            block law: A;
            wire u -> law -> y;
        }
    }

    diagram! {
        /// `U` is only in a bound of what the ports carry, and one bound is on a type that is none of the parameters.
        struct Convert<S, U>
        where
            S: Copy + core::fmt::Debug + Into<U>,
            U: Copy + core::fmt::Debug,
            f64: From<U>,
        {
            input first: S;
            input second: S;
            output one: f64;
            output other: S;
            function inner: S::into(value: S) -> U;
            function converted: f64::from(value: U) -> f64;
            wire first -> inner -> converted -> one;
            wire second -> other;
        }
    }

    diagram! {
        /// Parameters with the names of what is in a block.
        struct Named<Output, Error, Input>
        where
            Output: Block<Input = Input, Output = Input>,
            Input: Copy + core::fmt::Debug + PartialEq<Error>,
        {
            input u: Input;
            output y: Input;
            block inner: Output;
            wire u -> inner -> y;
        }
    }

    /// Gives back what it gets.
    struct Same;

    impl Block for Same {
        type Input = f64;
        type Output = f64;
        type Error = core::convert::Infallible;

        fn step(&mut self, input: f64, _time_step: f64) -> Result<f64, Self::Error> {
            Ok(input)
        }

        fn reset(&mut self) {}
    }

    impl Law<u8> for Same {}

    #[test]
    fn a_type_parameter_can_be_in_a_bound_alone() {
        let mut follow = Follow::<_, _, u8>::new(FollowBlocks {
            law: Left(core::marker::PhantomData),
        });
        let input = |right| FollowInput { left: 'a', right };
        let (chosen, signals) = follow.step_with_signals(input(1.0), 0.1).unwrap();
        assert_eq!((chosen, signals.law), ('a', 'a'));
        assert_eq!(
            format!("{signals:?}"),
            "FollowSignals { left: 'a', right: 1.0, law: 'a' }"
        );
        // A `match` needs no arm but those of the diagram.
        let reason = match follow.step(input(f64::NAN), 0.1).unwrap_err() {
            FollowError::TimeStep => None,
            FollowError::Law(error) => Some(error),
        };
        assert_eq!(reason, Some(BlockError::NonFinite));

        let mut bracketed = Bracketed::<_, u8>::new(BracketedBlocks { law: Same });
        assert_eq!(bracketed.step(2.0, 0.1), Ok(2.0));
    }

    #[test]
    fn a_type_parameter_can_be_in_the_ports_alone() {
        let mut convert = Convert::<u8, u16>::new(ConvertBlocks {});
        let output = convert.step(ConvertInput { first: 3, second: 4 }, 0.1).unwrap();
        assert_eq!((output.one, output.other), (3.0, 4));
    }

    #[test]
    fn a_type_parameter_can_have_the_name_of_an_associated_type() {
        let mut named = Named::<_, f64, _>::new(NamedBlocks { inner: Same });
        assert_eq!(named.step(2.0, 0.1), Ok(2.0));
    }
}

mod kept {
    use brant_blocks::{Block, Kept, diagram, without_age};

    diagram! {
        /// Adds up measurements that come now and then, at a slower rate than they can come.
        struct Slow {
            rate slow = every 3;
            rate medium = every 2;
            input fix: Option<f64>;
            output kept: Option<Kept<f64>>;
            output sampled: Option<f64>;
            output twice: Option<f64>;
            function keeper: same(kept: Option<Kept<f64>>) -> Option<Kept<f64>> @ slow;
            function sampler: same(fix: Option<f64>) -> Option<f64> @ slow;
            function first: same(fix: Option<f64>) -> Option<f64> @ medium;
            function second: without_age(kept: Option<Kept<f64>>) -> Option<f64> @ slow;
            wire fix -> keep -> keeper -> hold -> kept;
            wire fix -> sample -> sampler -> hold -> sampled;
            wire fix -> sample -> first -> keep -> second -> hold -> twice;
        }
    }

    const fn same<T>(signal: T) -> T {
        signal
    }

    #[test]
    fn a_measurement_between_two_runs_is_handed_over_once() {
        let mut diagram = Slow::new(SlowBlocks {});
        let mut run = |fix| diagram.step(fix, 0.25).unwrap();
        // Steps 0, 3, 6 and 9 run the slow ones, and 0, 2, 4, 6 and 8 the medium one.
        let fixes = [
            None,
            Some(1.0),
            None,
            None,
            Some(2.0),
            Some(3.0),
            Some(4.0),
            None,
            Some(5.0),
            None,
        ];
        let outputs = fixes.map(&mut run);
        let kept = [0, 3, 6, 9].map(|step| outputs[step].kept);
        let ages = [None, Some((1.0, 0.5)), Some((4.0, 0.0)), Some((5.0, 0.25))];
        assert_eq!(kept, ages.map(|kept| kept.map(|(value, age)| Kept { value, age })));
        assert_eq!(
            [0, 3, 6, 9].map(|step| outputs[step].sampled),
            [None, None, Some(4.0), None]
        );
        // From one slower rate to another. The medium one repeats its last output, but that isn't a new one.
        assert_eq!(
            [0, 3, 6, 9].map(|step| outputs[step].twice),
            [None, None, Some(4.0), Some(5.0)]
        );
    }

    #[test]
    fn a_reset_forgets_what_was_kept() {
        let mut diagram = Slow::new(SlowBlocks {});
        for fix in [None, Some(1.0)] {
            diagram.step(fix, 0.25).unwrap();
        }
        diagram.reset();
        assert_eq!(diagram.step(None, 0.25).unwrap().kept, None);
    }
}
