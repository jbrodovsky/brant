//! A diagram can say how it is wired, and what was on its wires in its last step.

#[cfg(test)]
mod tests {
    use brant::blocks::elements::{Delay, Integrator, Limit};
    use brant::blocks::{Block, Diagram, NodeKind, diagram};

    const STEP: f64 = 0.1;

    #[derive(Debug, Clone, Copy, PartialEq)]
    struct Pose {
        heading: f64,
    }

    fn sum(left: f64, right: f64) -> f64 {
        left + right
    }

    diagram! {
        /// One node of every kind, at two rates.
        #[derive(Debug, Clone, Copy, PartialEq)]
        struct Everything {
            rate slow = every 2;
            input pose: Pose;
            output command: f64;
            constant level: f64 = 1.5;
            parameter offset: f64;
            block limit: Limit<f64> @ slow;
            state previous: Delay<f64>;
            function shifted: sum(left: f64, right: f64) -> f64;
            function both: sum(left: f64, right: f64) -> f64;
            function all: sum(left: f64, right: f64) -> f64;
            wire pose.heading -> sample -> limit;
            wire limit -> hold -> shifted.left;
            wire offset -> shifted.right;
            wire shifted -> both.left;
            wire level -> both.right;
            wire both -> all.left;
            wire previous -> all.right;
            wire both -> previous;
            wire all -> command;
        }
    }

    diagram! {
        /// A diagram in another one.
        #[derive(Debug, Clone, Copy, PartialEq)]
        struct Outer<B: Block<Input = f64, Output = f64>> {
            input rate: f64;
            output angle: f64;
            block inner: B;
            state total: Integrator;
            wire rate -> inner -> total -> angle;
        }
    }

    diagram! {
        /// With its bound after `where`, nothing that has it in it can tell the type of `change`.
        #[derive(Debug, Clone, Copy, PartialEq)]
        struct Unbounded<B>
        where
            B: Block<Input = f64, Output = f64>,
        {
            input rate: f64;
            output angle: f64;
            block change: B;
            wire rate -> change -> angle;
        }
    }

    fn everything() -> Everything {
        Everything::new(EverythingBlocks {
            offset: 10.0,
            limit: Limit::new(-1.0, 1.0).unwrap(),
            previous: Delay::new(100.0),
        })
    }

    #[cfg(feature = "signals")]
    fn signals_of(diagram: &impl Diagram) -> Vec<(&'static str, String)> {
        let mut found = Vec::new();
        diagram.each_signal(&mut |name, value| found.push((name, format!("{value:?}"))));
        found
    }

    #[test]
    fn a_drawing_has_every_node_and_rate() {
        let drawing = everything().drawing();
        assert_eq!(drawing.name, "Everything");
        assert_eq!(drawing.rates.len(), 1);
        assert_eq!((drawing.rates[0].name, drawing.rates[0].every), ("slow", 2));
        let nodes: Vec<_> = drawing
            .nodes
            .iter()
            .map(|node| (node.name, node.kind, node.detail, node.rate))
            .collect();
        let expected = [
            ("pose", NodeKind::Input, "Pose", None),
            ("command", NodeKind::Output, "f64", None),
            ("level", NodeKind::Constant, "1.5", None),
            ("offset", NodeKind::Parameter, "f64", None),
            ("limit", NodeKind::Block, "Limit", Some("slow")),
            ("previous", NodeKind::State, "Delay", None),
            ("shifted", NodeKind::Function, "sum", None),
            ("both", NodeKind::Function, "sum", None),
            ("all", NodeKind::Function, "sum", None),
        ];
        assert_eq!(nodes, expected);
    }

    #[test]
    fn a_drawing_has_every_wire_with_its_ports_and_its_change_of_rate() {
        let wires: Vec<_> = everything()
            .drawing()
            .wires
            .iter()
            .map(|wire| (wire.from, wire.part, wire.to, wire.port, wire.transition))
            .collect();
        assert_eq!(wires.len(), 9);
        assert!(wires.contains(&("pose", "heading", "limit", "", Some("sample"))));
        assert!(wires.contains(&("limit", "", "shifted", "left", Some("hold"))));
        assert!(wires.contains(&("all", "", "command", "", None)));
    }

    #[test]
    #[cfg(feature = "signals")]
    fn the_signals_are_those_of_the_last_step() {
        let mut diagram = everything();
        assert_eq!(signals_of(&diagram), []);
        for heading in [0.25, 0.5, 0.75] {
            diagram.step(Pose { heading }, STEP).unwrap();
        }
        let expected = [
            ("pose", "Pose { heading: 0.75 }"),
            ("limit", "0.75"),
            ("previous", "11.75"),
            ("shifted", "10.75"),
            ("both", "12.25"),
            ("all", "24.0"),
        ];
        assert_eq!(
            signals_of(&diagram),
            expected.map(|(name, value)| (name, value.to_owned()))
        );
        diagram.reset();
        assert_eq!(signals_of(&diagram), []);
    }

    #[test]
    #[cfg(feature = "signals")]
    fn a_diagram_in_another_one_has_its_own_signals() {
        let mut outer = Outer::new(OuterBlocks {
            inner: through(),
            total: Integrator::new(0.0),
        });
        outer.step(0.5, STEP).unwrap();
        assert_eq!(signals_of(&outer).len(), 3);
        assert_eq!(signals_of(&outer.blocks().inner), [("angle", "0.5".to_owned())]);
    }

    #[test]
    #[cfg(feature = "signals")]
    fn a_diagram_with_a_bound_after_where_can_be_drawn_but_keeps_no_signals() {
        let mut diagram = Unbounded::new(UnboundedBlocks { change: through() });
        diagram.step(0.5, STEP).unwrap();
        assert_eq!(diagram.drawing().nodes.len(), 3);
        assert_eq!(signals_of(&diagram), []);
        assert!(!diagram.keeps_signals());
        assert!(through().keeps_signals(), "it has only yet to run");
    }

    diagram! {
        /// Nothing happens in it.
        #[derive(Debug, Clone, Copy, PartialEq)]
        struct Through {
            input angle: f64;
            output same: f64;
            wire angle -> same;
        }
    }

    #[cfg(feature = "signals")]
    fn through() -> Through {
        Through::new(ThroughBlocks {})
    }

    /// The signals are for whoever looks on. They don't make two diagrams different.
    #[test]
    fn the_last_signals_do_not_count_when_diagrams_are_compared() {
        let mut stepped = Through::new(ThroughBlocks {});
        stepped.step(1.0, STEP).unwrap();
        assert_eq!(stepped, Through::new(ThroughBlocks {}));
    }

    /// A microcontroller doesn't pay for what nobody asks for.
    #[test]
    #[cfg(not(feature = "signals"))]
    fn without_the_feature_a_diagram_keeps_no_signals() {
        let mut diagram = Through::new(ThroughBlocks {});
        diagram.step(1.0, STEP).unwrap();
        diagram.each_signal(&mut |name, _| panic!("{name}"));
        assert!(!diagram.keeps_signals());
        assert_eq!(size_of::<Through>(), 0);
    }
}
