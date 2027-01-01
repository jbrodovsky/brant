//! Finds ports without a wire, and blocks that nothing uses.
//!
//! The macro leaves the ports of a block to the compiler, because it sees no more than the name of its type. Here, those of
//! the blocks in `brant::blocks` are in a list, and those of a diagram in the same file are read from it.

use std::collections::BTreeMap;

use brant_diagram_syntax::graph::Edge;
use brant_diagram_syntax::syntax::{Diagram, Kind, Node, plain};
use syn::{Ident, Member, Type};

use super::Severity;
use super::marks::Finding;
use super::source::Source;

/// What a block takes in.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(super) enum Inputs {
    Nothing,
    /// One signal, to which a wire goes without the name of a port.
    One,
    Named(Vec<String>),
}

const SETPOINT_AND_MEASUREMENT: &[&str] = &["setpoint", "measurement"];

/// The blocks of `brant::blocks` with more than one port.
const WITH_PORTS: [(&str, &[&str]); 15] = [
    ("Sum", &["left", "right"]),
    ("Difference", &["plus", "minus"]),
    ("Switch", &["condition", "when_true", "when_false"]),
    ("Enabled", &["enabled", "input"]),
    ("Inhibited", &["setpoint", "measurement", "saturation"]),
    ("Estimator", &["input", "measurement"]),
    ("Control", SETPOINT_AND_MEASUREMENT),
    ("Pid", SETPOINT_AND_MEASUREMENT),
    ("SlidingMode", SETPOINT_AND_MEASUREMENT),
    ("StateFeedback", SETPOINT_AND_MEASUREMENT),
    ("Lqi", SETPOINT_AND_MEASUREMENT),
    ("Indi", SETPOINT_AND_MEASUREMENT),
    ("AttitudeController", SETPOINT_AND_MEASUREMENT),
    ("TranslationController", SETPOINT_AND_MEASUREMENT),
    ("PoseController", SETPOINT_AND_MEASUREMENT),
];

/// Those with one.
const WITH_ONE: [&str; 25] = [
    "Gain",
    "Limit",
    "DeadZone",
    "Relay",
    "Delay",
    "Integrator",
    "LowPass",
    "SecondOrderLowPass",
    "Notch",
    "LeadLag",
    "FilteredDerivative",
    "RateLimiter",
    "Schedule",
    "LineOfSight",
    "IntegralLineOfSight",
    "PurePursuit",
    "VectorField",
    "Loiter",
    "CourseRateLimiter",
    "PureProportionalNavigation",
    "TrueProportionalNavigation",
    "AugmentedProportionalNavigation",
    "TerminalAngleGuidance",
    "LeaderFollower",
    "CourseLeaderFollower",
];

impl Inputs {
    /// The names of the ports. One without a name is all of the input.
    pub(super) fn names(&self) -> Vec<String> {
        match self {
            Self::Nothing => Vec::new(),
            Self::One => vec![String::new()],
            Self::Named(names) => names.clone(),
        }
    }
}

/// The blocks of the library, by the names of their types.
pub(super) fn of_library() -> BTreeMap<String, Inputs> {
    let with_ports = WITH_PORTS.iter().map(|(name, ports)| {
        let ports = ports.iter().map(|port| (*port).to_owned()).collect();
        (*name, Inputs::Named(ports))
    });
    let with_one = WITH_ONE.iter().map(|name| (*name, Inputs::One));
    let library = with_ports.chain(with_one).chain([("TimeStep", Inputs::Nothing)]);
    library.map(|(name, inputs)| (name.to_owned(), inputs)).collect()
}

/// The blocks whose ports are known, by the names of their types.
pub(super) fn known<'a>(source: &Source, diagrams: impl Iterator<Item = &'a Diagram>) -> BTreeMap<String, Inputs> {
    let mut known = of_library();
    known.retain(|name, _| !source.own.contains(name));
    known.extend(diagrams.map(|diagram| (plain(&diagram.name), inputs_of(diagram))));
    known
}

fn inputs_of(diagram: &Diagram) -> Inputs {
    let nodes = diagram.nodes.iter();
    let inputs = nodes.filter(|node| matches!(node.kind, Kind::Input(_)));
    let names: Vec<_> = inputs.map(|node| plain(&node.name)).collect();
    match names.len() {
        0 => Inputs::Nothing,
        1 => Inputs::One,
        _ => Inputs::Named(names),
    }
}

/// What the macro doesn't find about the ports of the blocks.
pub(super) fn check(diagram: &Diagram, edges: &[Edge], known: &BTreeMap<String, Inputs>) -> Vec<Finding> {
    let mut findings = Vec::new();
    for node in &diagram.nodes {
        if let Kind::Block(block) | Kind::State(block) = &node.kind {
            let block = type_name(block);
            let inputs = block.as_ref().and_then(|name| known.get(name));
            findings.extend(check_inputs(node, &block.unwrap_or_default(), inputs, edges));
        }
        let has_output = matches!(node.kind, Kind::Block(_) | Kind::State(_) | Kind::Function(_));
        if has_output && !edges.iter().any(|edge| edge.source.name == node.name) {
            let message = format!("nothing uses what comes out of `{}`", node.name);
            findings.push(Finding::at(node, Severity::Question, message));
        }
    }
    findings
}

/// The last name in the path of a type, such as `Gain` of `elements::Gain<f64>`.
pub(super) fn type_name(block: &Type) -> Option<String> {
    let Type::Path(path) = block else { return None };
    path.path.segments.last().map(|last| last.ident.to_string())
}

fn check_inputs(node: &Node, block: &str, inputs: Option<&Inputs>, edges: &[Edge]) -> Vec<Finding> {
    let name = &node.name;
    let incoming: Vec<_> = edges.iter().filter(|edge| edge.destination.name == *name).collect();
    let ports = match inputs {
        Some(Inputs::Named(ports)) => ports,
        Some(Inputs::Nothing) => return unwanted(name, block, &incoming),
        Some(Inputs::One) if incoming.is_empty() => {
            let message = format!("no wire ends at `{name}`, but a `{block}` needs an input");
            return vec![Finding::at(node, Severity::Mistake, message)];
        }
        None if incoming.is_empty() => {
            let message = format!("no wire ends at `{name}`. That is right only if a `{block}` needs no input");
            return vec![Finding::at(node, Severity::Question, message)];
        }
        _ => return Vec::new(),
    };
    // One wire can bring all ports at once.
    if incoming.iter().any(|edge| edge.destination.members.is_empty()) {
        return Vec::new();
    }
    let names = |edge: &Edge, port: &str| matches!(edge.destination.members.first(), Some(Member::Named(name)) if plain(name) == port);
    let open = ports
        .iter()
        .filter(|port| !incoming.iter().any(|edge| names(edge, port)));
    let open = open.map(|port| {
        let message = format!("no wire ends at `{name}.{port}`");
        Finding::at(node, Severity::Mistake, message)
    });
    let unknown = incoming
        .iter()
        .filter(|edge| !ports.iter().any(|port| names(edge, port)));
    let unknown = unknown.map(|edge| {
        let ports = ports
            .iter()
            .map(|port| format!("`{port}`"))
            .collect::<Vec<_>>()
            .join(", ");
        let message = format!("`{name}` has no such port. A `{block}` has {ports}");
        Finding::new(edge.destination.span(), Severity::Mistake, message)
    });
    open.chain(unknown).collect()
}

/// The wires to a block without inputs.
fn unwanted(name: &Ident, block: &str, incoming: &[&Edge]) -> Vec<Finding> {
    let findings = incoming.iter().map(|edge| {
        let message = format!("a wire ends at `{name}`, but a `{block}` has no input");
        Finding::new(edge.destination.span(), Severity::Mistake, message)
    });
    findings.collect()
}

#[cfg(test)]
mod tests {
    use proc_macro2::{Ident, TokenStream, TokenTree};

    use super::{SETPOINT_AND_MEASUREMENT, WITH_ONE, WITH_PORTS, type_name};
    use crate::diagram::{Severity, Sheet};
    use syn::{Fields, Item};

    const LIBRARY: [&str; 5] = [
        include_str!("../../../brant/src/blocks/block.rs"),
        include_str!("../../../brant/src/blocks/control.rs"),
        include_str!("../../../brant/src/blocks/elements.rs"),
        include_str!("../../../brant/src/blocks/estimation.rs"),
        include_str!("../../../brant/src/blocks/guidance.rs"),
    ];

    /// The fields of a struct in `brant::blocks`.
    fn fields(name: &str) -> Option<Vec<String>> {
        let items = LIBRARY.iter().flat_map(|text| syn::parse_file(text).unwrap().items);
        items.into_iter().find_map(|item| match item {
            Item::Struct(item) if item.ident == name => match item.fields {
                Fields::Named(fields) => Some(
                    fields
                        .named
                        .iter()
                        .map(|field| field.ident.as_ref().unwrap().to_string())
                        .collect(),
                ),
                _ => None,
            },
            _ => None,
        })
    }

    /// The blocks that a `controller_blocks!`, `filter_blocks!` or `guidance_blocks!` makes, which are those outside of `<>`
    /// and `[]`.
    fn blocks_of_macro(call: &syn::ItemMacro) -> Vec<String> {
        let mut depth = 0_i32;
        let mut names = Vec::new();
        for token in call.mac.tokens.clone() {
            match token {
                TokenTree::Punct(mark) if mark.as_char() == '<' => depth = depth.saturating_add(1),
                TokenTree::Punct(mark) if mark.as_char() == '>' => depth = depth.saturating_sub(1),
                TokenTree::Ident(name) if depth == 0 => names.push(name.to_string()),
                _ => {}
            }
        }
        names
    }

    /// The macros that make blocks, which are those with an `impl` of a block in them.
    fn makers_of_blocks() -> Vec<Ident> {
        let items = LIBRARY.iter().flat_map(|text| syn::parse_file(text).unwrap().items);
        let makers = items.filter_map(|item| match item {
            Item::Macro(definition) if names_a_block(definition.mac.tokens.clone()) => definition.ident,
            _ => None,
        });
        makers.collect()
    }

    /// Whether `Block for` or `StateBlock for` stands anywhere in there.
    fn names_a_block(tokens: TokenStream) -> bool {
        let tokens: Vec<_> = tokens.into_iter().collect();
        let is = |token: &TokenTree, names: &[&str]| names.contains(&token.to_string().as_str());
        let here = tokens
            .windows(2)
            .any(|pair| is(&pair[0], &["Block", "StateBlock"]) && is(&pair[1], &["for"]));
        here || tokens
            .into_iter()
            .any(|token| matches!(token, TokenTree::Group(group) if names_a_block(group.stream())))
    }

    /// Everything in `brant::blocks` that is a block.
    fn blocks() -> Vec<String> {
        let makers = makers_of_blocks();
        let items = LIBRARY.iter().flat_map(|text| syn::parse_file(text).unwrap().items);
        let blocks = items.flat_map(|item| match item {
            Item::Macro(call) if call.mac.path.get_ident().is_some_and(|name| makers.contains(name)) => {
                blocks_of_macro(&call)
            }
            // Another name for a block, such as an `Estimator`.
            Item::Type(item) if type_name(&item.ty).is_some_and(|of| of == "SensorFusion") => {
                vec![item.ident.to_string()]
            }
            Item::Impl(item) => {
                let of = item.trait_.as_ref().and_then(|of| of.0.segments.last());
                let is_block = of.is_some_and(|of| of.ident == "Block" || of.ident == "StateBlock");
                type_name(&item.self_ty).filter(|_| is_block).into_iter().collect()
            }
            _ => Vec::new(),
        });
        blocks.collect()
    }

    #[test]
    fn every_block_of_the_library_is_in_a_list() {
        // What these take in depends on what is in them.
        let open = ["Atomic", "Guide", "Simulated", "SensorFusion", "DetailedEstimator"];
        let blocks = blocks();
        for block in &blocks {
            let block = block.as_str();
            let has_ports = WITH_PORTS.iter().any(|(name, _)| *name == block);
            assert!(
                has_ports || WITH_ONE.contains(&block) || open.contains(&block) || block == "TimeStep",
                "{block}"
            );
        }
        assert_eq!(
            blocks.len(),
            [WITH_PORTS.len(), WITH_ONE.len(), open.len(), 1].iter().sum::<usize>(),
            "{blocks:?}"
        );
    }

    #[test]
    fn a_wire_to_a_block_without_inputs_is_a_mistake() {
        let diagram = "diagram! { struct A { input u: f64; output y: f64; block clock: TimeStep;
            wire u -> clock -> y; } }";
        assert_eq!(
            mistakes(diagram),
            ["a wire ends at `clock`, but a `TimeStep` has no input"]
        );
    }

    #[test]
    fn a_raw_name_of_a_port_is_the_same_as_the_plain_one() {
        let diagram = "diagram! { struct Inner { input r#type: f64; input b: f64; output y: f64;
                function add: sum(a: f64, b: f64) -> f64; wire r#type -> add.a; wire b -> add.b; wire add -> y; } }
            diagram! { struct Outer { input u: f64; output y: f64; block inner: Inner;
                wire u -> inner.r#type; wire u -> inner.b; wire inner -> y; } }";
        assert_eq!(mistakes(diagram).len(), 0);
    }

    #[test]
    fn the_list_of_ports_is_that_of_the_library() {
        for (block, ports) in WITH_PORTS {
            if let Some(fields) = fields(&format!("{block}Input")) {
                assert_eq!(fields, ports, "{block}");
            } else {
                // A controller of `regulate`.
                assert_eq!(ports, SETPOINT_AND_MEASUREMENT, "{block}");
                assert!(LIBRARY[1].contains(&format!("] {block}<f64")), "{block}");
            }
        }
        for block in WITH_ONE {
            assert_eq!(fields(&format!("{block}Input")), None, "{block}");
        }
    }

    fn mistakes(text: &str) -> Vec<String> {
        let sheet = Sheet::of(text);
        let problems = sheet.problems().filter(|problem| problem.severity == Severity::Mistake);
        problems.map(|problem| problem.message.clone()).collect()
    }

    #[test]
    fn a_port_of_a_library_block_needs_a_wire() {
        let diagram = "diagram! { struct A { input u: f64; output y: f64; block error: Difference<f64>;
            wire u -> error.plus; wire error -> y; } }";
        assert_eq!(mistakes(diagram), ["no wire ends at `error.minus`"]);
        // Somebody else's block with the same name.
        assert_eq!(mistakes(&format!("use my_blocks::Difference; {diagram}")).len(), 0);
        assert_eq!(mistakes(&diagram.replace("error.plus", "error")).len(), 0);
    }

    #[test]
    fn a_port_with_a_wrong_name_is_a_mistake() {
        let diagram = "diagram! { struct A { input u: f64; output y: f64; block add: Sum<f64>;
            wire u -> add.left; wire u -> add.rigth; wire add -> y; } }";
        assert_eq!(
            mistakes(diagram),
            [
                "no wire ends at `add.right`",
                "`add` has no such port. A `Sum` has `left`, `right`"
            ]
        );
    }

    #[test]
    fn a_block_with_one_input_needs_it() {
        let diagram =
            "diagram! { struct A { output y: f64; output t: f64; state water: Integrator; block clock: TimeStep;
            wire water -> y; wire clock -> t; } }";
        assert_eq!(
            mistakes(diagram),
            ["no wire ends at `water`, but a `Integrator` needs an input"]
        );
    }

    #[test]
    fn a_diagram_in_the_same_file_has_known_ports() {
        let diagram = "diagram! { struct Inner { input a: f64; input b: f64; output y: f64;
                function add: sum(a: f64, b: f64) -> f64; wire a -> add.a; wire b -> add.b; wire add -> y; } }
            diagram! { struct Outer { input u: f64; output y: f64; block inner: Inner; wire u -> inner.a; wire inner -> y; } }";
        assert_eq!(mistakes(diagram), ["no wire ends at `inner.b`"]);
    }
}
