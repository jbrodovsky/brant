//! Where each part of a diagram stands in its file, so that a program can change one and leave the rest of the file as it is.

use std::collections::BTreeMap;
use std::ops::Range;

use brant_blocks_syntax::syntax::{Diagram, Endpoint, Kind, Node, Rate, Wire, plain};
use proc_macro2::Span;
use serde::Serialize;

use super::ports::{self, Inputs};
use super::source::Found;

/// From one byte of the file to another, which isn't in it any more. The first byte of the file is 0.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Place {
    /// The first byte.
    pub start: usize,
    /// The byte after the last one.
    pub end: usize,
}

/// What a diagram consists of.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Parts {
    /// All between its braces. What is new can go to the end of it.
    pub inside: Place,
    /// Its slower rates.
    pub rates: Vec<RatePart>,
    /// All that wires connect.
    pub nodes: Vec<NodePart>,
    /// The wires, as they are written: one can go through several nodes.
    pub wires: Vec<WirePart>,
}

/// `rate outer = every 5;`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct RatePart {
    /// What it is called.
    pub name: String,
    /// How many steps there are from one run to the next.
    pub every: u32,
    /// All of it, with the documentation above it and the semicolon.
    pub place: Place,
    /// Its name.
    pub name_place: Place,
}

/// `block gain: Gain<f64> @ outer;`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct NodePart {
    /// What it is called.
    pub name: String,
    /// The word that it begins with, such as `block`.
    pub kind: &'static str,
    /// What is written after its name, but for the rate: `Gain<f64>`, or `f64 = 0.5` for a constant.
    pub detail: String,
    /// The name of its rate, or `None` if it runs in every step.
    pub rate: Option<String>,
    /// The ports at which a wire can end. One without a name is all of its input. `None` if only the compiler knows them.
    pub ports: Option<Vec<String>>,
    /// The documentation above it.
    pub documentation: String,
    /// All of it, with the documentation above it and the semicolon.
    pub place: Place,
    /// Its name.
    pub name_place: Place,
    /// Its `detail`.
    pub detail_place: Place,
}

/// `wire a.field -> hold -> b.port;`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct WirePart {
    /// What it goes through, in its order, also `hold`, `sample` and `keep`.
    pub ends: Vec<EndPart>,
    /// All of it, with the documentation above it and the semicolon.
    pub place: Place,
}

/// `b.port`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct EndPart {
    /// The node, or a change of rate.
    pub name: String,
    /// The part of the signal, or the port. Empty for all of it.
    pub path: String,
    /// The name and the path.
    pub place: Place,
    /// The name alone.
    pub name_place: Place,
}

/// A block of the library whose type can be written without knowing more.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct LibraryBlock {
    /// The word that it is declared with: `block`, or `state` for one that can close a loop.
    pub kind: &'static str,
    /// Its type.
    pub detail: &'static str,
    /// The ports at which a wire can end. One without a name is all of its input.
    pub ports: Vec<String>,
}

/// The word that a node begins with.
const fn word(kind: &Kind) -> &'static str {
    match kind {
        Kind::Input(_) => "input",
        Kind::Output(_) => "output",
        Kind::Constant(..) => "constant",
        Kind::Parameter(_) => "parameter",
        Kind::Block(_) => "block",
        Kind::State(_) => "state",
        Kind::Function(_) => "function",
    }
}

/// From the start of one token to the end of another. These are the bytes of the file, and not its letters.
fn place(from: Span, to: Span) -> Place {
    Place {
        start: from.byte_range().start,
        end: to.byte_range().end,
    }
}

/// Finds what stands at a place of a file.
struct Counter<'a> {
    text: &'a str,
}

impl Counter<'_> {
    fn written(&self, place: &Place) -> String {
        let range: Range<usize> = place.start..place.end;
        self.text.get(range).unwrap_or_default().to_owned()
    }

    fn node(&self, node: &Node, item: &Item, known: &BTreeMap<String, Inputs>) -> NodePart {
        let detail_place = place(item.detail.0, item.detail.1);
        NodePart {
            name: node.name.to_string(),
            kind: word(&node.kind),
            detail: self.written(&detail_place),
            rate: node.rate.as_ref().map(ToString::to_string),
            ports: ports_of(&node.kind, known),
            documentation: super::documentation(&node.documentation),
            place: place(item.start, item.end),
            name_place: place(node.name.span(), node.name.span()),
            detail_place,
        }
    }
}

fn wire_part(wire: &Wire, item: &Item) -> WirePart {
    let end = |end: &Endpoint| {
        let last = end
            .members
            .last()
            .map_or_else(|| end.name.span(), syn::spanned::Spanned::span);
        EndPart {
            name: end.name.to_string(),
            path: end.path(),
            place: place(end.name.span(), last),
            name_place: place(end.name.span(), end.name.span()),
        }
    };
    WirePart {
        ends: wire.chain.iter().map(end).collect(),
        place: place(item.start, item.end),
    }
}

fn rate_part(rate: &Rate, item: &Item) -> RatePart {
    RatePart {
        name: rate.name.to_string(),
        every: rate.every,
        place: place(item.start, item.end),
        name_place: place(rate.name.span(), rate.name.span()),
    }
}

fn ports_of(kind: &Kind, known: &BTreeMap<String, Inputs>) -> Option<Vec<String>> {
    match kind {
        Kind::Input(_) | Kind::Constant(..) | Kind::Parameter(_) => Some(Vec::new()),
        Kind::Output(_) => Some(vec![String::new()]),
        Kind::Function(function) => Some(function.ports.iter().map(|port| plain(&port.name)).collect()),
        Kind::Block(block) | Kind::State(block) => ports::type_name(block)
            .and_then(|name| known.get(&name))
            .map(Inputs::names),
    }
}

/// Where the tokens of a declaration or a wire are.
#[derive(Debug, Clone, Copy)]
pub(super) struct Item {
    pub(super) start: Span,
    /// The first and the last token after the colon, without a rate.
    pub(super) detail: (Span, Span),
    /// The semicolon.
    pub(super) end: Span,
    /// The word that it begins with.
    pub(super) word: ItemWord,
}

/// The list of a diagram into which an item goes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum ItemWord {
    Rate,
    Wire,
    Node,
}

/// The parts of a `diagram` that was found in the `text` of a file.
pub(super) fn of(text: &str, found: &Found, diagram: &Diagram, known: &BTreeMap<String, Inputs>) -> Option<Parts> {
    let counter = Counter { text };
    let (open, items, close) = found.items()?;
    let of_word = |word: ItemWord| items.iter().filter(move |item| item.word == word);
    let inside = Place {
        start: place(open, open).end,
        end: place(close, close).start,
    };
    Some(Parts {
        inside,
        rates: diagram
            .rates
            .iter()
            .zip(of_word(ItemWord::Rate))
            .map(|(rate, item)| rate_part(rate, item))
            .collect(),
        nodes: diagram
            .nodes
            .iter()
            .zip(of_word(ItemWord::Node))
            .map(|(node, item)| counter.node(node, item, known))
            .collect(),
        wires: diagram
            .wires
            .iter()
            .zip(of_word(ItemWord::Wire))
            .map(|(wire, item)| wire_part(wire, item))
            .collect(),
    })
}

/// Takes the types as types, so that a test can ask the compiler whether there are such blocks.
macro_rules! library {
    ($($kind:ident $block:ty;)*) => {
        const LIBRARY: &[(&str, &str)] = &[$((stringify!($kind), stringify!($block))),*];

        #[cfg(test)]
        mod library {
            use brant_blocks::elements::*;
            use brant_blocks::regulate::compensator::*;
            use brant_blocks::regulate::limits::*;
            use brant_blocks::regulate::nonlinear::*;
            use brant_blocks::regulate::pid::*;
            use brant_blocks::{Block, StateBlock};

            fn block<B: Block>() {}
            fn state<B: StateBlock>() {}

            #[test]
            fn each_of_its_types_is_such_a_block() {
                $($kind::<$block>();)*
            }
        }
    };
}

library! {
    block Sum<f64>;
    block Difference<f64>;
    block Gain<f64>;
    block Limit<f64>;
    block DeadZone;
    block RateLimiter<f64>;
    block Switch<f64>;
    block Relay;
    state Integrator;
    state Delay<f64>;
    block LowPass<f64>;
    block SecondOrderLowPass<f64>;
    block Notch<f64>;
    block LeadLag<f64>;
    block FilteredDerivative<f64>;
    block Pid<f64>;
    block SlidingMode<f64>;
    block TimeStep;
}

/// The blocks of the library that can be written down without knowing more.
pub(super) fn library() -> Vec<LibraryBlock> {
    let known = ports::of_library();
    let blocks = LIBRARY.iter().map(|(kind, detail)| {
        let name = detail.split('<').next().unwrap_or(detail);
        LibraryBlock {
            kind,
            detail,
            ports: known.get(name).map_or_default(Inputs::names),
        }
    });
    blocks.collect()
}

#[cfg(test)]
mod tests {
    use super::{Parts, Place, library};
    use crate::diagram::Sheet;

    const TEXT: &str = "// Größe\ndiagram! {\n    /// Halves.\n    pub struct Half<T> where T: Copy {\n        rate slow = every 5;\n\
        \x20       /// In m.\n        input u: f64;\n        output y: f64;\n        constant half: f64 = 0.5;\n\
        \x20       block gain: Gain< f64 > @ slow;\n        block add: Sum<f64>;\n        block own: Own;\n\
        \x20       function twice: double(value: f64) -> f64;\n\n\
        \x20       wire u -> sample -> gain -> hold -> add.left;\n    }\n}\n";

    fn parts(text: &str) -> Parts {
        Sheet::of(text).diagrams.remove(0).parts.unwrap()
    }

    fn at<'text>(text: &'text str, place: &Place) -> &'text str {
        text.get(place.start..place.end).unwrap()
    }

    #[test]
    fn each_part_is_where_it_says() {
        // With a mark at the start, as some editors on Windows write one.
        for text in [TEXT.to_owned(), format!("\u{feff}{TEXT}"), TEXT.replace('\n', "\r\n")] {
            let parts = parts(&text);
            assert_eq!(at(&text, &parts.rates[0].place), "rate slow = every 5;");
            assert_eq!(at(&text, &parts.rates[0].name_place), "slow");
            assert!(at(&text, &parts.inside).trim_start().starts_with("rate slow"));
            assert!(at(&text, &parts.inside).trim_end().ends_with("add.left;"));
            let names: Vec<_> = parts.nodes.iter().map(|node| at(&text, &node.name_place)).collect();
            assert_eq!(names, ["u", "y", "half", "gain", "add", "own", "twice"]);
            let input = at(&text, &parts.nodes[0].place);
            assert!(
                input.starts_with("/// In m.") && input.ends_with("input u: f64;"),
                "{input}"
            );
            assert_eq!(parts.nodes[0].documentation, "In m.");
            let wire = &parts.wires[0];
            assert_eq!(at(&text, &wire.place), "wire u -> sample -> gain -> hold -> add.left;");
            let last = &wire.ends[4];
            assert_eq!(
                (at(&text, &last.place), at(&text, &last.name_place)),
                ("add.left", "add")
            );
        }
    }

    #[test]
    fn a_node_has_what_is_written_after_its_name() {
        let nodes = parts(TEXT).nodes;
        let details: Vec<_> = nodes.iter().map(|node| (node.kind, node.detail.as_str())).collect();
        let expected = [
            ("input", "f64"),
            ("output", "f64"),
            ("constant", "f64 = 0.5"),
            ("block", "Gain< f64 >"),
            ("block", "Sum<f64>"),
            ("block", "Own"),
            ("function", "double(value: f64) -> f64"),
        ];
        assert_eq!(details, expected);
        let rates: Vec<_> = nodes.iter().filter_map(|node| node.rate.as_deref()).collect();
        assert_eq!(rates, ["slow"]);
        assert!(nodes.iter().all(|node| at(TEXT, &node.detail_place) == node.detail));
    }

    #[test]
    fn ports_are_known_unless_only_the_compiler_knows_them() {
        let nodes = parts(TEXT).nodes;
        let ports: Vec<_> = nodes
            .iter()
            .map(|node| node.ports.clone().map(|ports| ports.join(",")))
            .collect();
        let expected = [
            Some(""),
            Some(""),
            Some(""),
            Some(""),
            Some("left,right"),
            None,
            Some("value"),
        ];
        assert_eq!(ports, expected.map(|ports| ports.map(str::to_owned)));
        let counts: Vec<_> = nodes
            .iter()
            .filter_map(|node| node.ports.as_ref())
            .map(Vec::len)
            .collect();
        assert_eq!(counts, [0, 1, 0, 1, 2, 1]);
    }

    #[test]
    fn a_block_of_the_library_has_its_ports() {
        let library = library();
        let ports = |detail: &str| &library.iter().find(|block| block.detail == detail).unwrap().ports;
        assert_eq!(ports("Difference<f64>").as_slice(), ["plus", "minus"]);
        assert_eq!(ports("Integrator").as_slice(), [""]);
        assert_eq!(ports("TimeStep").as_slice(), [""; 0]);
        assert_eq!(library.iter().filter(|block| block.ports.is_empty()).count(), 1);
    }

    #[test]
    fn a_diagram_that_cannot_be_read_has_no_parts() {
        let sheet = Sheet::of("diagram! { struct A { input u: ; } }");
        assert_eq!(sheet.diagrams[0].parts, None);
    }
}
