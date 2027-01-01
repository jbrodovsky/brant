//! Marks in a drawing where something is wrong.

use std::collections::BTreeSet;
use std::fmt::Write;

use brant_diagram_syntax::graph::{self, Edge};
use brant_diagram_syntax::mermaid::identifier;
use brant_diagram_syntax::syntax::{Diagram, Node, plain};
use proc_macro2::{LineColumn, Span};
use syn::Ident;

use super::{Problem, Severity};

/// A problem that still knows its place in the diagram.
pub(super) struct Finding {
    span: Span,
    severity: Severity,
    message: String,
    /// The nodes of a loop, with the first one again at the end.
    around: Vec<Ident>,
}

impl Finding {
    pub(super) const fn new(span: Span, severity: Severity, message: String) -> Self {
        Self {
            span,
            severity,
            message,
            around: Vec::new(),
        }
    }

    pub(super) fn at(node: &Node, severity: Severity, message: String) -> Self {
        Self::new(node.name.span(), severity, message)
    }

    /// What is wrong with the wires. One error can have several parts.
    pub(super) fn of(problem: graph::Problem) -> Vec<Self> {
        let around = problem.around;
        let errors = problem.error.into_iter();
        let findings = errors.map(|error| Self {
            around: around.clone(),
            ..Self::new(error.span(), Severity::Mistake, error.to_string())
        });
        findings.collect()
    }

    pub(super) fn into_problem(self) -> Problem {
        Problem {
            around: self.around.iter().map(plain).collect(),
            ..Problem::new(self.span, self.severity, self.message)
        }
    }
}

/// The colour of a problem, which can be seen on white and on black.
const fn style(severity: Severity) -> (&'static str, &'static str) {
    match severity {
        Severity::Mistake => ("mistake", "stroke:#dc3c3d,stroke-width:3px"),
        Severity::Question => ("question", "stroke:#d08c00,stroke-width:3px"),
    }
}

/// The lines for Mermaid that mark the nodes and arrows with a problem, for the end of the drawing.
///
/// What has a question and a mistake looks like a mistake.
pub(super) fn of(diagram: &Diagram, edges: &[Edge], findings: &[Finding]) -> String {
    // Writing to a `String` can't fail.
    let mut text = String::new();
    for severity in [Severity::Question, Severity::Mistake] {
        let (mut nodes, mut arrows) = (BTreeSet::new(), BTreeSet::new());
        for finding in findings.iter().filter(|finding| finding.severity == severity) {
            mark(diagram, edges, finding, &mut nodes, &mut arrows);
        }
        let (class, style) = style(severity);
        if !nodes.is_empty() {
            let nodes = nodes.into_iter().collect::<Vec<_>>().join(",");
            let _ = writeln!(text, "    classDef {class} {style}\n    class {nodes} {class}");
        }
        if !arrows.is_empty() {
            let arrows = arrows.iter().map(ToString::to_string).collect::<Vec<_>>().join(",");
            let _ = writeln!(text, "    linkStyle {arrows} {style}");
        }
    }
    text
}

fn mark(
    diagram: &Diagram,
    edges: &[Edge],
    finding: &Finding,
    nodes: &mut BTreeSet<String>,
    arrows: &mut BTreeSet<usize>,
) {
    let place = finding.span.start();
    let chosen: Vec<bool> = if finding.around.is_empty() {
        nodes.extend(node_at(diagram, place).map(|node| identifier(&node.name)));
        edges_at(edges, place)
    } else {
        nodes.extend(finding.around.iter().map(identifier));
        let steps = finding.around.iter().zip(finding.around.iter().skip(1));
        let is_in_loop = |edge: &Edge| {
            steps
                .clone()
                .any(|(from, to)| edge.source.name == *from && edge.destination.name == *to)
        };
        edges.iter().map(is_in_loop).collect()
    };
    let numbers = chosen.iter().enumerate().filter(|(_, chosen)| **chosen);
    arrows.extend(numbers.map(|(number, _)| number));
}

/// The node in whose declaration the `place` is, from its name to where the next declaration or wire starts.
fn node_at(diagram: &Diagram, place: LineColumn) -> Option<&Node> {
    let nodes = diagram.nodes.iter().map(|node| (node.name.span(), Some(node)));
    let rates = diagram.rates.iter().map(|rate| (rate.name.span(), None));
    let wires = diagram.wires.iter().filter_map(|wire| wire.chain.first());
    let wires = wires.map(|end| (end.name.span(), None));
    let before = nodes.chain(rates).chain(wires).map(|(span, node)| (span.start(), node));
    let last = before
        .filter(|(start, _)| *start <= place)
        .max_by_key(|(start, _)| *start);
    last.and_then(|(_, node)| node)
}

/// The arrows that start at the `place`, or else those that end there.
fn edges_at(edges: &[Edge], place: LineColumn) -> Vec<bool> {
    let starts: Vec<_> = edges.iter().map(|edge| edge.source.span().start() == place).collect();
    if starts.contains(&true) {
        return starts;
    }
    edges
        .iter()
        .map(|edge| edge.destination.span().start() == place)
        .collect()
}
