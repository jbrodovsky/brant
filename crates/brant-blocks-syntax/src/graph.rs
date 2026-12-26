//! Checks the wires of a diagram, and finds the order in which its blocks run.
//!
//! What a step begins with adds nothing to the order: the diagram's inputs, its constants and parameters, and the
//! outputs of the `state` blocks. That is how a `state` block breaks a feedback loop. All else runs once what feeds it has run. What
//! then can't run is in a loop without a `state` block, an algebraic loop, and the error names its blocks.
//!
//! The errors are collected, so that the compiler shows all of them at once.

use std::collections::BTreeMap;

use proc_macro2::Span;
use quote::ToTokens;
use syn::{Error, Ident, Member, Type};

use crate::syntax::{Diagram, Endpoint, Function, Kind, Node, TRANSITIONS, Wire, plain};

/// One arrow of a wire, from a source to a port.
#[derive(Debug, Clone)]
pub struct Edge {
    /// Where it starts.
    pub source: Endpoint,
    /// Where it ends.
    pub destination: Endpoint,
    /// `hold`, `sample` or `keep`, if the wire goes from one rate to another.
    pub transition: Option<Ident>,
    /// Where to point if something is wrong with it.
    pub span: Span,
}

impl Edge {
    /// Whether the diagram keeps what comes through it until the slower block runs.
    #[must_use]
    pub fn is_kept(&self) -> bool {
        self.transition.as_ref().is_some_and(|word| word == "keep")
    }

    /// Whether it ends where the other one does. No two arrows of a checked diagram do.
    #[must_use]
    pub fn ends_like(&self, other: &Self) -> bool {
        self.destination.name == other.destination.name && self.destination.members == other.destination.members
    }
}

/// What a node gets as its input.
#[derive(Debug, Clone)]
pub enum Feed {
    /// No wire ends here.
    Nothing,
    /// One wire brings all of it.
    Whole(Edge),
    /// One wire for each named port.
    Named(Vec<(Ident, Edge)>),
    /// One wire for each element of a tuple, in their order.
    Tuple(Vec<Edge>),
}

/// The checked diagram.
#[derive(Debug, Clone)]
pub struct Schedule {
    /// The `block`s and `function`s, in the order in which they run.
    pub order: Vec<Ident>,
    /// What each node gets, by the node's name.
    pub feeds: BTreeMap<String, Feed>,
    /// Every arrow, in the order of the wires.
    pub edges: Vec<Edge>,
}

/// Something that is wrong with the wires.
#[derive(Debug, Clone)]
pub struct Problem {
    /// What is wrong, and where.
    pub error: Error,
    /// The nodes of a loop in the direction of its wires, with the first one again at the end. Empty for all else.
    pub around: Vec<Ident>,
}

/// A diagram as far as it can be understood, for a drawing of one that isn't finished yet.
#[derive(Debug, Clone)]
pub struct Inspection {
    /// The arrows whose ends are both there.
    pub edges: Vec<Edge>,
    /// All that is wrong.
    pub problems: Vec<Problem>,
    /// Whether every name was right. If not, the wires were not checked any further, and some may lack in `edges`.
    pub names_are_right: bool,
}

/// Collects problems, so that one doesn't hide the others.
#[derive(Default)]
struct Errors(Vec<Problem>);

impl Errors {
    fn add(&mut self, error: Error) {
        let around = Vec::new();
        self.0.push(Problem { error, around });
    }

    fn report(&mut self, span: Span, message: impl std::fmt::Display) {
        self.add(Error::new(span, message));
    }
}

/// Checks the wires and orders the blocks.
///
/// # Errors
///
/// Returns everything that is wrong with the wires as one error, so that the compiler shows all of it at once.
pub fn schedule(diagram: &Diagram) -> syn::Result<Schedule> {
    let (schedule, problems, _) = examine(diagram);
    let errors = problems.into_iter().map(|problem| problem.error);
    let all = errors.reduce(|mut all, error| {
        all.combine(error);
        all
    });
    all.map_or(Ok(schedule), Err)
}

/// Finds what can be drawn of a diagram, and all that is wrong with its wires.
pub fn inspect(diagram: &Diagram) -> Inspection {
    let (schedule, problems, names_are_right) = examine(diagram);
    Inspection {
        edges: schedule.edges,
        problems,
        names_are_right,
    }
}

/// The schedule, which is complete only if there are no problems, the problems, and whether every name was right.
fn examine(diagram: &Diagram) -> (Schedule, Vec<Problem>, bool) {
    let mut errors = Errors::default();
    check_names(diagram, &mut errors);
    check_variants(diagram, &mut errors);
    check_ports(diagram, &mut errors);
    check_rates(diagram, &mut errors);
    let mut schedule = Schedule {
        order: Vec::new(),
        feeds: BTreeMap::new(),
        edges: edges_of(diagram, &mut errors),
    };
    // The checks below would only repeat what is wrong with a name.
    let names_are_right = errors.0.is_empty();
    if names_are_right {
        for edge in &schedule.edges {
            check_transition(diagram, edge, &mut errors);
        }
        check_all_used(diagram, &schedule.edges, &mut errors);
        schedule.feeds = feeds_of(diagram, &schedule.edges, &mut errors);
        schedule.order = order_of(diagram, &schedule.edges, &mut errors);
    }
    (schedule, errors.0, names_are_right)
}

fn check_names(diagram: &Diagram, errors: &mut Errors) {
    for (index, node) in diagram.nodes.iter().enumerate() {
        let name = plain(&node.name);
        if TRANSITIONS.contains(&name.as_str()) {
            let message = format!("`{name}` stands for a change of rate, so nothing else can have this name");
            errors.report(node.name.span(), message);
        }
        if name == "time_step" {
            errors.report(node.name.span(), "every step has a `time_step` already");
        }
        if diagram
            .nodes
            .iter()
            .take(index)
            .any(|earlier| plain(&earlier.name) == name)
        {
            errors.report(node.name.span(), format!("there are two nodes with the name `{name}`"));
        }
    }
}

/// The error of a diagram has a variant for each node that can fail, so these need names of their own, too.
fn check_variants(diagram: &Diagram, errors: &mut Errors) {
    let mut taken: BTreeMap<String, &Ident> = BTreeMap::new();
    for node in &diagram.nodes {
        let Some(variant) = node.variant() else {
            continue;
        };
        let name = &node.name;
        if syn::parse_str::<Ident>(&variant).is_err() {
            let message = format!("`{name}` gives no name for its error, so it needs a word that starts with a letter");
            errors.report(name.span(), message);
        } else if variant == "TimeStep" && plain(name) != "time_step" {
            let message = format!("the error of `{name}` would be `TimeStep`, which every diagram has already");
            errors.report(name.span(), message);
        } else if let Some(earlier) = taken.get(&variant) {
            // Two nodes with the same name have an error already.
            if plain(earlier) != plain(name) {
                let message = format!("the errors of `{earlier}` and `{name}` would both be `{variant}`");
                errors.report(name.span(), message);
            }
        } else {
            taken.insert(variant, name);
        }
    }
}

fn check_ports(diagram: &Diagram, errors: &mut Errors) {
    for node in &diagram.nodes {
        let Kind::Function(function) = &node.kind else {
            continue;
        };
        for (index, port) in function.ports.iter().enumerate() {
            let mut earlier = function.ports.iter().take(index);
            if earlier.any(|earlier| plain(&earlier.name) == plain(&port.name)) {
                let message = format!("`{}` has two ports with the name `{}`", node.name, port.name);
                errors.report(port.name.span(), message);
            }
        }
    }
}

fn check_rates(diagram: &Diagram, errors: &mut Errors) {
    for (index, rate) in diagram.rates.iter().enumerate() {
        if diagram
            .rates
            .iter()
            .take(index)
            .any(|earlier| plain(&earlier.name) == plain(&rate.name))
        {
            errors.report(
                rate.name.span(),
                format!("there are two rates with the name `{}`", rate.name),
            );
        }
        if !diagram.nodes.iter().any(|node| node.rate.as_ref() == Some(&rate.name)) {
            errors.report(rate.name.span(), format!("nothing runs at the rate `{}`", rate.name));
        }
    }
    for name in diagram.nodes.iter().filter_map(|node| node.rate.as_ref()) {
        if !diagram.rates.iter().any(|rate| rate.name == *name) {
            errors.report(name.span(), format!("there is no rate with the name `{name}`"));
        }
    }
}

fn edges_of(diagram: &Diagram, errors: &mut Errors) -> Vec<Edge> {
    let mut edges = Vec::new();
    for wire in &diagram.wires {
        match edges_of_wire(diagram, wire) {
            Ok(more) => edges.extend(more),
            Err(error) => errors.add(error),
        }
    }
    edges
}

/// The arrows between the nodes of a chain. A `hold`, `sample` or `keep` belongs to the arrow that it stands in.
fn edges_of_wire(diagram: &Diagram, wire: &Wire) -> syn::Result<Vec<Edge>> {
    let mut edges = Vec::new();
    let mut source: Option<&Endpoint> = None;
    let mut transition: Option<&Endpoint> = None;
    for end in &wire.chain {
        if TRANSITIONS.iter().any(|word| end.name == word) {
            if source.is_none() || transition.is_some() || !end.members.is_empty() {
                let message = format!("`{}` stands between two nodes", end.name);
                return Err(Error::new(end.span(), message));
            }
            transition = Some(end);
            continue;
        }
        if let Some(source) = source {
            let edge = Edge {
                source: source.clone(),
                destination: end.clone(),
                transition: transition.take().map(|word| word.name.clone()),
                span: source.span().join(end.span()).unwrap_or_else(|| end.span()),
            };
            check_ends(diagram, &edge)?;
            edges.push(edge);
        }
        source = Some(end);
    }
    if let Some(word) = transition {
        return Err(Error::new(
            word.span(),
            format!("`{}` stands between two nodes", word.name),
        ));
    }
    check_middle(wire)?;
    Ok(edges)
}

/// In `a -> b.port -> c`, it would be unclear whether `port` is one of the inputs or of the outputs of `b`.
fn check_middle(wire: &Wire) -> syn::Result<()> {
    let inner = wire
        .chain
        .iter()
        .skip(1)
        .take(wire.chain.len().saturating_sub(2))
        .find(|end| !end.members.is_empty());
    inner.map_or(Ok(()), |end| {
        let message = format!(
            "only the ends of a wire can name a port, so end this one at `{}`",
            end.name
        );
        Err(Error::new(end.span(), message))
    })
}

fn node_at<'a>(diagram: &'a Diagram, end: &Endpoint) -> syn::Result<&'a Node> {
    let unknown = || {
        Error::new(
            end.name.span(),
            format!("nothing in this diagram has the name `{}`", end.name),
        )
    };
    diagram.find(&end.name).ok_or_else(unknown)
}

fn check_ends(diagram: &Diagram, edge: &Edge) -> syn::Result<()> {
    if matches!(node_at(diagram, &edge.source)?.kind, Kind::Output(_)) {
        let message = "a wire can't start at an output of the diagram";
        return Err(Error::new(edge.source.span(), message));
    }
    match node_at(diagram, &edge.destination)?.kind {
        Kind::Input(_) => Err(Error::new(
            edge.destination.span(),
            "a wire can't end at an input of the diagram",
        )),
        Kind::Constant(..) => Err(Error::new(edge.destination.span(), "a wire can't end at a constant")),
        Kind::Parameter(_) => Err(Error::new(edge.destination.span(), "a wire can't end at a parameter")),
        Kind::Output(_) if !edge.destination.members.is_empty() => {
            let message = "an output of the diagram has no ports";
            Err(Error::new(edge.destination.span(), message))
        }
        _ if edge.destination.members.len() > 1 => {
            let message = "a wire ends at a port, and not at a part of one";
            Err(Error::new(edge.destination.span(), message))
        }
        _ => Ok(()),
    }
}

/// Every change of rate is written down, with the right word.
fn check_transition(diagram: &Diagram, edge: &Edge, errors: &mut Errors) {
    let (Some(source), Some(destination)) = (diagram.find(&edge.source.name), diagram.find(&edge.destination.name))
    else {
        return;
    };
    if source.kind.is_steady() && edge.transition.is_none() {
        return;
    }
    let (from, to) = (diagram.period(source), diagram.period(destination));
    let needed = match from.cmp(&to) {
        std::cmp::Ordering::Greater => Some("hold"),
        std::cmp::Ordering::Less => Some("sample"),
        std::cmp::Ordering::Equal => None,
    };
    let written = edge.transition.as_ref().map(ToString::to_string);
    if needed == written.as_deref() {
        return;
    }
    if needed == Some("sample") && edge.is_kept() {
        if !edge.source.members.is_empty() {
            let message = "`keep` takes a whole signal, so take this part out with a `function` first";
            errors.report(edge.span, message);
        } else if let Some(signal) = source.kind.signal().filter(|signal| cannot_be_an_option(signal)) {
            let (name, signal) = (&source.name, signal.to_token_stream());
            let message = format!(
                "`keep` takes an `Option`, but `{name}` is always there, as {signal}. Write `sample` to take the value of the moment"
            );
            errors.report(edge.span, message);
        }
        return;
    }
    let (source, destination) = (&source.name, &destination.name);
    let rates = format!("`{source}` runs every {from} and `{destination}` every {to} steps");
    let message = needed.map_or_else(
        || format!("{rates}, so there is no change of rate here"),
        |word| format!("{rates}, so write `{source} -> {word} -> {destination}`"),
    );
    errors.report(edge.span, message);
}

/// Whether this type is surely no `Option`. Any other name could be an alias of one, so only the compiler can tell.
fn cannot_be_an_option(signal: &Type) -> bool {
    const PRIMITIVES: [&str; 16] = [
        "f64", "f32", "bool", "char", "u8", "u16", "u32", "u64", "u128", "usize", "i8", "i16", "i32", "i64", "i128",
        "isize",
    ];
    match signal {
        Type::Path(path) => path
            .path
            .get_ident()
            .is_some_and(|name| PRIMITIVES.iter().any(|primitive| name == primitive)),
        Type::Array(_) | Type::Tuple(_) | Type::Reference(_) => true,
        Type::Group(group) => cannot_be_an_option(&group.elem),
        Type::Paren(paren) => cannot_be_an_option(&paren.elem),
        _ => false,
    }
}

fn check_all_used(diagram: &Diagram, edges: &[Edge], errors: &mut Errors) {
    for node in &diagram.nodes {
        let is_source = matches!(node.kind, Kind::Input(_)) || node.kind.is_steady();
        if is_source && !edges.iter().any(|edge| edge.source.name == node.name) {
            errors.report(node.name.span(), format!("no wire starts at `{}`", node.name));
        }
    }
}

fn feeds_of(diagram: &Diagram, edges: &[Edge], errors: &mut Errors) -> BTreeMap<String, Feed> {
    let mut feeds = BTreeMap::new();
    for node in &diagram.nodes {
        let incoming: Vec<_> = edges.iter().filter(|edge| edge.destination.name == node.name).collect();
        let feed = match &node.kind {
            Kind::Input(_) | Kind::Constant(..) | Kind::Parameter(_) => continue,
            Kind::Function(function) => feed_of_function(node, function, &incoming),
            _ => feed_of(node, &incoming),
        };
        match feed {
            Ok(feed) => {
                feeds.insert(node.name.to_string(), feed);
            }
            Err(error) => errors.add(error),
        }
    }
    feeds
}

fn feed_of(node: &Node, incoming: &[&Edge]) -> syn::Result<Feed> {
    let name = &node.name;
    if let [only] = incoming
        && only.destination.members.is_empty()
    {
        return Ok(Feed::Whole((*only).clone()));
    }
    if incoming.is_empty() {
        if matches!(node.kind, Kind::Output(_)) {
            return Err(Error::new(name.span(), format!("no wire ends at the output `{name}`")));
        }
        return Ok(Feed::Nothing);
    }
    let mut named = Vec::new();
    let mut slots = Vec::new();
    for edge in incoming {
        match edge.destination.members.first() {
            Some(Member::Named(port)) => named.push((port.clone(), (*edge).clone())),
            Some(Member::Unnamed(slot)) => slots.push((slot.index, (*edge).clone())),
            None => {
                let message = format!("this wire brings all of the input of `{name}`, but another one ends there, too");
                return Err(Error::new(edge.span, message));
            }
        }
    }
    check_wired_once(name, &named)?;
    match (named.is_empty(), slots.is_empty()) {
        (false, true) => Ok(Feed::Named(named)),
        (true, false) => tuple_of(name, slots),
        _ => Err(Error::new(
            name.span(),
            format!("the ports of `{name}` have either names or numbers"),
        )),
    }
}

fn check_wired_once(name: &Ident, named: &[(Ident, Edge)]) -> syn::Result<()> {
    for (index, (port, edge)) in named.iter().enumerate() {
        if named.iter().take(index).any(|(earlier, _)| earlier == port) {
            return Err(Error::new(edge.span, format!("two wires end at `{name}.{port}`")));
        }
    }
    Ok(())
}

fn tuple_of(name: &Ident, mut slots: Vec<(u32, Edge)>) -> syn::Result<Feed> {
    slots.sort_by_key(|(slot, _)| *slot);
    for (expected, (slot, edge)) in (0_u32..).zip(&slots) {
        if *slot < expected {
            return Err(Error::new(edge.span, format!("two wires end at `{name}.{slot}`")));
        }
        if *slot > expected {
            return Err(Error::new(edge.span, format!("no wire ends at `{name}.{expected}`")));
        }
    }
    Ok(Feed::Tuple(slots.into_iter().map(|(_, edge)| edge).collect()))
}

/// The ports of a function are written in the diagram, so that a wrong one can be named here.
fn feed_of_function(node: &Node, function: &Function, incoming: &[&Edge]) -> syn::Result<Feed> {
    let feed = feed_of(node, incoming)?;
    let name = &node.name;
    let ports = &function.ports;
    match &feed {
        Feed::Whole(edge) if ports.is_empty() => Err(Error::new(edge.span, format!("`{name}` has no ports"))),
        Feed::Whole(edge) if ports.len() != 1 => {
            let message = format!("`{name}` has {} ports, so a wire has to name one", ports.len());
            Err(Error::new(edge.span, message))
        }
        Feed::Tuple(edges) => {
            let span = edges.first().map_or_else(|| name.span(), |edge| edge.span);
            Err(Error::new(span, format!("the ports of `{name}` have names")))
        }
        Feed::Named(named) => {
            if let Some((port, edge)) = named
                .iter()
                .find(|(port, _)| !ports.iter().any(|known| known.name == *port))
            {
                return Err(Error::new(
                    edge.destination.span(),
                    format!("`{name}` has no port `{port}`"),
                ));
            }
            check_all_wired(name, function, named)?;
            Ok(feed)
        }
        Feed::Nothing => check_all_wired(name, function, &[]).map(|()| feed),
        Feed::Whole(_) => Ok(feed),
    }
}

fn check_all_wired(name: &Ident, function: &Function, named: &[(Ident, Edge)]) -> syn::Result<()> {
    let open = function
        .ports
        .iter()
        .find(|port| !named.iter().any(|(wired, _)| *wired == port.name));
    open.map_or(Ok(()), |port| {
        Err(Error::new(
            port.name.span(),
            format!("no wire ends at `{name}.{}`", port.name),
        ))
    })
}

/// Whether the node needs its input before it has an output.
const fn passes_through(node: &Node) -> bool {
    matches!(node.kind, Kind::Block(_) | Kind::Function(_))
}

/// The nodes that have to run before `name`.
fn sources_of<'a>(diagram: &Diagram, edges: &'a [Edge], name: &Ident) -> Vec<&'a Ident> {
    let incoming = edges.iter().filter(|edge| edge.destination.name == *name);
    incoming
        .map(|edge| &edge.source.name)
        .filter(|source| diagram.find(source).is_some_and(passes_through))
        .collect()
}

fn order_of(diagram: &Diagram, edges: &[Edge], errors: &mut Errors) -> Vec<Ident> {
    let nodes = diagram.nodes.iter().filter(|node| passes_through(node));
    let mut waiting: Vec<&Ident> = nodes.map(|node| &node.name).collect();
    let mut order: Vec<Ident> = Vec::new();
    // The first one that can run is next, so what doesn't depend on each other runs in the order of the declarations.
    while let Some(next) = waiting.iter().position(|name| {
        sources_of(diagram, edges, name)
            .iter()
            .all(|source| order.contains(source))
    }) {
        order.push(waiting.remove(next).clone());
    }
    if let Some(first) = waiting.first() {
        errors.0.push(algebraic_loop(diagram, edges, &waiting, first));
    }
    order
}

/// Goes against the wires, among those that can't run, until it comes back to a block that it has seen.
fn algebraic_loop(diagram: &Diagram, edges: &[Edge], waiting: &[&Ident], first: &Ident) -> Problem {
    let mut way = vec![first.clone()];
    while let Some(current) = way.last() {
        let sources = sources_of(diagram, edges, current);
        let Some(source) = sources.into_iter().find(|source| waiting.contains(source)) else {
            break;
        };
        let seen = way.iter().position(|name| name == source);
        way.push(source.clone());
        if let Some(start) = seen {
            way.drain(..start);
            break;
        }
    }
    way.reverse();
    let names: Vec<_> = way.iter().map(ToString::to_string).collect();
    let span = way.last().map_or_else(Span::call_site, Ident::span);
    let message = format!(
        "algebraic loop: {}. Each needs the output of the one before in the same step. Put a `state` block in the \
         loop, such as `state previous: Delay<...>`",
        names.join(" -> ")
    );
    Problem {
        error: Error::new(span, message),
        around: way,
    }
}

#[cfg(test)]
mod tests {
    use super::{Schedule, inspect, schedule};
    use crate::syntax::Diagram;

    fn check(body: &str) -> syn::Result<Schedule> {
        let diagram: Diagram = syn::parse_str(&format!("pub struct Test {{ {body} }}"))?;
        schedule(&diagram)
    }

    fn errors(body: &str) -> Vec<String> {
        let Err(error) = check(body) else {
            panic!("this diagram has nothing wrong with it");
        };
        error.into_iter().map(|error| error.to_string()).collect()
    }

    const ENDS: &str = "input u: f64; output y: f64;";

    #[test]
    fn blocks_run_after_what_feeds_them() {
        let body = "block last: Gain; block first: Gain; wire u -> first -> last -> y;";
        let order = check(&format!("{ENDS} {body}")).unwrap().order;
        assert_eq!(order, ["first", "last"]);
    }

    #[test]
    fn an_algebraic_loop_is_named_in_the_direction_of_its_wires() {
        let body = "block a: Sum; block b: Gain; block c: Gain;
            wire u -> a.left; wire c -> a.right; wire a -> b -> c -> y;";
        let messages = errors(&format!("{ENDS} {body}"));
        assert_eq!(messages.len(), 1);
        assert!(
            messages[0].starts_with("algebraic loop: a -> b -> c -> a."),
            "{messages:?}"
        );
    }

    #[test]
    fn an_unfinished_diagram_still_has_the_wires_that_are_fine() {
        let diagram = syn::parse_str("struct Test { input u: f64; output y: f64; wire u -> y; wire u -> z; }").unwrap();
        let inspection = inspect(&diagram);
        assert_eq!(inspection.edges.len(), 1);
        assert_eq!(inspection.problems.len(), 1);
        assert!(!inspection.names_are_right);
        assert_eq!(inspection.problems[0].around.len(), 0);
    }

    #[test]
    fn a_loop_comes_with_its_nodes() {
        let diagram = syn::parse_str(
            "struct Test { output y: f64; block a: Gain; block b: Gain; wire a -> b -> a; wire b -> y; }",
        );
        let problems = inspect(&diagram.unwrap()).problems;
        assert_eq!(problems.len(), 1);
        assert_eq!(problems[0].around, ["a", "b", "a"]);
    }

    #[test]
    fn what_only_hangs_on_a_loop_is_not_named() {
        let body = "block after: Gain; block a: Sum; block b: Gain;
            wire u -> a.left; wire b -> a.right; wire a -> b -> after -> y;";
        let messages = errors(&format!("{ENDS} {body}"));
        assert!(messages[0].starts_with("algebraic loop: b -> a -> b."), "{messages:?}");
    }

    #[test]
    fn a_state_block_breaks_a_loop() {
        let body = "block a: Sum; state previous: Delay;
            wire u -> a.left; wire previous -> a.right; wire a -> previous; wire a -> y;";
        assert!(check(&format!("{ENDS} {body}")).is_ok());
    }

    #[test]
    fn a_block_that_feeds_itself_is_a_loop() {
        let body = "block a: Sum; wire u -> a.left; wire a -> a.right; wire a -> y;";
        let messages = errors(&format!("{ENDS} {body}"));
        assert!(messages[0].starts_with("algebraic loop: a -> a."), "{messages:?}");
    }

    #[test]
    fn a_change_of_rate_has_to_be_written_down() {
        let nodes = "rate slow = every 5; block outer: Gain @ slow; block inner: Gain;";
        let unwritten = errors(&format!("{ENDS} {nodes} wire u -> outer -> inner -> y;"));
        assert_eq!(
            unwritten,
            [
                "`u` runs every 1 and `outer` every 5 steps, so write `u -> sample -> outer`",
                "`outer` runs every 5 and `inner` every 1 steps, so write `outer -> hold -> inner`",
            ]
        );
        let written = format!("{ENDS} {nodes} wire u -> sample -> outer -> hold -> inner -> y;");
        assert!(check(&written).is_ok());
        let needless = format!("{ENDS} {nodes} wire u -> sample -> outer -> hold -> inner -> hold -> y;");
        assert_eq!(
            errors(&needless),
            ["`inner` runs every 1 and `y` every 1 steps, so there is no change of rate here"]
        );
    }

    #[test]
    fn all_wrong_names_are_reported_at_once() {
        let messages = errors(&format!("{ENDS} wire v -> y; wire u -> z;"));
        assert_eq!(
            messages,
            [
                "nothing in this diagram has the name `v`",
                "nothing in this diagram has the name `z`"
            ]
        );
    }

    #[test]
    fn open_ends_are_refused() {
        assert_eq!(
            errors(ENDS),
            ["no wire starts at `u`", "no wire ends at the output `y`"]
        );
    }

    #[test]
    fn a_port_takes_one_wire() {
        let body = "block a: Sum; wire u -> a.left; wire u -> a.left; wire a -> y;";
        assert_eq!(errors(&format!("{ENDS} {body}")), ["two wires end at `a.left`"]);
        let body = "block a: Sum; wire u -> a.0; wire u -> a.2; wire a -> y;";
        assert_eq!(errors(&format!("{ENDS} {body}")), ["no wire ends at `a.1`"]);
        assert_eq!(
            errors("input u: f64; output y: f64; wire u -> y; wire u -> y;").len(),
            1
        );
    }

    #[test]
    fn the_ports_of_a_function_are_checked_by_name() {
        let function = "function difference: subtract(left: f64, right: f64) -> f64; wire difference -> y;";
        let messages = errors(&format!("{ENDS} {function} wire u -> difference.left;"));
        assert_eq!(messages, ["no wire ends at `difference.right`"]);
        let messages = errors(&format!("{ENDS} {function} wire u -> difference.top;"));
        assert_eq!(messages, ["`difference` has no port `top`"]);
        let messages = errors(&format!("{ENDS} {function} wire u -> difference;"));
        assert_eq!(messages, ["`difference` has 2 ports, so a wire has to name one"]);
    }

    #[test]
    fn a_port_in_the_middle_of_a_wire_is_refused() {
        let body = "block a: Sum; wire u -> a.left -> y;";
        let messages = errors(&format!("{ENDS} {body}"));
        assert_eq!(
            messages,
            ["only the ends of a wire can name a port, so end this one at `a`"]
        );
    }

    #[test]
    fn a_change_of_rate_stands_between_two_nodes() {
        for wire in ["hold -> y", "u -> hold", "u -> hold -> sample -> y"] {
            let messages = errors(&format!("{ENDS} wire {wire};"));
            assert!(messages[0].ends_with("stands between two nodes"), "{messages:?}");
        }
    }

    #[test]
    fn a_measurement_can_be_kept_for_a_slower_rate_only() {
        let nodes = "rate slow = every 5; block a: Sum @ slow; block b: Sum;";
        let kept = format!("input u: Option<f64>; output y: f64; {nodes} wire u -> keep -> a -> hold -> b -> y;");
        assert_eq!(check(&kept).unwrap().order, ["a", "b"]);
        let backwards = format!("{ENDS} {nodes} wire u -> sample -> a -> keep -> b -> y;");
        let message = "`a` runs every 5 and `b` every 1 steps, so write `a -> hold -> b`";
        assert_eq!(errors(&backwards), [message]);
        let part = format!("{ENDS} {nodes} wire u -> b; wire b.fix -> keep -> a; wire a -> hold -> y;");
        assert!(errors(&part)[0].contains("`function`"));
    }

    /// What a block gives isn't written in the diagram, and a name could be an alias. These are up to the compiler.
    #[test]
    fn only_a_measurement_can_be_kept() {
        let kept = |signal: &str| {
            format!(
                "input u: {signal}; output y: f64; rate slow = every 5; block a: Sum @ slow; wire u -> keep -> a -> hold -> y;"
            )
        };
        for wrong in ["f64", "(f64)", "bool", "[f64; 3]", "(f64, f64)", "&'static str"] {
            let messages = errors(&kept(wrong));
            assert_eq!(messages.len(), 1, "{messages:?}");
            assert!(
                messages[0].starts_with("`keep` takes an `Option`, but `u`"),
                "{messages:?}"
            );
        }
        for right in ["Option<f64>", "core::option::Option<[f64; 3]>", "Fix"] {
            assert!(check(&kept(right)).is_ok(), "{right}");
        }
        let function = "rate slow = every 5; block b: Sum @ slow; function a: double(x: f64) -> f64;
            wire u -> a -> keep -> b -> hold -> y;";
        assert!(errors(&format!("{ENDS} {function}"))[0].contains("but `a` is always there, as f64"));
    }

    #[test]
    fn a_parameter_is_a_source_at_every_rate() {
        let body = "rate slow = every 5; parameter gain: f64; function scaled: scale(u: f64, gain: f64) -> f64 @ slow;
            wire u -> sample -> scaled.u; wire gain -> scaled.gain; wire scaled -> hold -> y;";
        assert!(check(&format!("{ENDS} {body}")).is_ok());
        assert_eq!(
            errors(&format!("{ENDS} parameter gain: f64; wire u -> gain; wire u -> y;")),
            ["a wire can't end at a parameter"]
        );
        assert_eq!(
            errors(&format!("{ENDS} parameter gain: f64; wire u -> y;")),
            ["no wire starts at `gain`"]
        );
    }

    #[test]
    fn a_rate_is_declared_once_and_used() {
        let body = "rate slow = every 2; rate slow = every 3; block a: Gain @ fast; wire u -> a -> y;";
        assert_eq!(
            errors(&format!("{ENDS} {body}")),
            [
                "nothing runs at the rate `slow`",
                "there are two rates with the name `slow`",
                "nothing runs at the rate `slow`",
                "there is no rate with the name `fast`",
            ]
        );
        assert_eq!(errors("rate slow = every 0;"), ["a rate is `every 1` step or slower"]);
    }

    #[test]
    fn names_with_a_meaning_are_refused() {
        assert_eq!(errors("input hold: f64; output y: f64; wire hold -> y;").len(), 2);
        assert_eq!(
            errors("input time_step: f64; output y: f64; wire time_step -> y;"),
            ["every step has a `time_step` already"]
        );
        assert_eq!(
            errors("input r#time_step: f64; output y: f64; wire r#time_step -> y;"),
            ["every step has a `time_step` already"]
        );
    }

    #[test]
    fn a_name_without_a_name_for_its_error_is_refused() {
        for name in ["_1", "__", "self_"] {
            let messages = errors(&format!("{ENDS} block {name}: Gain; wire u -> {name} -> y;"));
            let expected =
                format!("`{name}` gives no name for its error, so it needs a word that starts with a letter");
            assert_eq!(messages, [expected]);
        }
        // An input can't fail, and nor can a function without a `Result`.
        assert!(check("input _1: f64; output y: f64; wire _1 -> y;").is_ok());
        let function = |returned| format!("{ENDS} function _1: path(a: f64) -> {returned}; wire u -> _1 -> y;");
        assert!(check(&function("f64")).is_ok());
        assert_eq!(errors(&function("Result<f64, Refused>")).len(), 1);
    }

    #[test]
    fn a_name_whose_error_is_the_one_of_the_time_step_is_refused() {
        for name in ["TimeStep", "_time_step", "time__step"] {
            let messages = errors(&format!("{ENDS} state {name}: Delay; wire u -> {name} -> y;"));
            let expected = format!("the error of `{name}` would be `TimeStep`, which every diagram has already");
            assert_eq!(messages, [expected]);
        }
    }

    #[test]
    fn names_with_the_same_name_for_their_errors_are_refused() {
        for (first, second, variant) in [("a_b", "a__b", "AB"), ("_a", "a", "A")] {
            let body = format!("block {first}: Gain; block {second}: Gain; wire u -> {first} -> {second} -> y;");
            let expected = format!("the errors of `{first}` and `{second}` would both be `{variant}`");
            assert_eq!(errors(&format!("{ENDS} {body}")), [expected]);
        }
    }

    #[test]
    fn a_raw_name_is_the_same_as_the_plain_one() {
        let body = "block a: Gain; block r#a: Gain; wire u -> a -> r#a -> y;";
        assert_eq!(
            errors(&format!("{ENDS} {body}")),
            ["there are two nodes with the name `a`"]
        );
        let body = "rate slow = every 2; rate r#slow = every 2; block a: Gain @ slow; block b: Gain @ r#slow;
            wire u -> sample -> a -> b -> hold -> y;";
        assert_eq!(
            errors(&format!("{ENDS} {body}")),
            ["there are two rates with the name `r#slow`"]
        );
    }

    #[test]
    fn the_ports_of_a_function_have_names_of_their_own() {
        let body = "function f: path(a: f64, a: f64) -> f64; wire u -> f.a; wire f -> y;";
        assert_eq!(
            errors(&format!("{ENDS} {body}")),
            ["`f` has two ports with the name `a`"]
        );
    }

    #[test]
    fn a_function_without_ports_takes_no_wire() {
        let body = "function f: path() -> f64; wire u -> f; wire f -> y;";
        assert_eq!(errors(&format!("{ENDS} {body}")), ["`f` has no ports"]);
    }
}
