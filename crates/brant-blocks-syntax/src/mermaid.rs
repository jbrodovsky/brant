//! Draws a diagram as text in the language of Mermaid, which GitHub and many other tools show as a picture.

use std::fmt::Write;

use quote::ToTokens;
use syn::{GenericArgument, Ident, Member, PathArguments, Type};

use crate::graph::Edge;
use crate::syntax::{Diagram, Endpoint, Kind, Node, plain};

/// The picture of `diagram`, with the nodes of each slower rate in a box of their own.
///
/// The arrows are in the order of `edges`, by which `linkStyle` counts them. A node with a rate that isn't declared stands
/// outside of all boxes.
pub fn draw(diagram: &Diagram, edges: &[Edge]) -> String {
    let mut text = String::from("flowchart LR\n");
    let has_box = |node: &Node| diagram.rates.iter().any(|rate| node.rate.as_ref() == Some(&rate.name));
    for node in diagram.nodes.iter().filter(|node| !has_box(node)) {
        line(&mut text, "    ", &shape(node));
    }
    for (index, rate) in diagram.rates.iter().enumerate() {
        // An unfinished diagram can have two rates with the same name. Two boxes can't.
        if diagram
            .rates
            .iter()
            .take(index)
            .any(|earlier| earlier.name == rate.name)
        {
            continue;
        }
        line(
            &mut text,
            "    ",
            &format!(
                "subgraph rate_{0}[\"{0}: every {1} steps\"]",
                plain(&rate.name),
                rate.every
            ),
        );
        for node in diagram
            .nodes
            .iter()
            .filter(|node| node.rate.as_ref() == Some(&rate.name))
        {
            line(&mut text, "        ", &shape(node));
        }
        line(&mut text, "    ", "end");
    }
    for edge in edges {
        line(&mut text, "    ", &arrow(edge));
    }
    text
}

fn line(text: &mut String, indent: &str, content: &str) {
    // Writing to a `String` can't fail.
    let _ = writeln!(text, "{indent}{content}");
}

/// The name of a node for Mermaid. A few words, such as `end`, mean something there, and none ends like this.
pub fn identifier(name: &Ident) -> String {
    format!("{}_", plain(name))
}

fn shape(node: &Node) -> String {
    let (name, id) = (plain(&node.name), identifier(&node.name));
    match &node.kind {
        Kind::Input(_) | Kind::Output(_) => format!("{id}([\"{name}\"])"),
        Kind::Constant(_, value) => format!("{id}([\"{name} = {}\"])", escaped(&value.to_token_stream().to_string())),
        Kind::Parameter(parameter) => format!("{id}([\"{name}<br/><small>{}</small>\"])", escaped(&short(parameter))),
        Kind::Block(block) => format!("{id}[\"{name}<br/><small>{}</small>\"]", escaped(&short(block))),
        Kind::State(block) => format!("{id}[[\"{name}<br/><small>{}</small>\"]]", escaped(&short(block))),
        Kind::Function(_) => format!("{id}{{{{\"{name}\"}}}}"),
    }
}

fn arrow(edge: &Edge) -> String {
    let source = members(&edge.source);
    let destination = members(&edge.destination);
    let transition = edge.transition.as_ref().map(|word| format!("({word})"));
    let label: Vec<_> = [source, transition, destination].into_iter().flatten().collect();
    let (from, to) = (identifier(&edge.source.name), identifier(&edge.destination.name));
    if label.is_empty() {
        format!("{from} --> {to}")
    } else {
        format!("{from} -- \"{}\" --> {to}", label.join(" → "))
    }
}

fn members(end: &Endpoint) -> Option<String> {
    let names = end.members.iter().map(|member| match member {
        Member::Named(name) => name.to_string(),
        Member::Unnamed(slot) => slot.index.to_string(),
    });
    let names: Vec<_> = names.collect();
    (!names.is_empty()).then(|| names.join("."))
}

/// The type without the modules that it is in, nor the kind of number that it works with.
fn short(block: &Type) -> String {
    let Type::Path(path) = block else {
        return block.to_token_stream().to_string();
    };
    let Some(last) = path.path.segments.last() else {
        return String::new();
    };
    let name = last.ident.to_string();
    let PathArguments::AngleBracketed(arguments) = &last.arguments else {
        return name;
    };
    let arguments = arguments.args.iter().map(|argument| match argument {
        GenericArgument::Type(inner) => short(inner),
        other => other.to_token_stream().to_string(),
    });
    let arguments: Vec<_> = arguments.filter(|name| name != "f64" && name != "f32").collect();
    if arguments.is_empty() {
        name
    } else {
        format!("{name}<{}>", arguments.join(", "))
    }
}

fn escaped(text: &str) -> String {
    let text = text.replace('"', "#quot;").replace('<', "#lt;").replace('>', "#gt;");
    // Mermaid reads one line at a time, and a constant can have more.
    text.split_whitespace().collect::<Vec<_>>().join(" ")
}

#[cfg(test)]
mod tests {
    use super::draw;
    use crate::graph::schedule;
    use crate::syntax::Diagram;

    #[test]
    fn every_kind_of_node_and_wire_is_drawn() {
        let diagram: Diagram = syn::parse_str(
            "struct Test {
                rate slow = every 4;
                input pose: Pose;
                output command: f64;
                constant level: f64 = 1.5;
                parameter limits: Limits;
                block controller: regulate::pid::Pid<f64> @ slow;
                state previous: Delay<Wrapped<Pose>>;
                function add: sum(left: f64, right: f64) -> f64;
                wire pose.heading -> sample -> controller.measurement;
                wire level -> controller.setpoint;
                wire controller -> hold -> add.left;
                wire limits.upper -> add.right;
                wire add -> command;
                wire pose -> previous;
            }",
        )
        .unwrap();
        let schedule = schedule(&diagram).unwrap();
        let expected = r#"flowchart LR
    pose_(["pose"])
    command_(["command"])
    level_(["level = 1.5"])
    limits_(["limits<br/><small>Limits</small>"])
    previous_[["previous<br/><small>Delay#lt;Wrapped#lt;Pose#gt;#gt;</small>"]]
    add_{{"add"}}
    subgraph rate_slow["slow: every 4 steps"]
        controller_["controller<br/><small>Pid</small>"]
    end
    pose_ -- "heading → (sample) → measurement" --> controller_
    level_ -- "setpoint" --> controller_
    controller_ -- "(hold) → left" --> add_
    limits_ -- "upper → right" --> add_
    add_ --> command_
    pose_ --> previous_
"#;
        assert_eq!(draw(&diagram, &schedule.edges), expected);
    }

    #[test]
    fn a_constant_of_several_lines_and_a_rate_that_is_there_twice_can_be_drawn() {
        let diagram: Diagram = syn::parse_str(
            "struct Test { rate slow = every 2; rate slow = every 3; block a: Gain @ slow;
                constant text: &str = \"one\n  two\"; }",
        )
        .unwrap();
        let expected = r#"flowchart LR
    text_(["text = #quot;one two#quot;"])
    subgraph rate_slow["slow: every 2 steps"]
        a_["a<br/><small>Gain</small>"]
    end
"#;
        assert_eq!(draw(&diagram, &[]), expected);
    }

    #[test]
    fn a_node_whose_rate_is_not_declared_is_drawn() {
        let diagram: Diagram = syn::parse_str("struct Test { block a: Gain @ slow; }").unwrap();
        let expected = "flowchart LR\n    a_[\"a<br/><small>Gain</small>\"]\n";
        assert_eq!(draw(&diagram, &[]), expected);
    }
}
