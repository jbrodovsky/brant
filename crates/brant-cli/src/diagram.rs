//! Draws the block diagrams in a Rust file and checks their wires, without compiling it.
//!
//! [`Sheet::of`] does that once, and a [`Viewer`] shows the result in a browser again each time the file is saved. The
//! file can be unfinished: what can be drawn is, and all else is a [`Problem`].
//!
//! The macro `diagram!` reads and checks a diagram with the same code, so what is a mistake here doesn't compile either.
//! The other way round, only the compiler knows the types of the signals, and the ports of most blocks.

mod marks;
mod parts;
mod ports;
mod source;
mod viewer;

use std::collections::BTreeMap;
use std::fmt::Write;

use brant_diagram_syntax::{graph, mermaid, syntax};
use proc_macro2::Span;
use serde::Serialize;
use syn::{Attribute, Expr, Lit, Meta};

use marks::Finding;
pub use parts::{EndPart, LibraryBlock, NodePart, Parts, Place, RatePart, WirePart};
use ports::Inputs;
use source::{Found, Source};
pub use viewer::Viewer;

/// The diagrams of a file.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize)]
pub struct Sheet {
    /// Why the file can't be read, such as a brace that isn't closed. There are no diagrams then.
    pub problem: Option<Problem>,
    /// The diagrams in their order.
    pub diagrams: Vec<Drawing>,
    /// Blocks of `brant::blocks` that a diagram could have, too.
    pub library: Vec<LibraryBlock>,
}

/// One diagram.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Drawing {
    /// What it is called. Empty if it has no name yet.
    pub name: String,
    /// The line in which it starts, from 1 on.
    pub line: usize,
    /// The documentation above it.
    pub documentation: String,
    /// The picture as a flowchart of Mermaid, with the problems marked. `None` if it can't be drawn as it is written.
    pub mermaid: Option<String>,
    /// What is wrong with it, or may be.
    pub problems: Vec<Problem>,
    /// Where its declarations and wires stand in the file. `None` if they aren't written like some.
    pub parts: Option<Parts>,
}

/// Something that is wrong, or may be.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Problem {
    /// The line, from 1 on.
    pub line: usize,
    /// The column, from 1 on.
    pub column: usize,
    /// Whether it is wrong for sure.
    pub severity: Severity,
    /// What it is, in words.
    pub message: String,
    /// For a loop, the nodes that it goes through, with the first one again at the end. Otherwise empty.
    pub around: Vec<String>,
}

/// How sure it is that something is wrong.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum Severity {
    /// It compiles, or may do, but is it meant?
    Question,
    /// It doesn't compile.
    Mistake,
}

impl Problem {
    fn new(span: Span, severity: Severity, message: String) -> Self {
        let start = span.start();
        Self {
            line: start.line,
            column: start.column.saturating_add(1),
            severity,
            message,
            around: Vec::new(),
        }
    }
}

impl Sheet {
    /// Finds, checks and draws the diagrams in the text of a Rust file.
    pub fn of(text: &str) -> Self {
        let source = match Source::read(text) {
            Ok(source) => source,
            Err(problem) => return Self::unreadable(problem),
        };
        let parsed: Vec<_> = source.found.iter().map(Found::parse).collect();
        let known = ports::known(&source, parsed.iter().flatten());
        let drawings = source.found.iter().zip(&parsed).map(|(found, parsed)| match parsed {
            Ok(diagram) => Drawing {
                parts: parts::of(text, found, diagram, &known),
                ..drawing(found, diagram, &known)
            },
            Err(error) => undrawn(found, error),
        });
        Self {
            problem: None,
            diagrams: drawings.collect(),
            library: parts::library(),
        }
    }

    /// A file that can't be read.
    pub fn unreadable(problem: Problem) -> Self {
        Self {
            problem: Some(problem),
            diagrams: Vec::new(),
            library: parts::library(),
        }
    }

    /// All problems of the file and its diagrams.
    pub fn problems(&self) -> impl Iterator<Item = &Problem> {
        let in_diagrams = self.diagrams.iter().flat_map(|drawing| &drawing.problems);
        self.problem.iter().chain(in_diagrams)
    }

    /// Whether something doesn't compile for sure.
    pub fn has_mistakes(&self) -> bool {
        self.problems().any(|problem| problem.severity == Severity::Mistake)
    }

    /// What was found in the file with this name, as text for a terminal. An editor can jump to the places in it.
    pub fn report(&self, file: &str) -> String {
        let mut text = String::new();
        if self.problem.is_none() && self.diagrams.is_empty() {
            let _ = writeln!(text, "{file}: there is no `diagram!` in this file");
        }
        if let Some(problem) = &self.problem {
            line(&mut text, file, problem);
        }
        for drawing in &self.diagrams {
            let name = if drawing.name.is_empty() {
                "a diagram"
            } else {
                &drawing.name
            };
            let _ = writeln!(text, "{name}, line {}: {}", drawing.line, drawing.summary());
            for problem in &drawing.problems {
                line(&mut text, file, problem);
            }
        }
        text
    }
}

/// Writing to a `String` can't fail.
fn line(text: &mut String, file: &str, problem: &Problem) {
    let Problem {
        line, column, message, ..
    } = problem;
    let word = match problem.severity {
        Severity::Mistake => "mistake",
        Severity::Question => "question",
    };
    let _ = writeln!(text, "  {file}:{line}:{column}: {word}: {message}");
}

impl Drawing {
    /// How many problems it has, in words.
    fn summary(&self) -> String {
        let count = |severity| {
            self.problems
                .iter()
                .filter(|problem| problem.severity == severity)
                .count()
        };
        let words = |count, word| match count {
            0 => None,
            1 => Some(format!("1 {word}")),
            _ => Some(format!("{count} {word}s")),
        };
        let mistakes = words(count(Severity::Mistake), "mistake");
        let questions = words(count(Severity::Question), "question");
        let parts: Vec<_> = mistakes.into_iter().chain(questions).collect();
        if parts.is_empty() {
            "no mistakes in the wires".into()
        } else {
            parts.join(", ")
        }
    }
}

/// Checks and draws a diagram that could be parsed.
fn drawing(found: &Found, diagram: &syntax::Diagram, known: &BTreeMap<String, Inputs>) -> Drawing {
    let inspection = graph::inspect(diagram);
    let mut findings: Vec<_> = inspection.problems.into_iter().flat_map(Finding::of).collect();
    // A wire with a wrong name isn't among the edges, so the port at its other end would seem to be open.
    if inspection.names_are_right {
        findings.extend(ports::check(diagram, &inspection.edges, known));
    }
    let picture = (!diagram.nodes.is_empty()).then(|| {
        let marks = marks::of(diagram, &inspection.edges, &findings);
        mermaid::draw(diagram, &inspection.edges) + &marks
    });
    let mut problems: Vec<_> = findings.into_iter().map(Finding::into_problem).collect();
    problems.sort_by_key(|problem| (problem.line, problem.column));
    Drawing {
        name: syntax::plain(&diagram.name),
        line: found.line(),
        documentation: documentation(&diagram.attributes),
        mermaid: picture,
        problems,
        parts: None,
    }
}

/// A diagram that isn't written like one.
fn undrawn(found: &Found, error: &syn::Error) -> Drawing {
    let problems = error.clone().into_iter().map(|error| {
        let span = found.place(error.span());
        Problem::new(span, Severity::Mistake, error.to_string())
    });
    Drawing {
        name: found.name(),
        line: found.line(),
        documentation: String::new(),
        mermaid: None,
        problems: problems.collect(),
        parts: None,
    }
}

/// The text of the `///` lines.
fn documentation(attributes: &[Attribute]) -> String {
    let lines = attributes.iter().filter_map(|attribute| match &attribute.meta {
        Meta::NameValue(pair) if pair.path.is_ident("doc") => match &pair.value {
            Expr::Lit(literal) => match &literal.lit {
                Lit::Str(text) => Some(text.value().trim().to_owned()),
                _ => None,
            },
            _ => None,
        },
        _ => None,
    });
    lines.collect::<Vec<_>>().join("\n")
}

#[cfg(test)]
mod tests {
    use super::{Drawing, Severity, Sheet};

    /// The only diagram of a file with this body.
    fn draw(body: &str) -> Drawing {
        let text = format!("diagram! {{\npub struct Test {{\n{body}\n}}\n}}");
        let mut sheet = Sheet::of(&text);
        assert_eq!((sheet.diagrams.len(), &sheet.problem), (1, &None));
        sheet.diagrams.remove(0)
    }

    /// Where each problem is, how bad it is, and what it is.
    fn problems(drawing: &Drawing) -> Vec<(usize, usize, Severity, &str)> {
        let problems = drawing.problems.iter();
        problems
            .map(|problem| (problem.line, problem.column, problem.severity, problem.message.as_str()))
            .collect()
    }

    #[test]
    fn a_diagram_is_found_wherever_it_stands() {
        let sheet = Sheet::of(
            "/// Not one: diagram! { struct A {} }\nmod inner {\n    diagram! {\n        /// Doubles.\n        ///\n\
             \x20       /// Twice.\n        struct Double { input u: f64; output y: f64; wire u -> y; }\n    }\n}\n\
             brant::blocks::diagram! { struct Second { input u: f64; output y: f64; wire u -> y; } }",
        );
        let found: Vec<_> = sheet.diagrams.iter().map(|one| (one.name.as_str(), one.line)).collect();
        assert_eq!(found, [("Double", 3), ("Second", 10)]);
        assert_eq!(sheet.diagrams[0].documentation, "Doubles.\n\nTwice.");
        assert!(!sheet.has_mistakes());
        assert_eq!(
            sheet.report("a.rs"),
            "Double, line 3: no mistakes in the wires\nSecond, line 10: no mistakes in the wires\n"
        );
    }

    #[test]
    fn code_around_a_diagram_can_be_unfinished() {
        let sheet =
            Sheet::of("fn main( {} ) let = ; diagram! { struct A { input u: f64; output y: f64; wire u -> y; } }");
        assert_eq!(sheet.diagrams.len(), 1);
        assert!(!sheet.has_mistakes());
    }

    #[test]
    fn a_brace_that_is_not_closed_has_a_place() {
        let sheet = Sheet::of("fn main() {}\ndiagram! {\n    struct A { \n}\n");
        assert_eq!(sheet.diagrams.len(), 0);
        let problem = sheet.problem.unwrap();
        assert_eq!((problem.line, problem.severity), (2, Severity::Mistake));
    }

    #[test]
    fn a_line_that_is_not_finished_is_a_mistake_where_it_ends() {
        let drawing = draw("input u: f64;\nwire u -> ;");
        assert_eq!((drawing.name.as_str(), &drawing.mermaid), ("Test", &None));
        assert_eq!(problems(&drawing), [(4, 11, Severity::Mistake, "expected identifier")]);
        let sheet = Sheet::of("\n\ndiagram! {\n}");
        assert_eq!(
            (sheet.diagrams[0].name.as_str(), sheet.diagrams[0].problems[0].line),
            ("", 4)
        );
        // At the very start of a file, too.
        assert_eq!(Sheet::of("diagram! {\n}").diagrams[0].problems[0].line, 2);
    }

    #[test]
    fn a_wrong_name_is_a_mistake_and_the_rest_is_drawn() {
        let drawing = draw(
            "input u: f64;\noutput y: f64;\nblock error: Difference<f64>;\nwire u -> error.plus;\nwire eror -> y;",
        );
        let expected = (7, 6, Severity::Mistake, "nothing in this diagram has the name `eror`");
        assert_eq!(problems(&drawing), [expected]);
        assert!(drawing.mermaid.unwrap().contains("u_ -- \"plus\" --> error_\n"));
    }

    #[test]
    fn a_loop_is_marked_all_the_way_round() {
        let drawing = draw(
            "input u: f64; output y: f64; block a: Sum<f64>; block b: Gain<f64>;
            wire u -> a.left; wire a -> b -> a.right; wire b -> y;",
        );
        assert_eq!(drawing.problems[0].around.first(), drawing.problems[0].around.last());
        assert_eq!(drawing.problems[0].around.len(), 3);
        let picture = drawing.mermaid.unwrap();
        assert!(picture.contains("class a_,b_ mistake\n"), "{picture}");
        assert!(picture.contains("linkStyle 1,2 stroke:"), "{picture}");
    }

    #[test]
    fn a_wire_without_its_change_of_rate_is_marked() {
        let drawing = draw(
            "rate slow = every 5; input u: f64; output y: f64; block a: Gain<f64> @ slow;
            wire u -> a -> hold -> y;",
        );
        let picture = drawing.mermaid.unwrap();
        assert!(picture.contains("linkStyle 0 stroke:"), "{picture}");
        assert!(!picture.contains("class "), "{picture}");
    }

    #[test]
    fn what_is_only_odd_is_a_question() {
        let drawing = draw("input u: f64; output y: f64; block own: Mine; wire u -> y;");
        let severities: Vec<_> = drawing.problems.iter().map(|problem| problem.severity).collect();
        assert_eq!(severities, [Severity::Question; 2]);
        assert!(drawing.mermaid.unwrap().contains("class own_ question\n"));
    }
}
