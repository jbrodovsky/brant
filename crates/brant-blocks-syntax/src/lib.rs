//! The language of the `diagram!` macro of `brant-blocks`, for all that reads it: the macro itself, and tools that show a
//! diagram without compiling it.
//!
//! [`syntax`] reads the declarations and wires, [`graph`] checks the wires and orders the blocks, and [`mermaid`] draws
//! the diagram as text. What only the compiler can know is not in here, such as the type of a signal.
//!
//! # Examples
//!
//! ```
//! use brant_blocks_syntax::syntax::Diagram;
//! use brant_blocks_syntax::{graph, mermaid};
//!
//! let text = "struct Double { input u: f64; output y: f64; block twice: Gain<f64>; wire u -> twice -> z; }";
//! let diagram: Diagram = syn::parse_str(text)?;
//! let inspection = graph::inspect(&diagram);
//! assert_eq!(inspection.problems[0].error.to_string(), "nothing in this diagram has the name `z`");
//! assert!(mermaid::draw(&diagram, &inspection.edges).starts_with("flowchart LR"));
//! # Ok::<(), syn::Error>(())
//! ```

mod generics;
pub mod graph;
pub mod mermaid;
pub mod syntax;
