//! The `diagram!` macro of the `brant-blocks` crate, whose documentation says how to use it.
//!
//! It works in four steps, one for each module:
//!
//! 1. `syntax` reads the declarations and wires.
//! 2. `graph` checks the wires and orders the blocks.
//! 3. `mermaid` draws the diagram as text.
//! 4. `codegen` writes the types and the `step` function. `generics` says which of them have which type parameters.

mod codegen;
mod generics;
mod graph;
mod mermaid;
mod syntax;

use proc_macro::TokenStream;

/// Wires blocks into a new type that is a block itself. See the documentation of `brant-blocks`.
#[proc_macro]
pub fn diagram(input: TokenStream) -> TokenStream {
    let diagram = syn::parse_macro_input!(input as syntax::Diagram);
    match graph::schedule(&diagram) {
        Ok(schedule) => codegen::emit(&diagram, &schedule).into(),
        Err(error) => error.into_compile_error().into(),
    }
}
