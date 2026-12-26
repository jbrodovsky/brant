//! The `diagram!` macro of the `brant-blocks` crate, whose documentation says how to use it.
//!
//! `brant-blocks-syntax` reads the declarations and wires, checks them, orders the blocks and draws the diagram as text.
//! Here, `codegen` writes the types and the `step` function. `generics` says which of them have which type parameters.

mod codegen;
mod generics;

use brant_blocks_syntax::{graph, syntax};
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
