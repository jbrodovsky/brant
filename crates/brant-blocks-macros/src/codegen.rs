//! Writes the types of a diagram and its `step` function, which reads like code that a person would write: one line for
//! each block, in the order in which they run.
//!
//! The span of a wire goes onto the code that comes from it, so that the compiler points at the wire if its two ends
//! have different types.
//!
//! The written functions switch Clippy off for themselves: whoever uses the macro can't do anything about their style.

use proc_macro2::{Span, TokenStream};
use quote::{ToTokens, format_ident, quote, quote_spanned};
use syn::{Attribute, Ident, Type};

use crate::graph::{Edge, Feed, Schedule};
use crate::mermaid;
use crate::syntax::{Diagram, Kind, Node};

/// Writes all items of one diagram.
pub(crate) fn emit(diagram: &Diagram, schedule: &Schedule) -> TokenStream {
    let names = Names::new(diagram);
    let types = [
        diagram_struct(diagram, &names),
        blocks_struct(diagram, &names),
        ports_struct(diagram, &names, &names.input, &inputs(diagram), "input"),
        ports_struct(diagram, &names, &names.output, &outputs(diagram), "output"),
        signals_struct(diagram, &names),
        error_enum(diagram, &names),
        inherent_impl(diagram, schedule, &names),
        block_impl(diagram, &names),
    ];
    quote! { #(#types)* }
}

/// The names of the types that come from one diagram.
struct Names {
    diagram: Ident,
    blocks: Ident,
    input: Ident,
    output: Ident,
    signals: Ident,
    error: Ident,
}

impl Names {
    fn new(diagram: &Diagram) -> Self {
        let name = &diagram.name;
        Self {
            diagram: name.clone(),
            blocks: format_ident!("{name}Blocks"),
            input: format_ident!("{name}Input"),
            output: format_ident!("{name}Output"),
            signals: format_ident!("{name}Signals"),
            error: format_ident!("{name}Error"),
        }
    }
}

/// The fields of a diagram's blocks: the `block`s, the `state`s and the `parameter`s.
fn settings(diagram: &Diagram) -> impl Iterator<Item = (&Node, &Type)> {
    diagram.nodes.iter().filter_map(|node| match &node.kind {
        Kind::Block(field) | Kind::State(field) | Kind::Parameter(field) => Some((node, field)),
        _ => None,
    })
}

/// The `block`s and `state`s, which run and can be reset.
fn owned(diagram: &Diagram) -> impl Iterator<Item = (&Node, &Type)> {
    diagram.nodes.iter().filter_map(|node| match &node.kind {
        Kind::Block(block) | Kind::State(block) => Some((node, block)),
        _ => None,
    })
}

fn inputs(diagram: &Diagram) -> Vec<(&Node, &Type)> {
    let nodes = diagram.nodes.iter();
    nodes
        .filter_map(|node| match &node.kind {
            Kind::Input(port) => Some((node, port)),
            _ => None,
        })
        .collect()
}

fn outputs(diagram: &Diagram) -> Vec<(&Node, &Type)> {
    let nodes = diagram.nodes.iter();
    nodes
        .filter_map(|node| match &node.kind {
            Kind::Output(port) => Some((node, port)),
            _ => None,
        })
        .collect()
}

/// The nodes that run at a slower rate. The diagram keeps their last outputs.
fn slow(diagram: &Diagram) -> impl Iterator<Item = (&Node, &Ident)> {
    let nodes = diagram.nodes.iter();
    nodes.filter_map(|node| node.rate.as_ref().map(|rate| (node, rate)))
}

/// The type of what comes out of a node.
fn signal_type(node: &Node) -> TokenStream {
    match &node.kind {
        Kind::Input(signal) | Kind::Output(signal) | Kind::Constant(signal, _) | Kind::Parameter(signal) => {
            signal.to_token_stream()
        }
        Kind::Block(block) | Kind::State(block) => {
            let block_trait = block_trait(node);
            quote_spanned! { node.name.span() => <#block as #block_trait>::Output }
        }
        Kind::Function(function) => function.output.to_token_stream(),
    }
}

fn signal(name: &Ident) -> Ident {
    format_ident!("signal_{name}", span = Span::call_site())
}

fn held(name: &Ident) -> Ident {
    format_ident!("held_{name}", span = Span::call_site())
}

fn rate_field(name: &Ident) -> Ident {
    format_ident!("rate_{name}", span = Span::call_site())
}

/// `speed_loop` becomes `SpeedLoop`.
fn variant(name: &Ident) -> Ident {
    let mut text = String::new();
    for word in name.to_string().trim_start_matches("r#").split('_') {
        let mut letters = word.chars();
        text.extend(letters.next().into_iter().flat_map(char::to_uppercase));
        text.push_str(letters.as_str());
    }
    format_ident!("{text}", span = name.span())
}

/// What the declaration says about a node, or else `default`.
fn documentation(node: &Node, default: &str) -> TokenStream {
    let lines = &node.documentation;
    if lines.is_empty() {
        quote! { #[doc = #default] }
    } else {
        quote! { #(#lines)* }
    }
}

fn derives(diagram: &Diagram) -> impl Iterator<Item = &Attribute> {
    let attributes = diagram.attributes.iter();
    attributes.filter(|attribute| attribute.path().is_ident("derive"))
}

fn diagram_struct(diagram: &Diagram, names: &Names) -> TokenStream {
    let (attributes, visibility) = (&diagram.attributes, &diagram.visibility);
    let (name, blocks) = (&names.diagram, &names.blocks);
    let rates = diagram.rates.iter().map(|rate| rate_field(&rate.name));
    let held = slow(diagram).map(|(node, _)| {
        let (field, signal) = (held(&node.name), signal_type(node));
        quote! { #field: ::core::option::Option<#signal> }
    });
    quote! {
        #(#attributes)*
        #visibility struct #name {
            blocks: #blocks,
            #(#rates: ::brant_blocks::Rate,)*
            #(#held,)*
        }
    }
}

fn blocks_struct(diagram: &Diagram, names: &Names) -> TokenStream {
    let (visibility, blocks) = (&diagram.visibility, &names.blocks);
    let derives = derives(diagram);
    let title = format!("The blocks of [`{}`].", names.diagram);
    let fields = settings(diagram).map(|(node, field)| {
        let name = &node.name;
        let word = if node.kind.is_steady() { "parameter" } else { "block" };
        let documentation = documentation(node, &format!("The {word} `{name}`."));
        quote! { #documentation pub #name: #field }
    });
    quote! {
        #[doc = #title]
        #(#derives)*
        #visibility struct #blocks { #(#fields,)* }
    }
}

/// The struct of the inputs or of the outputs. One alone needs none.
fn ports_struct(
    diagram: &Diagram,
    names: &Names,
    name: &Ident,
    ports: &[(&Node, &Type)],
    direction: &str,
) -> TokenStream {
    if ports.len() < 2 {
        return TokenStream::new();
    }
    let visibility = &diagram.visibility;
    let title = format!("The {direction}s of [`{}`].", names.diagram);
    let fields = ports.iter().map(|(node, port)| {
        let name = &node.name;
        let documentation = documentation(node, &format!("The {direction} `{name}`."));
        quote! { #documentation pub #name: #port }
    });
    quote! {
        #[doc = #title]
        #[derive(Debug, Clone, Copy)]
        #visibility struct #name { #(#fields,)* }
    }
}

fn signals_struct(diagram: &Diagram, names: &Names) -> TokenStream {
    let (visibility, signals) = (&diagram.visibility, &names.signals);
    let title = format!("What was on the wires of [`{}`] in one step.", names.diagram);
    let fields = signal_nodes(diagram).map(|node| {
        let (name, signal) = (&node.name, signal_type(node));
        let documentation = format!("What came out of `{name}`.");
        quote! { #[doc = #documentation] pub #name: #signal }
    });
    quote! {
        #[doc = #title]
        #[derive(Debug, Clone, Copy)]
        #visibility struct #signals { #(#fields,)* }
    }
}

/// Everything that a wire can start at, except for what never changes.
fn signal_nodes(diagram: &Diagram) -> impl Iterator<Item = &Node> {
    let nodes = diagram.nodes.iter();
    nodes.filter(|node| !matches!(node.kind, Kind::Output(_)) && !node.kind.is_steady())
}

/// The nodes that can fail, what they are called, and their errors.
fn failing(diagram: &Diagram) -> impl Iterator<Item = (&Node, &'static str, TokenStream)> {
    diagram.nodes.iter().filter_map(|node| match &node.kind {
        Kind::Block(block) | Kind::State(block) => {
            let block_trait = block_trait(node);
            Some((node, "block", quote! { <#block as #block_trait>::Error }))
        }
        Kind::Function(function) => {
            let error = function.error.as_ref()?;
            Some((node, "function", error.to_token_stream()))
        }
        _ => None,
    })
}

fn error_enum(diagram: &Diagram, names: &Names) -> TokenStream {
    let (visibility, error) = (&diagram.visibility, &names.error);
    let title = format!(
        "Why a step of [`{}`] failed, with the block that refused it.",
        names.diagram
    );
    let (mut variants, mut messages, mut sources) = (Vec::new(), Vec::new(), Vec::new());
    for (node, word, node_error) in failing(diagram) {
        let (name, variant) = (&node.name, variant(&node.name));
        let documentation = format!("The {word} `{name}` failed.");
        let message = format!("{word} `{name}`: {{}}");
        variants.push(quote! { #[doc = #documentation] #variant(#node_error) });
        messages.push(quote! { Self::#variant(error) => ::core::write!(formatter, #message, error) });
        sources.push(quote! { Self::#variant(error) => ::core::option::Option::Some(error) });
    }
    quote! {
        #[doc = #title]
        #[derive(Debug, Clone, Copy, PartialEq)]
        #[allow(clippy::derive_partial_eq_without_eq)]
        #visibility enum #error {
            /// The time step is not finite and positive.
            TimeStep,
            #(#variants,)*
        }

        impl ::core::fmt::Display for #error {
            fn fmt(&self, formatter: &mut ::core::fmt::Formatter<'_>) -> ::core::fmt::Result {
                match self {
                    Self::TimeStep => formatter.write_str("the time step is not finite and positive"),
                    #(#messages,)*
                }
            }
        }

        impl ::core::error::Error for #error {
            fn source(&self) -> ::core::option::Option<&(dyn ::core::error::Error + 'static)> {
                match self {
                    Self::TimeStep => ::core::option::Option::None,
                    #(#sources,)*
                }
            }
        }
    }
}

/// The trait of a node. If its type doesn't have it, the error is at the name of the node.
fn block_trait(node: &Node) -> TokenStream {
    let span = node.name.span();
    if matches!(node.kind, Kind::State(_)) {
        quote_spanned! { span => ::brant_blocks::StateBlock }
    } else {
        quote_spanned! { span => ::brant_blocks::Block }
    }
}

/// `()`, the type of the only port, or the struct of all ports.
fn ports_type(name: &Ident, ports: &[(&Node, &Type)]) -> TokenStream {
    match ports {
        [] => quote! { () },
        [(_, only)] => only.to_token_stream(),
        _ => name.to_token_stream(),
    }
}

fn inherent_impl(diagram: &Diagram, schedule: &Schedule, names: &Names) -> TokenStream {
    let Names {
        diagram: name,
        blocks,
        signals,
        error,
        ..
    } = names;
    let visibility = &diagram.visibility;
    let input = ports_type(&names.input, &inputs(diagram));
    let output = ports_type(&names.output, &outputs(diagram));
    let picture = mermaid::draw(diagram, &schedule.edges);
    let rates = diagram.rates.iter().map(|rate| {
        let (field, every) = (rate_field(&rate.name), rate.every);
        quote! { #field: ::brant_blocks::Rate::every(#every) }
    });
    let held = slow(diagram).map(|(node, _)| held(&node.name));
    let body = step_body(diagram, schedule, names);
    quote! {
        #[allow(clippy::all, clippy::pedantic, clippy::nursery, dead_code)]
        impl #name {
            /// The diagram as a flowchart in the language of Mermaid.
            #visibility const MERMAID: &'static str = #picture;

            /// Makes the diagram out of its blocks.
            #[must_use]
            #visibility const fn new(blocks: #blocks) -> Self {
                Self {
                    blocks,
                    #(#rates,)*
                    #(#held: ::core::option::Option::None,)*
                }
            }

            /// The blocks.
            #[must_use]
            #visibility const fn blocks(&self) -> &#blocks {
                &self.blocks
            }

            /// The blocks, to change their settings between two steps.
            #[must_use]
            #visibility const fn blocks_mut(&mut self) -> &mut #blocks {
                &mut self.blocks
            }

            /// Runs one step like [`step`](::brant_blocks::Block::step), and also returns what was on each wire, for
            /// a log or a test.
            ///
            /// # Errors
            ///
            /// Returns the error of the first block that fails. The blocks before it have made their step.
            #[inline]
            #visibility fn step_with_signals(
                &mut self,
                input: #input,
                time_step: f64,
            ) -> ::core::result::Result<(#output, #signals), #error> {
                #body
            }
        }
    }
}

fn block_impl(diagram: &Diagram, names: &Names) -> TokenStream {
    let (name, error) = (&names.diagram, &names.error);
    let input = ports_type(&names.input, &inputs(diagram));
    let output = ports_type(&names.output, &outputs(diagram));
    let resets = owned(diagram).map(|(node, block)| {
        let (field, block_trait) = (&node.name, block_trait(node));
        quote! { <#block as #block_trait>::reset(&mut self.blocks.#field); }
    });
    let rates = diagram.rates.iter().map(|rate| rate_field(&rate.name));
    let held = slow(diagram).map(|(node, _)| held(&node.name));
    quote! {
        #[allow(clippy::all, clippy::pedantic, clippy::nursery)]
        impl ::brant_blocks::Block for #name {
            type Input = #input;
            type Output = #output;
            type Error = #error;

            #[inline]
            fn step(
                &mut self,
                input: Self::Input,
                time_step: f64,
            ) -> ::core::result::Result<Self::Output, Self::Error> {
                self.step_with_signals(input, time_step).map(|(output, _signals)| output)
            }

            fn reset(&mut self) {
                #(#resets)*
                #(self.#rates.reset();)*
                #(self.#held = ::core::option::Option::None;)*
            }
        }
    }
}

fn step_body(diagram: &Diagram, schedule: &Schedule, names: &Names) -> TokenStream {
    let (error, signals) = (&names.error, &names.signals);
    let bindings = [input_bindings(diagram), constant_bindings(diagram)];
    let rates = diagram.rates.iter().map(|rate| rate_bindings(&rate.name));
    let states = diagram.nodes.iter().filter_map(state_output);
    let order = schedule.order.iter().filter_map(|name| diagram.find(name));
    let steps = order.map(|node| run(node, schedule, error));
    let result = result(diagram, schedule, names);
    let updates = diagram
        .nodes
        .iter()
        .filter_map(|node| state_update(node, schedule, error));
    let advances = diagram.rates.iter().map(|rate| {
        let field = rate_field(&rate.name);
        quote! { self.#field.advance(time_step); }
    });
    let logged = signal_nodes(diagram).map(|node| {
        let (name, signal) = (&node.name, signal(&node.name));
        quote! { #name: #signal }
    });
    quote! {
        if !::brant_blocks::is_time_step(time_step) {
            return ::core::result::Result::Err(#error::TimeStep);
        }
        #(#bindings)*
        #(#rates)*
        #(#states)*
        #(#steps)*
        let output = #result;
        #(#updates)*
        #(#advances)*
        ::core::result::Result::Ok((output, #signals { #(#logged,)* }))
    }
}

fn input_bindings(diagram: &Diagram) -> TokenStream {
    let inputs = inputs(diagram);
    if let [(only, _)] = inputs.as_slice() {
        let signal = signal(&only.name);
        return quote! { let #signal = input; };
    }
    let bindings = inputs.iter().map(|(node, _)| {
        let (name, signal) = (&node.name, signal(&node.name));
        quote! { let #signal = input.#name; }
    });
    quote! { #(#bindings)* }
}

fn constant_bindings(diagram: &Diagram) -> TokenStream {
    let bindings = diagram.nodes.iter().filter_map(|node| match &node.kind {
        Kind::Constant(constant_type, value) => {
            let signal = signal(&node.name);
            Some(quote! { let #signal: #constant_type = #value; })
        }
        Kind::Parameter(parameter) => {
            let (name, signal) = (&node.name, signal(&node.name));
            Some(quote_spanned! { name.span() => let #signal: #parameter = self.blocks.#name; })
        }
        _ => None,
    });
    quote! { #(#bindings)* }
}

fn due(rate: &Ident) -> Ident {
    format_ident!("due_{rate}", span = Span::call_site())
}

fn time_step_of(node: &Node) -> Ident {
    node.rate
        .as_ref()
        .map_or_else(|| format_ident!("time_step"), |rate| format_ident!("time_step_{rate}"))
}

fn rate_bindings(rate: &Ident) -> TokenStream {
    let (field, due) = (rate_field(rate), due(rate));
    let time_step = format_ident!("time_step_{rate}");
    quote! {
        let #due = self.#field.is_due();
        let #time_step = self.#field.time_step(time_step);
    }
}

/// `value`, or for a node of a slower rate what it was when that rate was last due.
fn at_its_rate(node: &Node, value: &TokenStream) -> TokenStream {
    let signal = signal(&node.name);
    let Some(rate) = &node.rate else {
        return quote! { let #signal = #value; };
    };
    let (held, due) = (held(&node.name), due(rate));
    quote! {
        let #signal = match self.#held {
            ::core::option::Option::Some(last) if !#due => last,
            _ => {
                let new = #value;
                self.#held = ::core::option::Option::Some(new);
                new
            }
        };
    }
}

fn state_output(node: &Node) -> Option<TokenStream> {
    let Kind::State(block) = &node.kind else {
        return None;
    };
    let name = &node.name;
    let value = quote! { <#block as ::brant_blocks::StateBlock>::output(&self.blocks.#name) };
    Some(at_its_rate(node, &value))
}

fn state_update(node: &Node, schedule: &Schedule, error: &Ident) -> Option<TokenStream> {
    let Kind::State(block) = &node.kind else {
        return None;
    };
    let (name, variant, time_step) = (&node.name, variant(&node.name), time_step_of(node));
    let input = block_input(node, block, schedule);
    let update = quote! {
        <#block as ::brant_blocks::StateBlock>::update(&mut self.blocks.#name, #input, #time_step)
            .map_err(#error::#variant)?;
    };
    Some(node.rate.as_ref().map_or_else(
        || update.clone(),
        |rate| {
            let due = due(rate);
            quote! { if #due { #update } }
        },
    ))
}

/// The line of a `block` or a `function`.
fn run(node: &Node, schedule: &Schedule, error: &Ident) -> TokenStream {
    let (name, time_step) = (&node.name, time_step_of(node));
    let value = match &node.kind {
        Kind::Function(function) => {
            let (path, output) = (&function.path, &function.output);
            let arguments = function_arguments(node, schedule);
            function.error.as_ref().map_or_else(
                || quote! { { let value: #output = #path(#(#arguments),*); value } },
                |function_error| {
                    let variant = variant(name);
                    quote! { {
                        let value: ::core::result::Result<#output, #function_error> = #path(#(#arguments),*);
                        value.map_err(#error::#variant)?
                    } }
                },
            )
        }
        Kind::Block(block) => {
            let (variant, input) = (variant(name), block_input(node, block, schedule));
            quote! {
                <#block as ::brant_blocks::Block>::step(&mut self.blocks.#name, #input, #time_step)
                    .map_err(#error::#variant)?
            }
        }
        // Nothing else is in the order.
        _ => return TokenStream::new(),
    };
    at_its_rate(node, &value)
}

/// The arguments of a function in the order of its ports, each with the span of its wire.
fn function_arguments(node: &Node, schedule: &Schedule) -> Vec<TokenStream> {
    let Kind::Function(function) = &node.kind else {
        return Vec::new();
    };
    match schedule.feeds.get(&node.name.to_string()) {
        Some(Feed::Whole(edge)) => {
            let port = function.ports.first();
            port.map(|port| typed(edge, &port.port_type)).into_iter().collect()
        }
        Some(Feed::Named(named)) => {
            let ports = function.ports.iter();
            ports
                .filter_map(|port| {
                    let (_, edge) = named.iter().find(|(name, _)| *name == port.name)?;
                    Some(typed(edge, &port.port_type))
                })
                .collect()
        }
        _ => Vec::new(),
    }
}

/// The source of a wire, which must have this type.
fn typed(edge: &Edge, expected: &Type) -> TokenStream {
    let source = source(edge);
    quote! { { let value: #expected = #source; value } }
}

/// The source of a wire. An error in its type shows up at the wire.
fn source(edge: &Edge) -> TokenStream {
    let members = &edge.source.members;
    let signal = Ident::new(
        &signal(&edge.source.name).to_string(),
        edge.span.resolved_at(Span::call_site()),
    );
    quote_spanned! { edge.span => #signal #(.#members)* }
}

fn block_input(node: &Node, block: &Type, schedule: &Schedule) -> TokenStream {
    let block_trait = block_trait(node);
    match schedule.feeds.get(&node.name.to_string()) {
        Some(Feed::Whole(edge)) => source(edge),
        Some(Feed::Named(named)) => {
            let fields = named.iter().map(|(port, edge)| {
                let source = source(edge);
                quote! { #port: #source }
            });
            // A missing port is reported at the name of the block.
            let ports = Ident::new("__Ports", node.name.span().resolved_at(Span::call_site()));
            quote! { { type #ports = <#block as #block_trait>::Input; #ports { #(#fields,)* } } }
        }
        Some(Feed::Tuple(edges)) => {
            let elements = edges.iter().map(source);
            quote_spanned! { node.name.span() => (#(#elements,)*) }
        }
        Some(Feed::Nothing) | None => {
            quote_spanned! { node.name.span() => ::brant_blocks::unwired::<<#block as #block_trait>::Input>() }
        }
    }
}

fn result(diagram: &Diagram, schedule: &Schedule, names: &Names) -> TokenStream {
    let outputs = outputs(diagram);
    let value = |node: &Node| match schedule.feeds.get(&node.name.to_string()) {
        Some(Feed::Whole(edge)) => source(edge),
        // The checks let nothing else through for an output.
        _ => TokenStream::new(),
    };
    match outputs.as_slice() {
        [] => quote! { () },
        [(only, only_type)] => {
            let value = value(only);
            quote! { { let value: #only_type = #value; value } }
        }
        many => {
            let name = &names.output;
            let fields = many.iter().map(|(node, _)| {
                let (field, value) = (&node.name, value(node));
                quote! { #field: #value }
            });
            quote! { #name { #(#fields,)* } }
        }
    }
}
