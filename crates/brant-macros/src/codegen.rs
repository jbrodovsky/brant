//! Writes the types of a diagram and its `step` function, which reads like code that a person would write: one line for
//! each block, in the order in which they run.
//!
//! The span of a wire goes onto the code that comes from it, so that the compiler points at the wire if its two ends
//! have different types.
//!
//! One lint is off, on the enum of the errors: it would ask for `Eq`, which the error of a block may not have. All others
//! are on, so that they still see the `constant` expressions, which are the user's own code.

use proc_macro2::{Span, TokenStream};
use quote::{ToTokens, format_ident, quote, quote_spanned};
use syn::{Attribute, Generics, Ident, Type};

use crate::generics;
use brant_diagram_syntax::graph::{Edge, Feed, Schedule};
use brant_diagram_syntax::mermaid;
use brant_diagram_syntax::syntax::{Diagram, Kind, Node, plain};

/// Writes all items of one diagram.
pub(crate) fn emit(diagram: &Diagram, schedule: &Schedule) -> TokenStream {
    let names = Names::new(diagram);
    let types = [
        diagram_struct(diagram, schedule, &names),
        blocks_struct(diagram, &names),
        ports_struct(diagram, &names, &names.input, &inputs(diagram), "input"),
        ports_struct(diagram, &names, &names.output, &outputs(diagram), "output"),
        signals_struct(diagram, &names),
        error_enum(diagram, &names),
        inherent_impl(diagram, schedule, &names),
        block_impl(diagram, schedule, &names),
        diagram_impl(diagram, schedule, &names),
    ];
    quote! { #(#types)* }
}

/// A type that comes from a diagram.
struct Generated {
    name: Ident,
    generics: Generics,
    /// The parameters that only its bounds name. A field or a variant that nobody sees has them.
    unused: Vec<Ident>,
}

impl Generated {
    /// The type with its parameters, such as `NameBlocks<L>`.
    fn with_parameters(&self) -> TokenStream {
        let name = &self.name;
        let (_, parameters, _) = self.generics.split_for_impl();
        quote! { #name #parameters }
    }

    /// The start of an `impl` for it, up to the brace. `of` is the trait.
    fn implementation(&self, of: &TokenStream) -> TokenStream {
        let name = self.with_parameters();
        let (parameters, _, clause) = self.generics.split_for_impl();
        quote! { impl #parameters #of for #name #clause }
    }

    /// Makes a struct or an enum `Copy` and `Debug`. A `derive` would also ask that of the type parameters.
    fn copy_and_debug(&self, debug: &TokenStream) -> TokenStream {
        let (clone, copy) = (
            self.implementation(&quote! { ::core::clone::Clone }),
            self.implementation(&quote! { ::core::marker::Copy }),
        );
        let debug_start = self.implementation(&quote! { ::core::fmt::Debug });
        quote! {
            #[automatically_derived]
            #clone {
                fn clone(&self) -> Self {
                    *self
                }
            }

            #[automatically_derived]
            #copy {}

            #[automatically_derived]
            #debug_start {
                fn fmt(&self, formatter: &mut ::core::fmt::Formatter<'_>) -> ::core::fmt::Result {
                    #debug
                }
            }
        }
    }

    fn is_generic(&self) -> bool {
        !self.generics.params.is_empty()
    }
}

/// The types that come from one diagram.
struct Names {
    diagram: Generated,
    blocks: Generated,
    input: Generated,
    output: Generated,
    signals: Generated,
    error: Generated,
}

impl Names {
    fn new(diagram: &Diagram) -> Self {
        let name = &diagram.name;
        let named = |suffix| format_ident!("{name}{suffix}");
        let written = |suffix, generics: &Generics, fields: Vec<(&Node, &Type)>| {
            let types: Vec<_> = fields.into_iter().map(|(_, field)| field).collect();
            Generated {
                name: named(suffix),
                generics: generics::of_fields(generics, &types),
                unused: Vec::new(),
            }
        };
        let made = |suffix, types: Vec<&Type>| {
            let (generics, unused) = generics::of_generated(&diagram.generics, &types);
            Generated {
                name: named(suffix),
                generics,
                unused,
            }
        };
        // Whoever puts the diagram into a type of their own would have to repeat its bounds there. So those after
        // `where` are only on what needs them.
        let without_where = generics::without_where(&diagram.generics);
        Self {
            diagram: Generated {
                name: name.clone(),
                generics: diagram.generics.clone(),
                unused: Vec::new(),
            },
            blocks: written("Blocks", &without_where, settings(diagram).collect()),
            input: written("Input", &diagram.generics, inputs(diagram)),
            output: written("Output", &diagram.generics, outputs(diagram)),
            signals: made("Signals", signal_nodes(diagram).map(written_type).collect()),
            error: made("Error", failing(diagram).map(|(node, ..)| error_type(node)).collect()),
        }
    }
}

impl Names {
    /// Whether the diagram can remember its last signals.
    ///
    /// The bounds after `where` aren't on the diagram, and without them the type of some signals can't be told.
    fn keeps_signals(&self) -> bool {
        let clause = self.signals.generics.where_clause.as_ref();
        clause.is_none_or(|clause| clause.predicates.is_empty())
    }
}

/// The type in the declaration of a node, from which the type of its signal comes.
const fn written_type(node: &Node) -> &Type {
    match &node.kind {
        Kind::Input(written)
        | Kind::Output(written)
        | Kind::Constant(written, _)
        | Kind::Parameter(written)
        | Kind::Block(written)
        | Kind::State(written) => written,
        Kind::Function(function) => &function.output,
    }
}

/// The type in the declaration of a node, from which the type of its error comes.
fn error_type(node: &Node) -> &Type {
    match &node.kind {
        Kind::Function(function) => function.error.as_ref().unwrap_or(&function.output),
        _ => written_type(node),
    }
}

/// What a type has in it for its parameters that no field uses.
fn stand_in(parameters: &[impl ToTokens]) -> TokenStream {
    quote! { ::core::marker::PhantomData<fn() -> (#(#parameters,)*)> }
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

/// The arrows with a `keep`, each with a number for its field.
fn kept(edges: &[Edge]) -> impl Iterator<Item = (usize, &Edge)> {
    edges.iter().filter(|edge| edge.is_kept()).enumerate()
}

fn kept_field(number: usize) -> Ident {
    format_ident!("kept_{number}", span = Span::call_site())
}

fn rate_field(name: &Ident) -> Ident {
    format_ident!("rate_{name}", span = Span::call_site())
}

/// The variant for the error of a node, in the enum of the diagram's errors. `graph` has checked these names.
fn variant(node: &Node) -> Option<Ident> {
    node.variant().map(|text| Ident::new(&text, node.name.span()))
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

fn diagram_struct(diagram: &Diagram, schedule: &Schedule, names: &Names) -> TokenStream {
    let (attributes, visibility) = (&diagram.attributes, &diagram.visibility);
    let (name, blocks) = (&names.diagram.name, names.blocks.with_parameters());
    let (parameters, _, _) = names.diagram.generics.split_for_impl();
    let rates = diagram.rates.iter().map(|rate| rate_field(&rate.name));
    let held = slow(diagram).map(|(node, _)| {
        let (field, signal) = (held(&node.name), signal_type(node));
        quote! { #field: ::core::option::Option<#signal> }
    });
    let kept = kept(&schedule.edges).filter_map(|(number, edge)| {
        let (field, signal) = (kept_field(number), signal_type(diagram.find(&edge.source.name)?));
        Some(quote_spanned! { edge.span => #field: ::brant::blocks::Keeper<#signal> })
    });
    let marker = marker(diagram).map(|marker| quote! { parameters: #marker, });
    let last_signals = names.keeps_signals().then(|| {
        let signals = names.signals.with_parameters();
        quote! { last_signals: ::brant::blocks::LastSignals<#signals>, }
    });
    quote! {
        #(#attributes)*
        #visibility struct #name #parameters {
            blocks: #blocks,
            #(#rates: ::brant::blocks::Rate,)*
            #(#held,)*
            #(#kept,)*
            #last_signals
            #marker
        }
    }
}

/// Stands for the type parameters in the diagram, since some may only be in its ports or its functions.
fn marker(diagram: &Diagram) -> Option<TokenStream> {
    let types = generics::types(&diagram.generics);
    (!types.is_empty()).then(|| stand_in(&types))
}

fn blocks_struct(diagram: &Diagram, names: &Names) -> TokenStream {
    let (visibility, blocks) = (&diagram.visibility, &names.blocks.name);
    let (parameters, _, _) = names.blocks.generics.split_for_impl();
    let derives = derives(diagram);
    let title = format!("The blocks and parameters of [`{}`].", names.diagram.name);
    let fields = settings(diagram).map(|(node, field)| {
        let name = &node.name;
        let word = if node.kind.is_steady() { "parameter" } else { "block" };
        let documentation = documentation(node, &format!("The {word} `{name}`."));
        quote! { #documentation pub #name: #field }
    });
    quote! {
        #[doc = #title]
        #(#derives)*
        #visibility struct #blocks #parameters { #(#fields,)* }
    }
}

/// The struct of the inputs or of the outputs. One alone needs none.
fn ports_struct(
    diagram: &Diagram,
    names: &Names,
    generated: &Generated,
    ports: &[(&Node, &Type)],
    direction: &str,
) -> TokenStream {
    if ports.len() < 2 {
        return TokenStream::new();
    }
    let title = format!("The {direction}s of [`{}`].", names.diagram.name);
    let fields = ports.iter().map(|(node, port)| {
        let name = &node.name;
        let documentation = documentation(node, &format!("The {direction} `{name}`."));
        (name, quote! { #documentation pub #name: #port })
    });
    struct_of_signals(diagram, generated, &title, fields.collect())
}

fn signals_struct(diagram: &Diagram, names: &Names) -> TokenStream {
    let title = format!("What was on the wires of [`{}`] in one step.", names.diagram.name);
    let fields = signal_nodes(diagram).map(|node| {
        let (name, signal) = (&node.name, signal_type(node));
        let documentation = format!("What came out of `{name}`.");
        (name, quote! { #[doc = #documentation] pub #name: #signal })
    });
    struct_of_signals(diagram, &names.signals, &title, fields.collect())
}

/// A struct that can be copied and printed. `fields` has the name of each and its declaration.
fn struct_of_signals(
    diagram: &Diagram,
    generated: &Generated,
    title: &str,
    fields: Vec<(&Ident, TokenStream)>,
) -> TokenStream {
    let (visibility, name) = (&diagram.visibility, &generated.name);
    let (parameters, _, clause) = generated.generics.split_for_impl();
    let (names, fields): (Vec<_>, Vec<_>) = fields.into_iter().unzip();
    let unused = (!generated.unused.is_empty()).then(|| {
        let stand_in = stand_in(&generated.unused);
        quote! { parameters: #stand_in, }
    });
    let (derives, implementations) = if generated.is_generic() {
        let title = name.to_string();
        let texts = names.iter().map(|field| plain(field));
        let debug = quote! {
            formatter.debug_struct(#title) #(.field(#texts, &self.#names))* .finish()
        };
        (TokenStream::new(), generated.copy_and_debug(&debug))
    } else {
        (quote! { #[derive(Debug, Clone, Copy)] }, TokenStream::new())
    };
    quote! {
        #[doc = #title]
        #derives
        #visibility struct #name #parameters #clause { #(#fields,)* #unused }

        #implementations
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
    let (visibility, error) = (&diagram.visibility, &names.error.name);
    let (parameters, _, clause) = names.error.generics.split_for_impl();
    let title = format!(
        "Why a step of [`{}`] failed, with the block or function that refused it.",
        names.diagram.name
    );
    let (mut variants, mut messages, mut sources) = (Vec::new(), Vec::new(), Vec::new());
    for (node, word, node_error) in failing(diagram) {
        let (name, variant) = (&node.name, variant(node));
        let documentation = format!("The {word} `{name}` failed.");
        let message = format!("{word} `{name}`: {{}}");
        variants.push(quote! { #[doc = #documentation] #variant(#node_error) });
        messages.push(quote! { Self::#variant(error) => ::core::write!(formatter, #message, error) });
        sources.push(quote! { Self::#variant(error) => ::core::option::Option::Some(error) });
    }
    let (derives, implementations) = error_traits(diagram, names);
    // Nobody can make this variant, so a `match` needs no arm for it.
    let unused = (!names.error.unused.is_empty()).then(|| {
        let stand_in = stand_in(&names.error.unused);
        quote! { #[doc(hidden)] __Parameters(::core::convert::Infallible, #stand_in), }
    });
    let impossible = impossible(names);
    let display = names.error.implementation(&quote! { ::core::fmt::Display });
    let source = names.error.implementation(&quote! { ::core::error::Error });
    quote! {
        #[doc = #title]
        #derives
        #visibility enum #error #parameters #clause {
            /// The time step is not finite and positive.
            TimeStep,
            #(#variants,)*
            #unused
        }

        #implementations

        #display {
            fn fmt(&self, formatter: &mut ::core::fmt::Formatter<'_>) -> ::core::fmt::Result {
                match self {
                    Self::TimeStep => formatter.write_str("the time step is not finite and positive"),
                    #(#messages,)*
                    #impossible
                }
            }
        }

        #source {
            fn source(&self) -> ::core::option::Option<&(dyn ::core::error::Error + 'static)> {
                match self {
                    Self::TimeStep => ::core::option::Option::None,
                    #(#sources,)*
                    #impossible
                }
            }
        }
    }
}

/// The arm for the variant that nobody can make. A `match` on a reference needs it.
fn impossible(names: &Names) -> Option<TokenStream> {
    let is_there = !names.error.unused.is_empty();
    is_there.then(|| quote! { Self::__Parameters(never, _) => match *never {}, })
}

/// How the enum of the errors can be copied, compared and printed: derived, or written out for one with type parameters.
fn error_traits(diagram: &Diagram, names: &Names) -> (TokenStream, TokenStream) {
    if !names.error.is_generic() {
        let derives = quote! {
            #[derive(Debug, Clone, Copy, PartialEq)]
            #[allow(clippy::derive_partial_eq_without_eq)]
        };
        return (derives, TokenStream::new());
    }
    let variants: Vec<_> = failing(diagram).filter_map(|(node, ..)| variant(node)).collect();
    let texts = variants.iter().map(ToString::to_string);
    let impossible = impossible(names);
    let copy_and_debug = names.error.copy_and_debug(&quote! {
        match self {
            Self::TimeStep => formatter.write_str("TimeStep"),
            #(Self::#variants(error) => formatter.debug_tuple(#texts).field(error).finish(),)*
            #impossible
        }
    });
    let different = (!variants.is_empty()).then(|| quote! { _ => false, });
    let equality = names.error.implementation(&quote! { ::core::cmp::PartialEq });
    let implementations = quote! {
        #copy_and_debug

        #[automatically_derived]
        #equality {
            fn eq(&self, other: &Self) -> bool {
                match (self, other) {
                    (Self::TimeStep, Self::TimeStep) => true,
                    #((Self::#variants(left), Self::#variants(right)) => left == right,)*
                    #different
                }
            }
        }
    };
    (TokenStream::new(), implementations)
}

/// The trait of a node. If its type doesn't have it, the error is at the name of the node.
fn block_trait(node: &Node) -> TokenStream {
    let span = node.name.span();
    if matches!(node.kind, Kind::State(_)) {
        quote_spanned! { span => ::brant::blocks::StateBlock }
    } else {
        quote_spanned! { span => ::brant::blocks::Block }
    }
}

/// `()`, the type of the only port, or the struct of all ports.
fn ports_type(generated: &Generated, ports: &[(&Node, &Type)]) -> TokenStream {
    match ports {
        [] => quote! { () },
        [(_, only)] => only.to_token_stream(),
        _ => generated.with_parameters(),
    }
}

fn inherent_impl(diagram: &Diagram, schedule: &Schedule, names: &Names) -> TokenStream {
    let name = names.diagram.with_parameters();
    let (parameters, _, clause) = names.diagram.generics.split_for_impl();
    let [blocks, signals, error] = [&names.blocks, &names.signals, &names.error].map(Generated::with_parameters);
    let visibility = &diagram.visibility;
    let input = ports_type(&names.input, &inputs(diagram));
    let output = ports_type(&names.output, &outputs(diagram));
    let picture = mermaid::draw(diagram, &schedule.edges);
    let rates = diagram.rates.iter().map(|rate| {
        let (field, every) = (rate_field(&rate.name), rate.every);
        quote! { #field: ::brant::blocks::Rate::every(#every) }
    });
    let held = slow(diagram).map(|(node, _)| held(&node.name));
    let kept = kept(&schedule.edges).map(|(number, _)| kept_field(number));
    let body = step_body(diagram, schedule, names);
    let marker = marker(diagram).map(|_| quote! { parameters: ::core::marker::PhantomData, });
    let last_signals = (names.keeps_signals()).then(|| quote! { last_signals: ::brant::blocks::LastSignals::new(), });
    quote! {
        impl #parameters #name #clause {
            /// The diagram as a flowchart in the language of Mermaid.
            #visibility const MERMAID: &'static str = #picture;

            /// Makes the diagram out of its blocks and parameters.
            #[must_use]
            #visibility const fn new(blocks: #blocks) -> Self {
                Self {
                    blocks,
                    #(#rates,)*
                    #(#held: ::core::option::Option::None,)*
                    #(#kept: ::brant::blocks::Keeper::new(),)*
                    #last_signals
                    #marker
                }
            }

            /// The blocks and parameters.
            #[must_use]
            #visibility const fn blocks(&self) -> &#blocks {
                &self.blocks
            }

            /// The blocks and parameters, to change them between two steps.
            #[must_use]
            #visibility const fn blocks_mut(&mut self) -> &mut #blocks {
                &mut self.blocks
            }

            /// Runs one step like [`step`](::brant::blocks::Block::step), and also returns what was on each wire, for
            /// a log or a test.
            ///
            /// # Errors
            ///
            /// Returns the error of the first block or function that fails. The blocks before it have made their step.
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

fn block_impl(diagram: &Diagram, schedule: &Schedule, names: &Names) -> TokenStream {
    let start = names.diagram.implementation(&quote! { ::brant::blocks::Block });
    let error = names.error.with_parameters();
    let input = ports_type(&names.input, &inputs(diagram));
    let output = ports_type(&names.output, &outputs(diagram));
    let resets = owned(diagram).map(|(node, block)| {
        let (field, block_trait) = (&node.name, block_trait(node));
        quote! { <#block as #block_trait>::reset(&mut self.blocks.#field); }
    });
    let rates = diagram.rates.iter().map(|rate| rate_field(&rate.name));
    let held = slow(diagram).map(|(node, _)| held(&node.name));
    let kept = kept(&schedule.edges).map(|(number, _)| kept_field(number));
    let last_signals =
        (names.keeps_signals()).then(|| quote! { self.last_signals = ::brant::blocks::LastSignals::new(); });
    quote! {
        #start {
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
                #(self.#kept = ::brant::blocks::Keeper::new();)*
                #last_signals
            }
        }
    }
}

/// What a viewer asks for: how the diagram is wired, and what was on its wires.
fn diagram_impl(diagram: &Diagram, schedule: &Schedule, names: &Names) -> TokenStream {
    let start = names.diagram.implementation(&quote! { ::brant::blocks::Diagram });
    let name = names.diagram.name.to_string();
    let rates = diagram.rates.iter().map(|rate| {
        let (name, every) = (plain(&rate.name), rate.every);
        quote! { ::brant::blocks::DrawnRate { name: #name, every: #every } }
    });
    let nodes = diagram.nodes.iter().map(drawn_node);
    let wires = schedule.edges.iter().map(|edge| {
        let (from, to) = (plain(&edge.source.name), plain(&edge.destination.name));
        let (part, port) = (edge.source.path(), edge.destination.path());
        let transition = optional(edge.transition.as_ref());
        quote! {
            ::brant::blocks::DrawnWire { from: #from, part: #part, to: #to, port: #port, transition: #transition }
        }
    });
    let (fields, texts): (Vec<_>, Vec<_>) = signal_nodes(diagram)
        .map(|node| (&node.name, plain(&node.name)))
        .unzip();
    let see = names.keeps_signals().then(|| {
        quote! {
            if let ::core::option::Option::Some(signals) = self.last_signals.get() {
                #(see(#texts, &signals.#fields);)*
            }
        }
    });
    let keeps_none = (!names.keeps_signals()).then(|| {
        quote! {
            fn keeps_signals(&self) -> bool {
                false
            }
        }
    });
    quote! {
        #start {
            fn drawing(&self) -> &'static ::brant::blocks::Drawing {
                const DRAWING: &::brant::blocks::Drawing = &::brant::blocks::Drawing {
                    name: #name,
                    rates: &[#(#rates,)*],
                    nodes: &[#(#nodes,)*],
                    wires: &[#(#wires,)*],
                };
                DRAWING
            }

            fn each_signal(&self, see: &mut dyn ::core::ops::FnMut(&'static str, &dyn ::core::fmt::Debug)) {
                #see
            }

            #keeps_none
        }
    }
}

fn drawn_node(node: &Node) -> TokenStream {
    let (kind, detail) = match &node.kind {
        Kind::Input(signal) => ("Input", mermaid::short(signal)),
        Kind::Output(signal) => ("Output", mermaid::short(signal)),
        Kind::Constant(_, value) => ("Constant", value.to_token_stream().to_string()),
        Kind::Parameter(parameter) => ("Parameter", mermaid::short(parameter)),
        Kind::Block(block) => ("Block", mermaid::short(block)),
        Kind::State(block) => ("State", mermaid::short(block)),
        Kind::Function(function) => {
            let segments = function.path.path.segments.iter();
            let words: Vec<_> = segments.map(|segment| plain(&segment.ident)).collect();
            ("Function", words.join("::"))
        }
    };
    let (name, kind) = (plain(&node.name), format_ident!("{kind}"));
    let rate = optional(node.rate.as_ref());
    quote! {
        ::brant::blocks::DrawnNode { name: #name, kind: ::brant::blocks::NodeKind::#kind, detail: #detail, rate: #rate }
    }
}

/// An `Option` with the name in it as text.
fn optional(name: Option<&Ident>) -> TokenStream {
    name.map(plain).map_or_else(
        || quote! { ::core::option::Option::None },
        |name| quote! { ::core::option::Option::Some(#name) },
    )
}

fn step_body(diagram: &Diagram, schedule: &Schedule, names: &Names) -> TokenStream {
    let (error, signals) = (&names.error.name, &names.signals.name);
    let bindings = [input_bindings(diagram), constant_bindings(diagram)];
    let rates = diagram.rates.iter().map(|rate| rate_bindings(&rate.name));
    let states = diagram.nodes.iter().filter_map(state_output);
    let order = schedule.order.iter().filter_map(|name| diagram.find(name));
    let steps = order.map(|node| run(diagram, node, schedule, error));
    let result = result(diagram, schedule, names);
    let updates = diagram
        .nodes
        .iter()
        .filter_map(|node| state_update(diagram, node, schedule, error));
    let advances = diagram.rates.iter().map(|rate| {
        let field = rate_field(&rate.name);
        quote! { self.#field.advance(time_step); }
    });
    let keepers = kept(&schedule.edges).map(|(number, edge)| {
        let (field, signal, is_new) = (kept_field(number), signal(&edge.source.name), is_new(diagram, edge));
        let has_run = is_due(diagram, &edge.destination.name);
        quote! { self.#field.advance(#signal, #is_new, #has_run, time_step); }
    });
    let logged = signal_nodes(diagram).map(|node| {
        let (name, signal) = (&node.name, signal(&node.name));
        quote! { #name: #signal }
    });
    let unused = (!names.signals.unused.is_empty()).then(|| quote! { parameters: ::core::marker::PhantomData, });
    let keep_signals = names
        .keeps_signals()
        .then(|| quote! { self.last_signals.set(&signals); });
    quote! {
        if !::brant::blocks::is_time_step(time_step) {
            return ::core::result::Result::Err(#error::TimeStep);
        }
        #(#bindings)*
        #(#rates)*
        #(#states)*
        #(#steps)*
        let output = #result;
        #(#updates)*
        #(#keepers)*
        #(#advances)*
        let signals = #signals { #(#logged,)* #unused };
        #keep_signals
        ::core::result::Result::Ok((output, signals))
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

/// Whether a node runs in this step.
fn is_due(diagram: &Diagram, name: &Ident) -> TokenStream {
    let rate = diagram.find(name).and_then(|node| node.rate.as_ref());
    rate.map_or_else(|| quote! { true }, |rate| due(rate).into_token_stream())
}

/// Whether the source of a wire ran in this step, and doesn't only repeat what it said before.
fn is_new(diagram: &Diagram, edge: &Edge) -> TokenStream {
    is_due(diagram, &edge.source.name)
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
    let value = quote! { <#block as ::brant::blocks::StateBlock>::output(&self.blocks.#name) };
    Some(at_its_rate(node, &value))
}

fn state_update(diagram: &Diagram, node: &Node, schedule: &Schedule, error: &Ident) -> Option<TokenStream> {
    let Kind::State(block) = &node.kind else {
        return None;
    };
    let (name, variant, time_step) = (&node.name, variant(node), time_step_of(node));
    let input = block_input(diagram, node, block, schedule);
    let update = quote! {
        <#block as ::brant::blocks::StateBlock>::update(&mut self.blocks.#name, #input, #time_step)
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
fn run(diagram: &Diagram, node: &Node, schedule: &Schedule, error: &Ident) -> TokenStream {
    let (name, time_step) = (&node.name, time_step_of(node));
    let value = match &node.kind {
        Kind::Function(function) => {
            let (path, output) = (&function.path, &function.output);
            let arguments = function_arguments(diagram, node, schedule);
            function.error.as_ref().map_or_else(
                || quote! { { let value: #output = #path(#(#arguments),*); value } },
                |function_error| {
                    let variant = variant(node);
                    quote! { {
                        let value: ::core::result::Result<#output, #function_error> = #path(#(#arguments),*);
                        value.map_err(#error::#variant)?
                    } }
                },
            )
        }
        Kind::Block(block) => {
            let (variant, input) = (variant(node), block_input(diagram, node, block, schedule));
            quote! {
                <#block as ::brant::blocks::Block>::step(&mut self.blocks.#name, #input, #time_step)
                    .map_err(#error::#variant)?
            }
        }
        // Nothing else is in the order.
        _ => return TokenStream::new(),
    };
    at_its_rate(node, &value)
}

/// The arguments of a function in the order of its ports, each with the span of its wire.
fn function_arguments(diagram: &Diagram, node: &Node, schedule: &Schedule) -> Vec<TokenStream> {
    let Kind::Function(function) = &node.kind else {
        return Vec::new();
    };
    match schedule.feeds.get(&node.name.to_string()) {
        Some(Feed::Whole(edge)) => {
            let port = function.ports.first();
            port.map(|port| typed(diagram, schedule, edge, &port.port_type))
                .into_iter()
                .collect()
        }
        Some(Feed::Named(named)) => {
            let ports = function.ports.iter();
            ports
                .filter_map(|port| {
                    let (_, edge) = named.iter().find(|(name, _)| *name == port.name)?;
                    Some(typed(diagram, schedule, edge, &port.port_type))
                })
                .collect()
        }
        _ => Vec::new(),
    }
}

/// The source of a wire, which must have this type.
fn typed(diagram: &Diagram, schedule: &Schedule, edge: &Edge, expected: &Type) -> TokenStream {
    let source = fed(diagram, schedule, edge);
    quote! { { let value: #expected = #source; value } }
}

/// What a wire brings to its destination.
fn fed(diagram: &Diagram, schedule: &Schedule, edge: &Edge) -> TokenStream {
    let source = source(edge);
    let number = kept(&schedule.edges).find(|(_, kept)| kept.ends_like(edge));
    let Some((number, _)) = number else {
        return source;
    };
    let (field, is_new) = (kept_field(number), is_new(diagram, edge));
    quote_spanned! { edge.span => self.#field.kept(#source, #is_new, time_step) }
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

fn block_input(diagram: &Diagram, node: &Node, block: &Type, schedule: &Schedule) -> TokenStream {
    let block_trait = block_trait(node);
    match schedule.feeds.get(&node.name.to_string()) {
        Some(Feed::Whole(edge)) => fed(diagram, schedule, edge),
        Some(Feed::Named(named)) => {
            let fields = named.iter().map(|(port, edge)| {
                let source = fed(diagram, schedule, edge);
                quote! { #port: #source }
            });
            // A missing port is reported at the name of the block.
            let ports = Ident::new("__Ports", node.name.span().resolved_at(Span::call_site()));
            let parameters = generics::of_alias(&diagram.generics, &[block]);
            let declared = generics::without_bounds(&parameters);
            let (_, given, _) = parameters.split_for_impl();
            let given = given.as_turbofish();
            quote! { {
                type #ports #declared = <#block as #block_trait>::Input;
                #ports #given { #(#fields,)* }
            } }
        }
        Some(Feed::Tuple(edges)) => {
            let elements = edges.iter().map(|edge| fed(diagram, schedule, edge));
            quote_spanned! { node.name.span() => (#(#elements,)*) }
        }
        Some(Feed::Nothing) | None => {
            quote_spanned! { node.name.span() => ::brant::blocks::unwired::<<#block as #block_trait>::Input>() }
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
            let name = &names.output.name;
            let fields = many.iter().map(|(node, _)| {
                let (field, value) = (&node.name, value(node));
                quote! { #field: #value }
            });
            quote! { #name { #(#fields,)* } }
        }
    }
}
