//! What a diagram is written like: declarations of nodes and rates, and wires between the nodes.

use proc_macro2::Span;
use syn::ext::IdentExt;
use syn::parse::{Parse, ParseStream};
use syn::punctuated::Punctuated;
use syn::{
    Attribute, Error, Expr, ExprPath, GenericArgument, Generics, Ident, LitInt, Member, PathArguments, Token, Type,
    Visibility, braced, parenthesized,
};

use crate::generics;

mod keyword {
    syn::custom_keyword!(input);
    syn::custom_keyword!(output);
    syn::custom_keyword!(constant);
    syn::custom_keyword!(parameter);
    syn::custom_keyword!(block);
    syn::custom_keyword!(state);
    syn::custom_keyword!(function);
    syn::custom_keyword!(rate);
    syn::custom_keyword!(every);
    syn::custom_keyword!(wire);
}

/// The names that stand for a change of rate in a wire.
pub(crate) const TRANSITIONS: [&str; 3] = ["hold", "sample", "keep"];

/// All that is between the braces of `diagram!`.
#[derive(Debug, Clone)]
pub struct Diagram {
    /// The documentation and the derives above it.
    pub attributes: Vec<Attribute>,
    /// The visibility of all that is made from it.
    pub visibility: Visibility,
    /// What it is called.
    pub name: Ident,
    /// Its type parameters with all their bounds, also those after `where`.
    pub generics: Generics,
    /// The rates that are slower than the step.
    pub rates: Vec<Rate>,
    /// Everything that wires connect.
    pub nodes: Vec<Node>,
    /// The wires, as they are written.
    pub wires: Vec<Wire>,
}

/// `rate outer = every 5;`.
#[derive(Debug, Clone)]
pub struct Rate {
    /// The name that stands after an `@`.
    pub name: Ident,
    /// How many steps there are from one run to the next.
    pub every: u32,
}

/// Anything that a wire can start or end at.
#[derive(Debug, Clone)]
pub struct Node {
    /// The documentation above it.
    pub documentation: Vec<Attribute>,
    /// What wires call it.
    pub name: Ident,
    /// What it is.
    pub kind: Kind,
    /// The name after the `@`.
    pub rate: Option<Ident>,
}

impl Node {
    /// What the error of this node is called among the errors of the diagram: `speed_loop` becomes `SpeedLoop`.
    ///
    /// Not every name gives an identifier. `None` stands for a node that can't fail.
    pub fn variant(&self) -> Option<String> {
        let can_fail = match &self.kind {
            Kind::Block(_) | Kind::State(_) => true,
            Kind::Function(function) => function.error.is_some(),
            _ => false,
        };
        if !can_fail {
            return None;
        }
        let mut text = String::new();
        for word in plain(&self.name).split('_') {
            let mut letters = word.chars();
            text.extend(letters.next().into_iter().flat_map(char::to_uppercase));
            text.push_str(letters.as_str());
        }
        Some(text)
    }
}

/// A name without `r#`, which is how it goes into the names that the macro makes.
pub fn plain(name: &Ident) -> String {
    name.unraw().to_string()
}

/// What a node is.
#[derive(Debug, Clone)]
pub enum Kind {
    /// An input of the diagram.
    Input(Type),
    /// An output of the diagram.
    Output(Type),
    /// A value that is written in the diagram.
    Constant(Type, Box<Expr>),
    /// A setting that whoever makes the diagram gives.
    Parameter(Type),
    /// A block whose output depends on its input of the same step.
    Block(Type),
    /// A block whose output only depends on earlier steps, so that it can break a loop.
    State(Type),
    /// A function without a memory.
    Function(Function),
}

/// `heading_error(setpoint: f64, measurement: f64) -> f64`.
#[derive(Debug, Clone)]
pub struct Function {
    /// The function that is called.
    pub path: ExprPath,
    /// Its arguments, in their order.
    pub ports: Vec<Port>,
    /// What its wire carries: for a function that returns a `Result`, the value in it.
    pub output: Type,
    /// The error of a function that returns a `Result`.
    pub error: Option<Type>,
}

/// `setpoint: f64`.
#[derive(Debug, Clone)]
pub struct Port {
    /// What a wire calls it.
    pub name: Ident,
    /// What it takes.
    pub port_type: Type,
}

/// `wire a.field -> hold -> b.port;`, with at least two ends.
#[derive(Debug, Clone)]
pub struct Wire {
    /// The nodes that it goes through, with `hold`, `sample` and `keep` among them.
    pub chain: Vec<Endpoint>,
}

/// `name` or `name.member.member`.
#[derive(Debug, Clone)]
pub struct Endpoint {
    /// The node.
    pub name: Ident,
    /// The port, or the part of a signal.
    pub members: Vec<Member>,
}

impl Kind {
    /// Whether it is the same in every step, and so at every rate.
    pub const fn is_steady(&self) -> bool {
        matches!(self, Self::Constant(..) | Self::Parameter(_))
    }

    /// The type of what it puts on a wire, if the diagram says it. For a block, only the compiler knows.
    pub const fn signal(&self) -> Option<&Type> {
        match self {
            Self::Input(signal) | Self::Constant(signal, _) | Self::Parameter(signal) => Some(signal),
            Self::Function(function) => Some(&function.output),
            Self::Output(_) | Self::Block(_) | Self::State(_) => None,
        }
    }
}

impl Diagram {
    /// The node with this name.
    pub fn find(&self, name: &Ident) -> Option<&Node> {
        self.nodes.iter().find(|node| node.name == *name)
    }

    /// Every how many steps a node runs.
    pub fn period(&self, node: &Node) -> u32 {
        let rate = node.rate.as_ref();
        let rate = rate.and_then(|name| self.rates.iter().find(|rate| rate.name == *name));
        rate.map_or(1, |rate| rate.every)
    }
}

impl Endpoint {
    /// The port, or the part of a signal, as in `pose.heading`. Empty for all of it.
    pub fn path(&self) -> String {
        let names = self.members.iter().map(|member| match member {
            Member::Named(name) => name.to_string(),
            Member::Unnamed(slot) => slot.index.to_string(),
        });
        names.collect::<Vec<_>>().join(".")
    }

    /// Where to point if something is wrong with this end.
    pub fn span(&self) -> Span {
        let start = self.name.span();
        let end = self.members.last().map(syn::spanned::Spanned::span);
        end.and_then(|end| start.join(end)).unwrap_or(start)
    }
}

impl Parse for Diagram {
    fn parse(input: ParseStream<'_>) -> syn::Result<Self> {
        let attributes = input.call(Attribute::parse_outer)?;
        let visibility = input.parse()?;
        input.parse::<Token![struct]>()?;
        let name = input.parse()?;
        let mut parameters: Generics = input.parse()?;
        parameters.where_clause = input.parse()?;
        let generics = generics::check(parameters)?;
        let body;
        braced!(body in input);
        let mut diagram = Self {
            attributes,
            visibility,
            name,
            generics,
            rates: Vec::new(),
            nodes: Vec::new(),
            wires: Vec::new(),
        };
        while !body.is_empty() {
            diagram.parse_item(&body)?;
            body.parse::<Token![;]>()?;
        }
        Ok(diagram)
    }
}

impl Diagram {
    fn parse_item(&mut self, body: ParseStream<'_>) -> syn::Result<()> {
        let documentation = body.call(Attribute::parse_outer)?;
        if let Some(other) = documentation.iter().find(|attribute| !attribute.path().is_ident("doc")) {
            return Err(Error::new_spanned(other, "only documentation can stand here"));
        }
        let next = body.lookahead1();
        if next.peek(keyword::wire) {
            body.parse::<keyword::wire>()?;
            self.wires.push(body.parse()?);
        } else if next.peek(keyword::rate) {
            body.parse::<keyword::rate>()?;
            self.rates.push(body.parse()?);
        } else if next.peek(keyword::input)
            || next.peek(keyword::output)
            || next.peek(keyword::constant)
            || next.peek(keyword::parameter)
            || next.peek(keyword::block)
            || next.peek(keyword::state)
            || next.peek(keyword::function)
        {
            self.nodes.push(parse_node(documentation, body)?);
        } else {
            return Err(next.error());
        }
        Ok(())
    }
}

fn parse_node(documentation: Vec<Attribute>, body: ParseStream<'_>) -> syn::Result<Node> {
    let keyword: Ident = body.parse()?;
    let name = body.parse()?;
    body.parse::<Token![:]>()?;
    let kind = match keyword.to_string().as_str() {
        "input" => Kind::Input(body.parse()?),
        "output" => Kind::Output(body.parse()?),
        "constant" => parse_constant(body)?,
        "parameter" => Kind::Parameter(body.parse()?),
        "block" => Kind::Block(body.parse()?),
        "state" => Kind::State(body.parse()?),
        _ => Kind::Function(body.parse()?),
    };
    let rate = parse_rate_of_node(body, &kind)?;
    Ok(Node {
        documentation,
        name,
        kind,
        rate,
    })
}

fn parse_constant(body: ParseStream<'_>) -> syn::Result<Kind> {
    let constant_type = body.parse()?;
    body.parse::<Token![=]>()?;
    Ok(Kind::Constant(constant_type, Box::new(body.parse()?)))
}

fn parse_rate_of_node(body: ParseStream<'_>, kind: &Kind) -> syn::Result<Option<Ident>> {
    if !body.peek(Token![@]) {
        return Ok(None);
    }
    let at: Token![@] = body.parse()?;
    if matches!(kind, Kind::Block(_) | Kind::State(_) | Kind::Function(_)) {
        return body.parse().map(Some);
    }
    Err(Error::new_spanned(
        at,
        "only a `block`, a `state` or a `function` has a rate",
    ))
}

impl Parse for Rate {
    fn parse(input: ParseStream<'_>) -> syn::Result<Self> {
        let name = input.parse()?;
        input.parse::<Token![=]>()?;
        input.parse::<keyword::every>()?;
        let number: LitInt = input.parse()?;
        let every = number.base10_parse()?;
        if every == 0 {
            return Err(Error::new(number.span(), "a rate is `every 1` step or slower"));
        }
        Ok(Self { name, every })
    }
}

impl Parse for Function {
    fn parse(input: ParseStream<'_>) -> syn::Result<Self> {
        let path = input.parse()?;
        let ports;
        parenthesized!(ports in input);
        let ports = Punctuated::<Port, Token![,]>::parse_terminated(&ports)?;
        input.parse::<Token![->]>()?;
        let (output, error) = value_and_error(input.parse()?);
        Ok(Self {
            path,
            ports: ports.into_iter().collect(),
            output,
            error,
        })
    }
}

/// Takes `Result<T, E>` apart. Any other type is the value itself, and the function has no error. That includes an alias
/// with one or three arguments, and the type of a trait, such as `<T as Trait>::Result<A, B>`.
fn value_and_error(returned: Type) -> (Type, Option<Type>) {
    let Type::Path(path) = &returned else {
        return (returned, None);
    };
    let last = path.path.segments.last();
    let last = last.filter(|last| last.ident == "Result" && path.qself.is_none());
    let Some(PathArguments::AngleBracketed(arguments)) = last.map(|last| &last.arguments) else {
        return (returned, None);
    };
    let mut arguments = arguments.args.iter();
    match (arguments.next(), arguments.next(), arguments.next()) {
        (Some(GenericArgument::Type(value)), Some(GenericArgument::Type(error)), None) => {
            (value.clone(), Some(error.clone()))
        }
        _ => (returned, None),
    }
}

impl Parse for Port {
    fn parse(input: ParseStream<'_>) -> syn::Result<Self> {
        let name = input.parse()?;
        input.parse::<Token![:]>()?;
        Ok(Self {
            name,
            port_type: input.parse()?,
        })
    }
}

impl Parse for Wire {
    fn parse(input: ParseStream<'_>) -> syn::Result<Self> {
        let mut chain = vec![input.parse()?];
        input.parse::<Token![->]>()?;
        chain.push(input.parse()?);
        while input.peek(Token![->]) {
            input.parse::<Token![->]>()?;
            chain.push(input.parse()?);
        }
        Ok(Self { chain })
    }
}

impl Parse for Endpoint {
    fn parse(input: ParseStream<'_>) -> syn::Result<Self> {
        let name = input.parse()?;
        let mut members = Vec::new();
        while input.peek(Token![.]) {
            input.parse::<Token![.]>()?;
            members.push(input.parse()?);
        }
        Ok(Self { name, members })
    }
}

#[cfg(test)]
mod tests {
    use super::value_and_error;

    fn has_an_error(returned: &str) -> bool {
        value_and_error(syn::parse_str(returned).unwrap()).1.is_some()
    }

    #[test]
    fn only_a_result_with_a_value_and_an_error_is_taken_apart() {
        for returned in ["Result<f64, Refused>", "::core::result::Result<f64, Refused>"] {
            assert!(has_an_error(returned), "{returned}");
        }
        for returned in [
            "f64",
            "Result<f64>",
            "Result<f64, Refused, Extra>",
            "<Law as Guidance>::Result<f64, Refused>",
            "Pair<f64, Refused>",
        ] {
            assert!(!has_an_error(returned), "{returned}");
        }
    }
}
