//! The type parameters of a diagram, and which of the types that it makes have which of them.
//!
//! A type may not have a parameter that it doesn't use. So each gets those that its fields name, and what their bounds need.

use std::collections::BTreeSet;

use proc_macro2::TokenStream;
use quote::{ToTokens, quote};
use syn::punctuated::Punctuated;
use syn::visit::{self, Visit};
use syn::{
    Error, ExprPath, GenericArgument, GenericParam, Generics, Ident, Path, PathArguments, QSelf, Token, Type,
    TypeParamBound, TypePath, WhereClause, WherePredicate, parse_quote,
};

/// What stands after the colon in `S: Copy + Into<U>`.
type Bounds = Punctuated<TypeParamBound, Token![+]>;

/// Refuses what a diagram can't have, and makes every type `'static`, as the error of a block has to be.
///
/// That goes to the bounds of the type, which stand between the angle brackets or after `where`.
pub(crate) fn check(mut generics: Generics) -> syn::Result<Generics> {
    let mut unbounded = Vec::new();
    for parameter in &mut generics.params {
        match parameter {
            GenericParam::Lifetime(lifetime) => {
                let message = "a diagram owns its blocks, so it has no lifetimes";
                return Err(Error::new_spanned(lifetime, message));
            }
            GenericParam::Type(parameter) if parameter.default.is_some() => {
                return Err(Error::new_spanned(parameter, "a parameter of a diagram has no default"));
            }
            GenericParam::Const(parameter) if parameter.default.is_some() => {
                return Err(Error::new_spanned(parameter, "a parameter of a diagram has no default"));
            }
            GenericParam::Type(parameter) if parameter.bounds.is_empty() => unbounded.push(parameter.ident.clone()),
            GenericParam::Type(parameter) => parameter.bounds.push(parse_quote!('static)),
            GenericParam::Const(_) => {}
        }
    }
    for name in unbounded {
        make_static(generics.make_where_clause(), &name);
    }
    Ok(generics)
}

fn make_static(clause: &mut WhereClause, name: &Ident) {
    for predicate in &mut clause.predicates {
        if let WherePredicate::Type(predicate) = predicate
            && *name == predicate.bounded_ty.to_token_stream().to_string()
        {
            predicate.bounds.push(parse_quote!('static));
            return;
        }
    }
    clause.predicates.push(parse_quote!(#name: 'static));
}

/// The parameters without what stands after `where`.
pub(crate) fn without_where(generics: &Generics) -> Generics {
    let mut shorter = generics.clone();
    shorter.where_clause = None;
    shorter
}

/// The parameters that a type with fields of these `types` has, if a person writes its fields down.
///
/// Such a type can't have a parameter that it doesn't use, and no field that says so. So it goes without the bounds that
/// name another one: with `S: Copy + Into<U>`, a struct of an `S` has `S: Copy`.
pub(crate) fn of_fields(all: &Generics, types: &[&Type]) -> Generics {
    let mut used = Names::in_types(all, types);
    while used.extend(fixed_by_bounds(all, &used)) {}
    let mut some = with_names(all, &used);
    for parameter in &mut some.params {
        if let GenericParam::Type(parameter) = parameter {
            parameter.bounds = without_others(all, &parameter.bounds, &used);
        }
    }
    if let Some(clause) = &mut some.where_clause {
        for predicate in &mut clause.predicates {
            if let WherePredicate::Type(predicate) = predicate {
                predicate.bounds = without_others(all, &predicate.bounds, &used);
            }
        }
    }
    some
}

/// The parameters that a type which only the macro makes has, and those among them that its fields don't use.
///
/// Its fields have the associated types of blocks, so it keeps all bounds of its parameters, and all that these name.
pub(crate) fn of_generated(all: &Generics, types: &[&Type]) -> (Generics, Vec<Ident>) {
    let in_fields = Names::in_types(all, types);
    let mut used = in_fields.clone();
    while used.extend(named_by_bounds(all, &used)) {}
    let some = with_names(all, &used);
    let unused = some.type_params().map(|parameter| &parameter.ident);
    let unused = unused.filter(|name| !in_fields.has(name)).cloned().collect();
    (some, unused)
}

/// The parameters that these `types` name themselves, for an alias, which has no bounds.
pub(crate) fn of_alias(all: &Generics, types: &[&Type]) -> Generics {
    with_names(&without_where(all), &Names::in_types(all, types))
}

/// The names of some of the parameters of a diagram.
#[derive(Clone, Default)]
struct Names(BTreeSet<Ident>);

impl Names {
    fn in_types(all: &Generics, types: &[&Type]) -> Self {
        Self::found(all, |search| types.iter().for_each(|part| search.visit_type(part)))
    }

    fn in_bound(all: &Generics, bound: &TypeParamBound) -> Self {
        Self::found(all, |search| search.visit_type_param_bound(bound))
    }

    fn in_arguments(all: &Generics, arguments: &[&GenericArgument]) -> Self {
        Self::found(all, |search| {
            for argument in arguments {
                search.visit_generic_argument(argument);
            }
        })
    }

    fn found(all: &Generics, look: impl FnOnce(&mut Search<'_>)) -> Self {
        let mut search = Search {
            all,
            found: Self::default(),
        };
        look(&mut search);
        search.found
    }

    fn has(&self, name: &Ident) -> bool {
        self.0.contains(name)
    }

    fn has_all(&self, other: &Self) -> bool {
        other.0.is_subset(&self.0)
    }

    /// Takes in more names, and says whether one of them is new.
    fn extend(&mut self, more: Self) -> bool {
        let before = self.0.len();
        self.0.extend(more.0);
        self.0.len() > before
    }
}

/// Looks for the parameters where they stand for a type or a number.
///
/// Another name can be the same, such as that of the associated type in `<B as Block>::Output` or `Block<Output = f64>`.
struct Search<'a> {
    all: &'a Generics,
    found: Names,
}

impl Search<'_> {
    fn note(&mut self, qualified: Option<&QSelf>, path: &Path) {
        let first = path
            .segments
            .first()
            .filter(|_| qualified.is_none() && path.leading_colon.is_none());
        let Some(first) = first else { return };
        if self
            .all
            .params
            .iter()
            .any(|parameter| identifier(parameter) == Some(&first.ident))
        {
            self.found.0.insert(first.ident.clone());
        }
    }
}

impl<'ast> Visit<'ast> for Search<'_> {
    fn visit_type_path(&mut self, part: &'ast TypePath) {
        self.note(part.qself.as_ref(), &part.path);
        visit::visit_type_path(self, part);
    }

    fn visit_expr_path(&mut self, part: &'ast ExprPath) {
        self.note(part.qself.as_ref(), &part.path);
        visit::visit_expr_path(self, part);
    }
}

/// These parameters, with all their bounds, and what stands after `where` about them alone.
fn with_names(all: &Generics, used: &Names) -> Generics {
    let mut some = all.clone();
    some.params = all
        .params
        .iter()
        .filter(|parameter| identifier(parameter).is_some_and(|name| used.has(name)))
        .cloned()
        .collect();
    if let Some(clause) = &mut some.where_clause {
        let predicates = std::mem::take(&mut clause.predicates).into_iter();
        clause.predicates = predicates
            .filter(|predicate| bounds_of(all, predicate, used).is_some())
            .collect();
    }
    some
}

/// The bounds of a predicate, if it is about parameters that are `used`, and about at least one.
fn bounds_of<'a>(all: &Generics, predicate: &'a WherePredicate, used: &Names) -> Option<&'a Bounds> {
    let WherePredicate::Type(predicate) = predicate else {
        return None;
    };
    let about = Names::in_types(all, &[&predicate.bounded_ty]);
    (!about.0.is_empty() && used.has_all(&about)).then_some(&predicate.bounds)
}

/// All bounds of the parameters that are `used`, wherever they stand.
fn bounds<'a>(all: &'a Generics, used: &'a Names) -> impl Iterator<Item = &'a TypeParamBound> {
    let parameters = all.type_params().filter(|parameter| used.has(&parameter.ident));
    let predicates = all.where_clause.iter().flat_map(|clause| &clause.predicates);
    let predicates = predicates.filter_map(|predicate| bounds_of(all, predicate, used));
    parameters
        .map(|parameter| &parameter.bounds)
        .chain(predicates)
        .flatten()
}

fn named_by_bounds(all: &Generics, used: &Names) -> Names {
    let mut names = Names::default();
    for bound in bounds(all, used) {
        names.extend(Names::in_bound(all, bound));
    }
    names
}

/// The parameters that follow from the others, as `S` does from `B: Block<Output = S>`. The compiler takes them as used.
fn fixed_by_bounds(all: &Generics, used: &Names) -> Names {
    let mut names = Names::default();
    for bound in bounds(all, used) {
        let TypeParamBound::Trait(bound) = bound else { continue };
        let last = bound.path.segments.last().map(|last| &last.arguments);
        let Some(PathArguments::AngleBracketed(arguments)) = last else {
            continue;
        };
        let (fixed, given): (Vec<_>, Vec<_>) = arguments
            .args
            .iter()
            .partition(|argument| matches!(argument, GenericArgument::AssocType(_)));
        let given = Names::in_arguments(all, &given);
        if used.has_all(&given) {
            names.extend(Names::in_arguments(all, &fixed));
        }
    }
    names
}

fn without_others(all: &Generics, bounds: &Bounds, used: &Names) -> Bounds {
    let bounds = bounds.iter();
    bounds
        .filter(|bound| used.has_all(&Names::in_bound(all, bound)))
        .cloned()
        .collect()
}

const fn identifier(parameter: &GenericParam) -> Option<&Ident> {
    match parameter {
        GenericParam::Type(parameter) => Some(&parameter.ident),
        GenericParam::Const(parameter) => Some(&parameter.ident),
        GenericParam::Lifetime(_) => None,
    }
}

/// The parameters without their bounds, for an alias of a type: `<L, const N: usize>`.
pub(crate) fn without_bounds(generics: &Generics) -> TokenStream {
    if generics.params.is_empty() {
        return TokenStream::new();
    }
    let parameters = generics.params.iter().map(|parameter| match parameter {
        GenericParam::Type(parameter) => parameter.ident.to_token_stream(),
        other => other.to_token_stream(),
    });
    quote! { <#(#parameters),*> }
}

/// The names of the types among the parameters.
pub(crate) fn types(generics: &Generics) -> Vec<&Ident> {
    let types = generics.type_params();
    types.map(|parameter| &parameter.ident).collect()
}

#[cfg(test)]
mod tests {
    use super::{check, of_alias, of_fields, of_generated};
    use quote::ToTokens;
    use syn::{Generics, Type, parse_quote};

    /// The parameters and what stands after `where`, without spaces.
    fn text(generics: &Generics) -> (String, String) {
        let (declared, _, clause) = generics.split_for_impl();
        let text = |part: &dyn ToTokens| part.to_token_stream().to_string().replace(' ', "");
        (text(&declared), text(&clause))
    }

    fn all(parameters: Generics, clause: syn::WhereClause) -> Generics {
        Generics {
            where_clause: Some(clause),
            ..parameters
        }
    }

    #[test]
    fn a_type_has_the_parameters_that_its_fields_name() {
        let all: Generics = parse_quote!(<L: Law, V, const N: usize>);
        let types: [Type; 3] = [parse_quote!(f64), parse_quote!(Guide<L>), parse_quote!([f64; N])];
        assert_eq!(text(&of_fields(&all, &[&types[0]])).0, "");
        let all_types: Vec<_> = types.iter().collect();
        assert_eq!(text(&of_fields(&all, &all_types)).0, "<L:Law,constN:usize>");
    }

    #[test]
    fn a_type_that_a_person_makes_goes_without_the_bounds_that_name_others() {
        let all = all(
            parse_quote!(<A: Law<V> + Copy, S, V>),
            parse_quote!(where S: Copy + Into<V>),
        );
        let field: Type = parse_quote!(A);
        assert_eq!(text(&of_fields(&all, &[&field])), ("<A:Copy>".into(), String::new()));
        let field: Type = parse_quote!(S);
        assert_eq!(text(&of_fields(&all, &[&field])), ("<S>".into(), "whereS:Copy".into()));
    }

    #[test]
    fn a_parameter_that_follows_from_another_comes_with_it() {
        let field: Type = parse_quote!(B);
        let fixed = parse_quote!(<B: Block<Input = Ports<S>>, S>);
        assert_eq!(text(&of_fields(&fixed, &[&field])).0, "<B:Block<Input=Ports<S>>,S>");
        // This one also depends on the `V`, which nothing says.
        let open = parse_quote!(<B: Law<V, Input = S>, S, V>);
        assert_eq!(text(&of_fields(&open, &[&field])).0, "<B>");
    }

    #[test]
    fn a_type_that_the_macro_makes_keeps_all_bounds_and_says_what_it_does_not_use() {
        let all = all(
            parse_quote!(<A, V, W>),
            parse_quote!(where A: Law<V>, W: Copy, f64: From<W>),
        );
        let field: Type = parse_quote!(A);
        let (some, unused) = of_generated(&all, &[&field]);
        assert_eq!(text(&some), ("<A,V>".into(), "whereA:Law<V>".into()));
        assert_eq!(unused, ["V"]);
    }

    #[test]
    fn a_bound_on_another_type_belongs_to_no_field() {
        let all = all(parse_quote!(<S>), parse_quote!(where f64: From<S>));
        let field: Type = parse_quote!(f64);
        assert_eq!(text(&of_generated(&all, &[&field]).0), (String::new(), String::new()));
        assert_eq!(text(&of_fields(&all, &[&field])), (String::new(), String::new()));
    }

    #[test]
    fn the_name_of_an_associated_type_is_no_parameter() {
        let all: Generics = parse_quote!(<Output, Block, B: Block<Output = f64>>);
        let field: Type = parse_quote!(<B as Block>::Output);
        assert_eq!(text(&of_fields(&all, &[&field])).0, "<B:Block<Output=f64>>");
        assert_eq!(text(&of_alias(&all, &[&field])).0, "<B:Block<Output=f64>>");
    }

    #[test]
    fn an_alias_has_only_what_it_names() {
        let all: Generics = parse_quote!(<B: Block<Input = S>, S>);
        let block: Type = parse_quote!(Inhibited<B>);
        assert_eq!(text(&of_alias(&all, &[&block])).0, "<B:Block<Input=S>>");
    }

    #[test]
    fn lifetimes_and_defaults_are_refused() {
        assert!(check(parse_quote!(<'a>)).is_err());
        assert!(check(parse_quote!(<L = f64>)).is_err());
        assert!(check(parse_quote!(<const N: usize = 3>)).is_err());
        assert!(check(parse_quote!(<L: Law, const N: usize>)).is_ok());
    }
}
