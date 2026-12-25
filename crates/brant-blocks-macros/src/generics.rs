//! The type parameters of a diagram, and which of the types that it makes have which of them.
//!
//! A type may not have a parameter that it doesn't use. So each gets those that its fields name, and those that their
//! bounds name in turn.

use std::collections::BTreeSet;

use proc_macro2::{TokenStream, TokenTree};
use quote::{ToTokens, quote};
use syn::{Error, GenericParam, Generics, Ident, WhereClause, WherePredicate, parse_quote};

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

/// The parameters that a type with these `fields` has.
pub(crate) fn of_fields(all: &Generics, fields: &TokenStream) -> Generics {
    let mut used = names_in(fields.clone());
    loop {
        let more: Vec<_> = kept(all, &used).into_iter().flat_map(names_in).collect();
        let before = used.len();
        used.extend(more);
        if used.len() == before {
            break;
        }
    }
    let mut some = all.clone();
    some.params = all
        .params
        .iter()
        .filter(|parameter| used.contains(&name_of(parameter)))
        .cloned()
        .collect();
    if let Some(clause) = &mut some.where_clause {
        clause.predicates = std::mem::take(&mut clause.predicates)
            .into_iter()
            .filter(|predicate| is_about(all, predicate, &used))
            .collect();
    }
    some
}

/// What the parameters in `used` are declared with.
fn kept(all: &Generics, used: &BTreeSet<String>) -> Vec<TokenStream> {
    let parameters = all.params.iter().filter(|parameter| used.contains(&name_of(parameter)));
    let predicates = all.where_clause.iter().flat_map(|clause| &clause.predicates);
    let predicates = predicates.filter(|predicate| is_about(all, predicate, used));
    parameters
        .map(ToTokens::to_token_stream)
        .chain(predicates.map(ToTokens::to_token_stream))
        .collect()
}

/// Whether what a `where` bounds has only parameters that are in `used`.
fn is_about(all: &Generics, predicate: &WherePredicate, used: &BTreeSet<String>) -> bool {
    let bounded = match predicate {
        WherePredicate::Type(predicate) => predicate.bounded_ty.to_token_stream(),
        other => other.to_token_stream(),
    };
    let named = names_in(bounded);
    let mut parameters = all.params.iter().map(name_of).filter(|name| named.contains(name));
    parameters.all(|name| used.contains(&name))
}

fn name_of(parameter: &GenericParam) -> String {
    identifier(parameter).map_or_else(String::new, ToString::to_string)
}

const fn identifier(parameter: &GenericParam) -> Option<&Ident> {
    match parameter {
        GenericParam::Type(parameter) => Some(&parameter.ident),
        GenericParam::Const(parameter) => Some(&parameter.ident),
        GenericParam::Lifetime(_) => None,
    }
}

/// All identifiers in some code.
fn names_in(code: TokenStream) -> BTreeSet<String> {
    let mut names = BTreeSet::new();
    for token in code {
        match token {
            TokenTree::Ident(name) => {
                names.insert(name.to_string());
            }
            TokenTree::Group(group) => names.extend(names_in(group.stream())),
            TokenTree::Punct(_) | TokenTree::Literal(_) => {}
        }
    }
    names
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
    use super::{check, of_fields};
    use quote::{ToTokens, quote};
    use syn::{Generics, parse_quote};

    fn names(all: &Generics, fields: &proc_macro2::TokenStream) -> String {
        let some = of_fields(all, fields);
        let (_, names, _) = some.split_for_impl();
        names.to_token_stream().to_string().replace(' ', "")
    }

    #[test]
    fn a_type_has_the_parameters_that_its_fields_name() {
        let all = parse_quote!(<L: Law, V, const N: usize>);
        assert_eq!(names(&all, &quote! { a: f64 }), "");
        assert_eq!(names(&all, &quote! { a: Guide<L>, b: [f64; N] }), "<L,N>");
    }

    #[test]
    fn a_bound_brings_in_the_parameters_that_it_names() {
        let all = parse_quote!(<A: Law<V>, V, W>);
        assert_eq!(names(&all, &quote! { a: A }), "<A,V>");
        assert_eq!(names(&all, &quote! { v: V }), "<V>");
    }

    #[test]
    fn a_where_goes_with_what_it_bounds() {
        let mut all: Generics = parse_quote!(<A, V, W>);
        all.where_clause = Some(parse_quote!(where A: Law<V>, W: Copy));
        let some = of_fields(&all, &quote! { a: A });
        let (_, names, clause) = some.split_for_impl();
        assert_eq!(names.to_token_stream().to_string().replace(' ', ""), "<A,V>");
        assert_eq!(clause.to_token_stream().to_string(), "where A : Law < V >");
    }

    #[test]
    fn lifetimes_and_defaults_are_refused() {
        assert!(check(parse_quote!(<'a>)).is_err());
        assert!(check(parse_quote!(<L = f64>)).is_err());
        assert!(check(parse_quote!(<const N: usize = 3>)).is_err());
        assert!(check(parse_quote!(<L: Law, const N: usize>)).is_ok());
    }
}
