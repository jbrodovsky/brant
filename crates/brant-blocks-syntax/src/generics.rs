//! What the type parameters of a diagram can be.

use quote::ToTokens;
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

#[cfg(test)]
mod tests {
    use super::check;
    use syn::parse_quote;

    #[test]
    fn lifetimes_and_defaults_are_refused() {
        assert!(check(parse_quote!(<'a>)).is_err());
        assert!(check(parse_quote!(<L = f64>)).is_err());
        assert!(check(parse_quote!(<const N: usize = 3>)).is_err());
        assert!(check(parse_quote!(<L: Law, const N: usize>)).is_ok());
    }
}
