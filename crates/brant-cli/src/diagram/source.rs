//! Finds the diagrams in a Rust file.
//!
//! It only splits the file into tokens, and doesn't parse it. So the code around a diagram can be unfinished, as long as
//! every bracket is closed.

use std::collections::BTreeSet;

use brant_diagram_syntax::syntax::Diagram;
use proc_macro2::{Delimiter, Span, TokenStream, TokenTree};

use super::parts::{Item, ItemWord};
use super::{Problem, Severity};

/// The crates whose blocks `ports` knows.
const OPEN_CRATES: [&str; 3] = ["estimate", "orientate", "regulate"];
/// What of `brant` has such blocks: a module, and the crates that it passes on.
const PARTS_OF_BRANT: [&str; 4] = ["blocks", "orientate", "regulate", "strapdown"];

/// What is in a file.
#[derive(Default)]
pub(super) struct Source {
    pub(super) found: Vec<Found>,
    /// The types that the file defines, or takes from somewhere else than from the open crates.
    pub(super) own: BTreeSet<String>,
}

/// What stands between the braces of one `diagram!`.
pub(super) struct Found {
    start: Span,
    body: TokenStream,
    end: Span,
}

impl Source {
    /// Splits the `text` of a file. The problem is why that can't be done.
    pub(super) fn read(text: &str) -> Result<Self, Problem> {
        let tokens = text.parse::<TokenStream>().map_err(|error| {
            let message = "this can't be read as Rust from here on. Is a bracket or a quotation mark not closed?";
            Problem::new(error.span(), Severity::Mistake, message.into())
        })?;
        let mut source = Self::default();
        source.walk(tokens);
        Ok(source)
    }

    /// Looks at each token with the two before it.
    ///
    /// An import ends at its `;`, or at the first token that can't be in one, if it isn't finished yet.
    fn walk(&mut self, tokens: TokenStream) {
        let mut before = [None, None];
        let mut import: Option<Vec<String>> = None;
        for token in tokens {
            if import.is_some() && !can_be_in_import(before[1].as_ref(), &token) {
                self.take_import(import.take().unwrap_or_default());
            }
            match (&before, &token) {
                ([Some(name), Some(mark)], TokenTree::Group(group)) if is(name, "diagram") && is(mark, "!") => {
                    self.found.push(Found {
                        start: name.span(),
                        body: group.stream(),
                        end: group.span_close(),
                    });
                }
                ([_, Some(word)], TokenTree::Ident(name)) if is(word, "struct") || is(word, "enum") => {
                    self.own.insert(name.to_string());
                }
                (_, TokenTree::Group(group)) if import.is_none() => self.walk(group.stream()),
                _ => {}
            }
            // In `impl Sized + use<T>`, it is no import.
            if is(&token, "use") && !before[1].as_ref().is_some_and(|last| is(last, "+")) {
                import = Some(Vec::new());
            } else if let Some(names) = &mut import {
                names_in(token.clone().into(), names);
            }
            let [_, last] = before;
            before = [last, Some(token)];
        }
    }

    fn take_import(&mut self, names: Vec<String>) {
        let mut path = names.iter().map(String::as_str);
        let from_open_crate = match path.next() {
            Some("brant") => path.next().is_some_and(|part| PARTS_OF_BRANT.contains(&part)),
            Some(first) => OPEN_CRATES.contains(&first),
            None => false,
        };
        if !from_open_crate {
            self.own.extend(names);
        }
    }
}

/// Words that start something else than an import, or go on after one that isn't finished.
const OTHER_ITEMS: [&str; 16] = [
    "async", "const", "enum", "extern", "fn", "impl", "let", "mod", "pub", "static", "struct", "trait", "type",
    "union", "unsafe", "use",
];

fn can_be_in_import(before: Option<&TokenTree>, token: &TokenTree) -> bool {
    match token {
        TokenTree::Ident(name) => !OTHER_ITEMS.iter().any(|word| name == word),
        TokenTree::Punct(mark) => matches!(mark.as_char(), ':' | '*'),
        TokenTree::Group(_) => before.is_some_and(|last| is(last, ":") || is(last, "use")),
        TokenTree::Literal(_) => false,
    }
}

fn is(token: &TokenTree, text: &str) -> bool {
    match token {
        TokenTree::Ident(name) => name == text,
        TokenTree::Punct(mark) => text.chars().eq([mark.as_char()]),
        _ => false,
    }
}

/// All names in `tokens`, also in groups.
fn names_in(tokens: TokenStream, names: &mut Vec<String>) {
    for token in tokens {
        match token {
            TokenTree::Ident(name) => names.push(name.to_string()),
            TokenTree::Group(group) => names_in(group.stream(), names),
            _ => {}
        }
    }
}

/// One declaration or wire, from its `tokens` and the semicolon after them.
fn item_of(tokens: &[TokenTree], end: Span) -> Option<Item> {
    let documentation = tokens
        .chunks(2)
        .take_while(|pair| matches!(pair, [mark, _] if is(mark, "#")));
    let written = tokens.get(documentation.count().saturating_mul(2)..)?;
    let word = match written.first()? {
        word if is(word, "rate") => ItemWord::Rate,
        word if is(word, "wire") => ItemWord::Wire,
        _ => ItemWord::Node,
    };
    // `block`, a name and a colon. An `@` can't be in a type.
    let detail = written.get(3..).unwrap_or_default();
    let detail = detail.split(|token| is(token, "@")).next().unwrap_or_default();
    Some(Item {
        start: tokens.first()?.span(),
        detail: (
            detail.first().map_or(end, TokenTree::span),
            detail.last().map_or(end, TokenTree::span),
        ),
        end,
        word,
    })
}

impl Found {
    pub(super) fn parse(&self) -> syn::Result<Diagram> {
        syn::parse2(self.body.clone())
    }

    /// The brace at the start, all declarations and wires, and the brace at the end. `None` if there are no braces.
    pub(super) fn items(&self) -> Option<(Span, Vec<Item>, Span)> {
        let tokens = self.body.clone().into_iter();
        let braces = tokens.filter_map(|token| match token {
            TokenTree::Group(group) if group.delimiter() == Delimiter::Brace => Some(group),
            _ => None,
        });
        let group = braces.last()?;
        let mut items = Vec::new();
        let mut before = Vec::new();
        for token in group.stream() {
            if is(&token, ";") {
                items.extend(item_of(&before, token.span()));
                before.clear();
            } else {
                before.push(token);
            }
        }
        Some((group.span_open(), items, group.span_close()))
    }

    /// The line of the word `diagram`.
    pub(super) fn line(&self) -> usize {
        self.start.start().line
    }

    /// The word after `struct`, for a diagram that can't be parsed.
    pub(super) fn name(&self) -> String {
        let mut tokens = self.body.clone().into_iter().skip_while(|token| !is(token, "struct"));
        match (tokens.next(), tokens.next()) {
            (_, Some(TokenTree::Ident(name))) => name.to_string(),
            _ => String::new(),
        }
    }

    /// Where `span` is. An error at the end of all tokens has no place, and gets that of the last brace.
    pub(super) fn place(&self, span: Span) -> Span {
        if span.start() <= self.start.start() {
            self.end
        } else {
            span
        }
    }
}

#[cfg(test)]
mod tests {
    use super::Source;

    #[test]
    fn what_only_looks_like_an_import_hides_no_diagram() {
        let diagram = "mod inner { diagram! { struct A { block add: Sum<f64>; } } }";
        for before in [
            "fn one<T>() -> impl Sized + use<T> { 1 }",
            "use foo::bar",
            "use foo::",
            "use foo::{bar, baz}",
            "use",
        ] {
            let source = Source::read(&format!("{before}\n{diagram}")).ok().unwrap();
            assert_eq!(source.found.len(), 1, "{before}");
            assert!(!source.own.contains("Sum"), "{before}");
        }
        let source = Source::read("use foo::bar\nbrant::blocks::diagram! { struct A {} }")
            .ok()
            .unwrap();
        assert_eq!(source.found.len(), 1);
    }

    #[test]
    fn types_of_the_open_crates_are_not_the_files_own() {
        let source = Source::read(
            "use brant::blocks::elements::{Gain, Sum};\nuse crate::blocks::{Limit, deep::Relay};\nuse brant::Multirotor;\nstruct Switch;\n\
             mod inner { use my_blocks::Delay as Late; enum Pid { A } }",
        );
        let own = source.ok().unwrap().own;
        for name in ["Limit", "Relay", "Multirotor", "Switch", "Delay", "Late", "Pid"] {
            assert!(own.contains(name), "{name}");
        }
        for name in ["Gain", "Sum"] {
            assert!(!own.contains(name), "{name}");
        }
    }
}
