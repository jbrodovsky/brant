//! Reads the sections of a config file whose errors need more than serde says by itself.

use std::fmt;
use std::marker::PhantomData;

use serde::de::value::MapAccessDeserializer;
use serde::de::{DeserializeSeed, Error as _, MapAccess, SeqAccess, Visitor};
use serde::{Deserialize, Deserializer};

/// Reads the section of a part, whose `kind` says which one it is. `read` reads it if it is written like this, with the
/// kind around the other keys: `{ line = { north_m = 100.0, east_m = 0.0 } }`.
///
/// Serde can read a section with its `kind` too, with `#[serde(tag = "kind")]`. But then the error for a wrong type
/// names no key, and a part without keys takes any.
pub(super) fn part_section<'de, D: Deserializer<'de>, P>(
    section: D,
    read: impl FnOnce(toml::Table) -> Result<P, toml::de::Error>,
) -> Result<P, D::Error> {
    let mut keys = section.deserialize_map(PartTable)?;
    let kind = match keys.remove("kind") {
        Some(toml::Value::String(kind)) => kind,
        Some(_) => return Err(D::Error::custom("`kind` must be a text in quotes")),
        None => return Err(D::Error::missing_field("kind")),
    };
    let part = toml::Table::from_iter([(kind, toml::Value::Table(keys))]);
    read(part).map_err(|error| D::Error::custom(error.to_string().trim_end()))
}

/// Reads a section into a [`toml::Table`], preserving TOML `date` values even when deserializing from a [`toml::Value`]
/// (whose `deserialize_any` otherwise turns datetimes into strings).
struct PartTable;

impl<'de> Visitor<'de> for PartTable {
    type Value = toml::Table;

    fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("a TOML table")
    }

    fn visit_map<A: MapAccess<'de>>(self, mut map: A) -> Result<Self::Value, A::Error> {
        let mut table = toml::Table::new();
        while let Some(key) = map.next_key::<String>()? {
            let value = if key == "date" {
                let datetime = map
                    .next_value::<toml::value::Datetime>()
                    .map_err(|error| A::Error::custom(format!("{error}\nin `date`")))?;
                toml::Value::Datetime(datetime)
            } else {
                map.next_value::<toml::Value>()?
            };
            table.insert(key, value);
        }
        Ok(table)
    }
}

/// Reads the sections with this `name`, of which there can be many: those of a leg are written `[[leg]]`. An error says in
/// which one it is, and that for `[leg]` says what to write.
pub(super) fn numbered_sections<'de, D: Deserializer<'de>, S: Deserialize<'de>>(
    sections: D,
    name: &'static str,
) -> Result<Vec<S>, D::Error> {
    sections.deserialize_seq(Sections {
        name,
        kind: PhantomData,
    })
}

/// Reads the sections with this `name` as [`numbered_sections`] does, or a single one that is written `[name]`.
pub(super) fn one_or_more_sections<'de, D: Deserializer<'de>, S: Deserialize<'de>>(
    sections: D,
    name: &'static str,
) -> Result<Vec<S>, D::Error> {
    sections.deserialize_any(OneOrMore(Sections {
        name,
        kind: PhantomData,
    }))
}

struct OneOrMore<S>(Sections<S>);

impl<'de, S: Deserialize<'de>> Visitor<'de> for OneOrMore<S> {
    type Value = Vec<S>;

    fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let name = self.0.name;
        write!(
            f,
            "a section: write `[{name}]`, or `[[{name}]]` above the keys of each of several"
        )
    }

    fn visit_map<A: MapAccess<'de>>(self, keys: A) -> Result<Self::Value, A::Error> {
        Ok(vec![S::deserialize(MapAccessDeserializer::new(keys))?])
    }

    fn visit_seq<A: SeqAccess<'de>>(self, sections: A) -> Result<Self::Value, A::Error> {
        self.0.visit_seq(sections)
    }
}

/// Reads all sections of one name.
struct Sections<S> {
    name: &'static str,
    kind: PhantomData<S>,
}

impl<'de, S: Deserialize<'de>> Visitor<'de> for Sections<S> {
    type Value = Vec<S>;

    fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let name = self.name;
        write!(
            f,
            "a list: write `[[{name}]]`, with two brackets, above the keys of each {name}"
        )
    }

    fn visit_seq<A: SeqAccess<'de>>(self, mut sections: A) -> Result<Self::Value, A::Error> {
        let mut read = Vec::new();
        while let Some(section) = sections.next_element_seed(Section {
            name: self.name,
            number: read.len().saturating_add(1),
            kind: self.kind,
        })? {
            read.push(section);
        }
        Ok(read)
    }
}

/// Reads the section with this number, counted from 1.
struct Section<S> {
    name: &'static str,
    number: usize,
    kind: PhantomData<S>,
}

impl<'de, S: Deserialize<'de>> DeserializeSeed<'de> for Section<S> {
    type Value = S;

    fn deserialize<D: Deserializer<'de>>(self, section: D) -> Result<S, D::Error> {
        section.deserialize_map(self)
    }
}

impl<'de, S: Deserialize<'de>> Visitor<'de> for Section<S> {
    type Value = S;

    fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "the keys of a {}", self.name)
    }

    // An error that comes from here is shown with the line of this section, and one from `deserialize` with that of the
    // first.
    fn visit_map<A: MapAccess<'de>>(self, keys: A) -> Result<S, A::Error> {
        S::deserialize(MapAccessDeserializer::new(keys))
            .map_err(|error| A::Error::custom(format!("`[[{}]]` number {}: {error}", self.name, self.number)))
    }
}

/// The names of all sections that the file of a `C` can have.
///
/// Serde hands them to whatever reads a struct, so a new section is in here by itself.
pub(super) fn names<'de, C: Deserialize<'de>>() -> &'static [&'static str] {
    C::deserialize(NamesOnly).map_or_else(|Names(names)| names, |_| &[])
}

/// Reads nothing. Its error has the names of the fields that it was asked for.
struct NamesOnly;

#[derive(Debug)]
struct Names(&'static [&'static str]);

impl fmt::Display for Names {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "the fields are {:?}", self.0)
    }
}

impl std::error::Error for Names {}

impl serde::de::Error for Names {
    fn custom<T: fmt::Display>(_: T) -> Self {
        Self(&[])
    }
}

impl<'de> Deserializer<'de> for NamesOnly {
    type Error = Names;

    fn deserialize_any<V: Visitor<'de>>(self, _: V) -> Result<V::Value, Names> {
        Err(Names(&[]))
    }

    fn deserialize_struct<V: Visitor<'de>>(
        self,
        _: &'static str,
        fields: &'static [&'static str],
        _: V,
    ) -> Result<V::Value, Names> {
        Err(Names(fields))
    }

    serde::forward_to_deserialize_any! {
        bool i8 i16 i32 i64 i128 u8 u16 u32 u64 u128 f32 f64 char str string bytes byte_buf option unit unit_struct
        newtype_struct seq tuple tuple_struct map enum identifier ignored_any
    }
}
