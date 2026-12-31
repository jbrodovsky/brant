//! The numbers in a signal of any type.
//!
//! A diagram takes signals of any type that can be printed with `{:?}`, so that is all there is to read them by. Rust
//! prints a type that derives [`Debug`] as it is written, and the crates for units and matrices do much the same.
//! Whatever is printed in another way stays a text, since this is only for somebody who looks on.

use std::fmt::Debug;

use serde_json::{Map, Number, Value};

/// How deep a signal can have parts in its parts. No real one comes near it.
const DEEPEST: usize = 32;

/// What is in `signal`: its fields by their names, and its numbers without their units.
///
/// The name of a type is left out, but for a variant without fields, which is a text. `None` is `null`, and so that a
/// number is always one that JSON knows, infinity and NaN are texts.
pub(super) fn value_of(signal: &dyn Debug) -> Value {
    let text = format!("{signal:?}");
    let mut rest = Rest(&text);
    match rest.value(0) {
        Some(value) if rest.0.trim().is_empty() => value,
        _ => Value::String(text),
    }
}

/// What hasn't been read yet.
struct Rest<'a>(&'a str);

impl<'a> Rest<'a> {
    fn value(&mut self, depth: usize) -> Option<Value> {
        if depth > DEEPEST {
            return None;
        }
        self.0 = self.0.trim_start();
        let first = self.0.chars().next()?;
        let value = match first {
            '[' | '(' => self.list(depth)?,
            '"' => return self.quoted(),
            _ => {
                let word = self.word();
                match self.0.chars().next() {
                    _ if word.is_empty() => return None,
                    Some('(') => sole(self.list(depth)?),
                    _ if self.0.starts_with(" {") => self.fields(depth)?,
                    _ => plain(word),
                }
            }
        };
        self.unit();
        Some(value)
    }

    /// A name, or a number with its sign.
    fn word(&mut self) -> &'a str {
        let is_in_word = |letter: char| letter.is_alphanumeric() || "_.+-:".contains(letter);
        let end = self.0.find(|letter| !is_in_word(letter)).unwrap_or(self.0.len());
        let (word, rest) = self.0.split_at(end);
        self.0 = rest;
        word
    }

    /// Passes over what stands behind a number or a vector, such as ` m^1 s^-1`.
    fn unit(&mut self) {
        let is_in_unit = |letter: char| letter.is_alphanumeric() || " ^-/·²³".contains(letter);
        let end = self.0.find(|letter| !is_in_unit(letter)).unwrap_or(self.0.len());
        self.0 = self.0.get(end..).unwrap_or_default();
    }

    fn take(&mut self, expected: char) -> Option<()> {
        self.0 = self.0.trim_start().strip_prefix(expected)?;
        Some(())
    }

    /// `[1.0, 2.0]` or `(1.0, 2.0)`.
    fn list(&mut self, depth: usize) -> Option<Value> {
        let close = if self.0.starts_with('[') { ']' } else { ')' };
        self.0 = self.0.get(1..)?;
        let mut items = Vec::new();
        while self.take(close).is_none() {
            items.push(self.value(depth.saturating_add(1))?);
            if self.take(',').is_none() {
                self.take(close)?;
                break;
            }
        }
        // `nalgebra` prints a vector as a matrix with one column.
        Some(match items.as_mut_slice() {
            [Value::Array(column)] if close == ']' => Value::Array(std::mem::take(column)),
            _ => Value::Array(items),
        })
    }

    /// `{ north: 1.0, east: 2.0 }`.
    fn fields(&mut self, depth: usize) -> Option<Value> {
        self.take('{')?;
        let mut fields = Map::new();
        while self.take('}').is_none() {
            // This is how a type says that it doesn't show everything.
            if let Some(rest) = self.0.trim_start().strip_prefix("..") {
                self.0 = rest;
                continue;
            }
            let (name, rest) = self.0.split_once(": ")?;
            self.0 = rest;
            fields.insert(name.trim().to_owned(), self.value(depth.saturating_add(1))?);
            if self.take(',').is_none() {
                self.take('}')?;
                break;
            }
        }
        Some(Value::Object(fields))
    }

    /// A text with what Rust escapes in it, which is what JSON does but for rare letters.
    fn quoted(&mut self) -> Option<Value> {
        let mut texts = serde_json::Deserializer::from_str(self.0).into_iter::<String>();
        let text = texts.next()?.ok()?;
        self.0 = self.0.get(texts.byte_offset()..)?;
        Some(Value::String(text))
    }
}

/// `Some(1.0)` and any other type around one value are that value.
fn sole(list: Value) -> Value {
    match list {
        Value::Array(mut items) if items.len() == 1 => items.pop().unwrap_or_default(),
        other => other,
    }
}

fn plain(word: &str) -> Value {
    match word {
        "None" => return Value::Null,
        "true" => return Value::Bool(true),
        "false" => return Value::Bool(false),
        _ => {}
    }
    if let Ok(whole) = word.parse::<i64>() {
        return whole.into();
    }
    let number = word.parse().ok().and_then(Number::from_f64);
    number.map_or_else(|| Value::String(word.to_owned()), Value::Number)
}

#[cfg(test)]
mod tests {
    use brant_flight::{FlightState, YawThrust};
    use serde_json::{Value, json};
    use strapdown::nalgebra::{UnitQuaternion, Vector3};
    use strapdown::uom::si::f64::{Force, Length, Torque};
    use strapdown::uom::si::{force, length, torque, velocity};
    use strapdown::{Micros, Rot, Vec3};

    use super::value_of;

    #[derive(Debug, PartialEq)]
    enum Told {
        Stand,
        Go { north: f64, note: &'static str },
        Both(f64, f64),
    }

    #[test]
    fn a_number_a_switch_and_a_variant_are_what_they_look_like() {
        assert_eq!(value_of(&-0.25), json!(-0.25));
        assert_eq!(value_of(&1e-20), json!(1e-20));
        assert_eq!(value_of(&7_u32), json!(7));
        assert_eq!(value_of(&true), json!(true));
        assert_eq!(value_of(&Told::Stand), json!("Stand"));
        assert_eq!(value_of(&None::<f64>), Value::Null);
        assert_eq!(value_of(&Some(Some(2.5))), json!(2.5));
    }

    #[test]
    fn what_is_no_number_is_a_text() {
        assert_eq!(value_of(&[f64::NAN, f64::NEG_INFINITY]), json!(["NaN", "-inf"]));
    }

    #[test]
    fn fields_have_their_names() {
        let go = Told::Go {
            north: 3.0,
            note: "left, \"then\" {right}",
        };
        assert_eq!(value_of(&go), json!({"north": 3.0, "note": "left, \"then\" {right}"}));
        assert_eq!(value_of(&Told::Both(1.0, 2.0)), json!([1.0, 2.0]));
    }

    #[test]
    fn vectors_and_units_are_numbers_in_si() {
        assert_eq!(value_of(&Length::new::<length::kilometer>(1.5)), json!(1500.0));
        let demand = YawThrust {
            torque: Torque::new::<torque::newton_meter>(-2.0),
            thrust: Force::new::<force::newton>(30.0),
        };
        assert_eq!(value_of(&demand), json!({"torque": -2.0, "thrust": 30.0}));
        assert_eq!(value_of(&Vector3::new(1.0, 2.0, 3.0)), json!([1.0, 2.0, 3.0]));
        assert_eq!(
            value_of(&UnitQuaternion::<f64>::identity()),
            json!([0.0, 0.0, 0.0, 1.0])
        );
    }

    #[test]
    fn the_state_of_a_vehicle_can_be_read() {
        let state = FlightState {
            time: Micros(5),
            position: Vec3::north_east_down::<length::meter>(1.0, 2.0, 3.0),
            velocity: Vec3::north_east_down::<velocity::meter_per_second>(4.0, 5.0, 6.0),
            attitude: Rot::level_north(),
            rate: Vec3::zeros(),
            height: Length::new::<length::meter>(7.0),
            dynamic_pressure: None,
        };
        let expected = json!({
            "time": 5,
            "position": [1.0, 2.0, 3.0],
            "velocity": [4.0, 5.0, 6.0],
            "attitude": [0.0, 0.0, 0.0, 1.0],
            "rate": [0.0, 0.0, 0.0],
            "height": 7.0,
            "dynamic_pressure": null,
        });
        assert_eq!(value_of(&state), expected);
    }

    /// Somebody can print a type of their own in any way.
    #[test]
    fn what_can_not_be_read_stays_as_it_is_printed() {
        struct Odd(&'static str);
        impl std::fmt::Debug for Odd {
            fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
                formatter.write_str(self.0)
            }
        }
        for text in ["<odd>", "Odd { 5 }", "Odd(", "(1.0", "", "a: b: {", "[1.0; 2]]"] {
            assert_eq!(value_of(&Odd(text)), json!(text));
        }
        let deep = "[".repeat(100_000);
        assert_eq!(value_of(&Odd(deep.leak())), json!("[".repeat(100_000)));
    }
}
