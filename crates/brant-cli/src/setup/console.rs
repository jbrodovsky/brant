//! Questions with a default, asked again until the answer can be used.

use std::io::{BufRead, Write};
use std::ops::RangeInclusive;
use std::path::PathBuf;

use super::{SetupError, write_new};

/// One of the answers to choose from.
#[derive(Clone, Copy, Debug)]
pub(super) struct Choice<T> {
    /// What it stands for.
    pub(super) value: T,
    /// Its name, which is an answer too.
    pub(super) name: &'static str,
    /// What it is.
    pub(super) about: &'static str,
}

/// Somebody who reads `output` and answers in `input`.
#[derive(Debug)]
pub(super) struct Console<R, W> {
    input: R,
    output: W,
}

impl<R: BufRead, W: Write> Console<R, W> {
    pub(super) const fn new(input: R, output: W) -> Self {
        Self { input, output }
    }

    /// Prints a line.
    pub(super) fn say(&mut self, text: &str) -> Result<(), SetupError> {
        writeln!(self.output, "{text}").map_err(SetupError::Talk)
    }

    /// Asks once. An empty answer is the `default`.
    fn answer(&mut self, question: &str, default: &str) -> Result<String, SetupError> {
        write!(self.output, "{question} [{default}]: ")
            .and_then(|()| self.output.flush())
            .map_err(SetupError::Talk)?;
        let mut answer = String::new();
        if self.input.read_line(&mut answer).map_err(SetupError::Talk)? == 0 {
            return Err(SetupError::Ended);
        }
        let answer = answer.trim();
        Ok(if answer.is_empty() { default } else { answer }.to_owned())
    }

    /// Asks for a text.
    pub(super) fn text(&mut self, question: &str, default: &str) -> Result<String, SetupError> {
        self.answer(question, default)
    }

    /// Asks for a number in the `range`.
    pub(super) fn number(
        &mut self,
        question: &str,
        default: f64,
        range: RangeInclusive<f64>,
    ) -> Result<f64, SetupError> {
        loop {
            let answer = self.answer(question, &default.to_string())?;
            if let Some(number) = answer.parse().ok().filter(|number| range.contains(number)) {
                // Makes a zero of a minus zero.
                return Ok(number + 0.0);
            }
            self.say(&format!(
                "  That has to be a number from {} to {}.",
                range.start(),
                range.end()
            ))?;
        }
    }

    /// Asks for a yes or a no.
    pub(super) fn confirm(&mut self, question: &str, default: bool) -> Result<bool, SetupError> {
        let default = if default { "yes" } else { "no" };
        loop {
            match self.answer(question, default)?.to_ascii_lowercase().as_str() {
                "yes" | "y" => return Ok(true),
                "no" | "n" => return Ok(false),
                _ => self.say("  That has to be yes or no.")?,
            }
        }
    }

    /// Writes `text` to a new `file`, and returns its name. Without one, or if it can't be written, it asks for a name, so that
    /// no answer is lost.
    pub(super) fn write_file(
        &mut self,
        mut file: Option<PathBuf>,
        question: &str,
        default: &str,
        text: &str,
    ) -> Result<PathBuf, SetupError> {
        loop {
            let path = match file.take() {
                Some(path) => path,
                None => self.text(question, default)?.into(),
            };
            match write_new(&path, text) {
                Ok(()) => return Ok(path),
                Err(error) => self.say(&format!("  {error}"))?,
            }
        }
    }

    /// Asks for one of the `choices`, by its number or its name, in capitals or not. The one with the name `default` is the default.
    pub(super) fn choose<T: Copy>(
        &mut self,
        question: &str,
        choices: &[Choice<T>],
        default: &str,
    ) -> Result<T, SetupError> {
        self.say(&format!("\n{question}"))?;
        let width = choices.iter().map(|choice| choice.name.len()).max().unwrap_or(0);
        for (number, Choice { name, about, .. }) in (1..).zip(choices) {
            self.say(&format!("  {number}  {name:width$}  {about}"))?;
        }
        loop {
            let answer = self.answer("A number or a name", default)?;
            let is_meant =
                |number: usize, name: &str| answer.eq_ignore_ascii_case(name) || answer == number.to_string();
            let chosen = (1..)
                .zip(choices)
                .find(|(number, choice)| is_meant(*number, choice.name));
            if let Some((_, choice)) = chosen {
                return Ok(choice.value);
            }
            self.say(&format!("  There is no `{answer}` here."))?;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{Choice, Console};
    use crate::setup::SetupError;

    const CHOICES: [Choice<u8>; 2] = [
        Choice {
            value: 10,
            name: "one",
            about: "the first",
        },
        Choice {
            value: 20,
            name: "other",
            about: "the second",
        },
    ];

    #[test]
    fn an_empty_answer_is_the_default() {
        let mut console = Console::new(&b"\n \r\n\n"[..], Vec::new());
        assert_eq!(console.choose("Which?", &CHOICES, "other").unwrap(), 20);
        assert_eq!(
            console.number("How many", 1.5, 0.0..=2.0).unwrap().to_bits(),
            1.5_f64.to_bits()
        );
        assert_eq!(console.text("Where", "here").unwrap(), "here");
    }

    #[test]
    fn it_asks_again_until_the_answer_can_be_used() {
        let mut said = Vec::new();
        let mut console = Console::new(&b"3\n0\nmany\n1\nx\nNaN\ninf\n2.5\n2\n"[..], &mut said);
        assert_eq!(console.choose("Which?", &CHOICES, "other").unwrap(), 10);
        assert_eq!(
            console.number("How many", 1.5, 0.0..=2.0).unwrap().to_bits(),
            2.0_f64.to_bits()
        );
        let said = String::from_utf8(said).unwrap();
        assert_eq!(said.matches("There is no `").count(), 3, "{said}");
        assert_eq!(said.matches("a number from 0 to 2.").count(), 4, "{said}");
    }

    #[test]
    fn it_takes_capitals_and_makes_a_zero_of_a_minus_zero() {
        let mut console = Console::new(&b"Other\n-0.0\n"[..], Vec::new());
        assert_eq!(console.choose("Which?", &CHOICES, "one").unwrap(), 20);
        assert_eq!(console.number("How many", 1.5, 0.0..=2.0).unwrap().to_bits(), 0);
    }

    #[test]
    fn a_yes_is_a_yes_and_anything_else_is_asked_again() {
        let mut said = Vec::new();
        let mut console = Console::new(&b"\n\nYES\nn\nmaybe\ny\n"[..], &mut said);
        let answers = [true, false, false, true, false].map(|default| console.confirm("Sure?", default).unwrap());
        assert_eq!(answers, [true, false, true, false, true]);
        assert_eq!(String::from_utf8(said).unwrap().matches("yes or no").count(), 1);
    }

    #[test]
    fn it_ends_with_the_answers() {
        let mut console = Console::new(&b"5"[..], Vec::new());
        let error = console.number("How many", 1.5, 0.0..=2.0).unwrap_err();
        assert!(matches!(error, SetupError::Ended), "{error}");
    }
}
