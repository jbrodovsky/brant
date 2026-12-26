//! A config file with all its options, of which those that aren't used are commented out.

use std::fmt;

use super::SetupError;

/// A line of a template. An option that isn't used has a `#` right in front of it, and a text has a space after its `#`.
#[derive(Clone, Debug, PartialEq, Eq)]
enum Line {
    /// An empty line, or words for the reader.
    Text(String),
    /// The head of a section.
    Section {
        /// The name in its brackets, such as `[source.wind]` or `[[leg]]`.
        name: String,
        is_used: bool,
    },
    /// A key with its value.
    Key { name: String, value: String, is_used: bool },
}

impl Line {
    fn read(line: &str) -> Self {
        let (option, is_used) = line.strip_prefix('#').map_or((line, true), |option| (option, false));
        if option.starts_with('[') {
            return Self::Section {
                name: option.to_owned(),
                is_used,
            };
        }
        let is_letter = |letter: char| letter.is_ascii_alphanumeric() || letter == '_';
        let is_name = |name: &str| !name.is_empty() && name.chars().all(is_letter);
        match option.split_once(" = ") {
            Some((name, value)) if is_name(name) => Self::Key {
                name: name.to_owned(),
                value: value.to_owned(),
                is_used,
            },
            _ => Self::Text(line.to_owned()),
        }
    }

    const fn is_section(&self) -> bool {
        matches!(self, Self::Section { .. })
    }

    /// Takes an option in, or comments it out. A text stays as it is.
    const fn switch(&mut self, is_on: bool) {
        if let Self::Section { is_used, .. } | Self::Key { is_used, .. } = self {
            *is_used = is_on;
        }
    }
}

impl fmt::Display for Line {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mark = |is_used: bool| if is_used { "" } else { "#" };
        match self {
            Self::Text(text) => f.write_str(text),
            Self::Section { name, is_used } => write!(f, "{}{name}", mark(*is_used)),
            Self::Key { name, value, is_used } => write!(f, "{}{name} = {value}", mark(*is_used)),
        }
    }
}

/// A config file whose options can be set, and which keeps its explanations and all other options.
///
/// Sections are named with their brackets. Of those with the same name, `number` says which one is meant, from 0 on.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(super) struct Template {
    lines: Vec<Line>,
}

impl Template {
    pub(super) fn read(text: &str) -> Self {
        Self {
            lines: text.lines().map(Line::read).collect(),
        }
    }

    /// The lines of a section, its head included. There are none if there is no such section.
    fn section(&mut self, section: &str, number: usize) -> impl Iterator<Item = &mut Line> {
        let is_it = |line: &Line| matches!(line, Line::Section { name, .. } if name == section);
        let heads = self.lines.iter().enumerate().filter(|(_, line)| is_it(line));
        let begin = heads.map(|(index, _)| index).nth(number).unwrap_or(self.lines.len());
        let mut lines = self.lines.iter_mut().skip(begin);
        let head = lines.next();
        head.into_iter().chain(lines.take_while(|line| !line.is_section()))
    }

    /// Uses the section, and sets a key in it to a `value` as TOML writes it.
    pub(super) fn set(
        &mut self,
        section: &'static str,
        number: usize,
        key: &'static str,
        value: &toml::Value,
    ) -> Result<(), SetupError> {
        let mut is_set = false;
        for line in self.section(section, number) {
            match line {
                Line::Section { is_used, .. } => *is_used = true,
                Line::Key {
                    name,
                    value: old,
                    is_used,
                } if name == key => {
                    *old = value.to_string();
                    *is_used = true;
                    is_set = true;
                }
                _ => {}
            }
        }
        is_set.then_some(()).ok_or(SetupError::Template { section, key })
    }

    /// Sets a key above the first section to a `value` as TOML writes it.
    pub(super) fn set_top(&mut self, key: &'static str, value: &toml::Value) -> Result<(), SetupError> {
        let section = "the top";
        let mut keys = self.lines.iter_mut().take_while(|line| !line.is_section());
        let line = keys.find(|line| matches!(line, Line::Key { name, .. } if name == key));
        let Some(Line::Key {
            value: old, is_used, ..
        }) = line
        else {
            return Err(SetupError::Template { section, key });
        };
        *old = value.to_string();
        *is_used = true;
        Ok(())
    }

    /// Puts copies of the first such section behind it until there are `count` of them. The words between its last key and the
    /// next section aren't copied. A `count` of zero changes nothing.
    pub(super) fn repeat(&mut self, section: &str, count: usize) {
        let is_it = |line: &Line| matches!(line, Line::Section { name, .. } if name == section);
        let Some(begin) = self.lines.iter().position(is_it) else {
            return;
        };
        let own = self.lines.iter().skip(begin);
        let own: Vec<_> = own
            .enumerate()
            .take_while(|(number, line)| *number == 0 || !line.is_section())
            .collect();
        let last_key = own.iter().rposition(|(_, line)| matches!(line, Line::Key { .. }));
        let copied = last_key.map_or(1, |number| number.saturating_add(1));
        let mut copy = vec![Line::Text(String::new())];
        copy.extend(own.iter().take(copied).map(|(_, line)| (*line).clone()));
        let end = begin.saturating_add(copied);
        for _ in 1..count {
            self.lines.splice(end..end, copy.iter().cloned());
        }
    }

    /// Comments a section out, with all its keys.
    pub(super) fn leave_out(&mut self, section: &str, number: usize) {
        self.section(section, number).for_each(|line| line.switch(false));
    }
}

impl fmt::Display for Template {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        self.lines.iter().try_for_each(|line| writeln!(f, "{line}"))
    }
}

#[cfg(test)]
mod tests {
    use super::{Line, Template};
    use crate::setup::FileKind;

    const TEXT: &str = "# Words, a = b\n[a]\nx = 1\n#y = 2\n\n#[[b]]\n#z = 3\n\n#[[b]]\n#z = 4\n";

    #[test]
    fn it_keeps_what_it_does_not_change() {
        assert_eq!(Template::read(TEXT).to_string(), TEXT);
        for kind in [
            FileKind::Flight,
            FileKind::Route,
            FileKind::Mission,
            FileKind::Drive,
            FileKind::Record,
            FileKind::Tags,
        ] {
            assert_eq!(Template::read(kind.template()).to_string(), kind.template());
        }
    }

    #[test]
    fn a_line_without_a_name_is_no_key() {
        for line in [" = 1", "# = 1", "#two words = 1"] {
            assert_eq!(Line::read(line), Line::Text(line.to_owned()));
        }
    }

    #[test]
    fn it_sets_a_key_of_the_section_that_is_meant() {
        let mut template = Template::read(TEXT);
        template.set("[a]", 0, "y", &"a \"#\" b".into()).unwrap();
        template.set("[[b]]", 1, "z", &5.into()).unwrap();
        let file: toml::Table = template.to_string().parse().unwrap();
        let expected: toml::Table = "a = { x = 1, y = 'a \"#\" b' }\nb = [{ z = 5 }]".parse().unwrap();
        assert_eq!(file, expected);
    }

    #[test]
    fn it_comments_a_section_out_and_nothing_else() {
        let mut template = Template::read(TEXT);
        template.leave_out("[a]", 0);
        assert_eq!(template.to_string(), TEXT.replace("[a]\nx", "#[a]\n#x"));
    }

    #[test]
    fn it_repeats_a_section_without_the_words_for_the_next_one() {
        let text = "[[a]]\n#x = 1\n\n# About b.\n[b]\ny = 1\n";
        for (count, expected) in [
            (0, text.to_owned()),
            (1, text.to_owned()),
            (
                3,
                text.replace("#x = 1\n", "#x = 1\n\n[[a]]\n#x = 1\n\n[[a]]\n#x = 1\n"),
            ),
        ] {
            let mut template = Template::read(text);
            template.repeat("[[a]]", count);
            assert_eq!(template.to_string(), expected);
            template.repeat("[[c]]", count);
            assert_eq!(template.to_string(), expected);
        }
    }

    #[test]
    fn it_sets_a_key_above_the_sections() {
        let mut template = Template::read("#x = 1\n[a]\ny = 1\n");
        template.set_top("x", &2.into()).unwrap();
        assert_eq!(template.to_string(), "x = 2\n[a]\ny = 1\n");
        let error = template.set_top("y", &2.into()).unwrap_err();
        assert!(error.to_string().contains("`y` in `the top`"), "{error}");
    }

    #[test]
    fn it_says_which_key_is_missing() {
        for (section, number, key) in [("[a]", 0, "z"), ("[c]", 0, "x"), ("[[b]]", 2, "z")] {
            let error = Template::read(TEXT).set(section, number, key, &1.into()).unwrap_err();
            let message = error.to_string();
            assert!(message.contains(section) && message.contains(key), "{message}");
        }
    }
}
