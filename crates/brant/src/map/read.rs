//! Reads maps from files: a YAML file that describes a PGM image, as this crate and the ROS tools write them.

use std::fs;
use std::path::Path;

use strapdown::nalgebra::Vector2;
use strapdown::uom::si::f64::Length;
use strapdown::uom::si::length::meter;

use crate::map::MapError;
use crate::map::grid::{Cell, GridConfig, OccupancyGrid};

/// What a YAML file says about an image.
struct Description<'a> {
    /// Its values by their names.
    entries: Vec<(&'a str, &'a str)>,
}

/// An image, row by row from the top.
struct Image<'a> {
    width: usize,
    shades: &'a [u8],
}

impl OccupancyGrid {
    /// Reads a map that was [saved](Self::save), or one of the ROS tools. `path` is that of the YAML file.
    ///
    /// The size of the cells is from the file, and the other settings are the usual ones. Every cell that is free or taken counts as
    /// seen for long.
    ///
    /// # Errors
    ///
    /// Returns [`MapError::File`] if a file can't be read, [`MapError::Unreadable`] if it isn't a map, or one with another image
    /// than a binary PGM with 256 shades, or one that is turned, and [`MapError::TooLarge`] if it has more cells than
    /// [`GridConfig::default`] allows.
    pub fn load(path: impl AsRef<Path>) -> Result<Self, MapError> {
        let path = path.as_ref();
        let wrong = |path: &Path| {
            let path = path.to_owned();
            move |what| MapError::Unreadable { path, what }
        };
        let text = String::from_utf8(bytes_of(path)?).map_err(|_| wrong(path)("it isn't text"))?;
        let description = Description::new(&text);
        let name = description.image().map_err(wrong(path))?;
        // A path from the folder of the YAML file, unless it is a whole one.
        let image_path = path.parent().unwrap_or_else(|| Path::new("")).join(name);
        let bytes = bytes_of(&image_path)?;
        let image = Image::new(&bytes).map_err(wrong(&image_path))?;
        let config = GridConfig {
            cell: Length::new::<meter>(description.number("resolution").map_err(wrong(path))?),
            ..GridConfig::default()
        };
        let corner = description.corner().map_err(wrong(path))?;
        let cell_of = description.shades().map_err(wrong(path))?;
        let rows = image.shades.chunks(image.width).rev();
        let cells = rows.flatten().map(|shade| cell_of(*shade));
        Self::of_cells(config, corner, image.width, cells)
    }
}

fn bytes_of(path: &Path) -> Result<Vec<u8>, MapError> {
    fs::read(path).map_err(|source| MapError::File {
        path: path.to_owned(),
        source,
    })
}

impl<'a> Description<'a> {
    fn new(text: &'a str) -> Self {
        let entries = text.lines().filter_map(|line| {
            let (name, value) = line.split_once(':')?;
            Some((name.trim(), value.trim()))
        });
        Self {
            entries: entries.collect(),
        }
    }

    fn value(&self, name: &str) -> Option<&'a str> {
        let entry = self.entries.iter().find(|(of, _)| *of == name);
        entry.map(|(_, value)| *value)
    }

    fn number(&self, name: &str) -> Result<f64, &'static str> {
        let value = self.value(name).ok_or("a number is missing")?;
        // Without a comment behind it.
        let value = value.split('#').next().unwrap_or_default();
        value.trim().parse().map_err(|_| "a number can't be read")
    }

    fn image(&self) -> Result<String, &'static str> {
        let name = self.value("image").ok_or("it names no image")?;
        unquoted(name).ok_or("the name of its image can't be read")
    }

    /// The south-west corner, north and east in metres. The file has east first.
    fn corner(&self) -> Result<Vector2<f64>, &'static str> {
        let wrong = "its origin isn't a list of three numbers";
        let list = self.value("origin").ok_or(wrong)?;
        let list = list.split('#').next().unwrap_or_default().trim();
        let list = list.strip_prefix('[').and_then(|list| list.strip_suffix(']'));
        let numbers: Result<Vec<f64>, _> = list.ok_or(wrong)?.split(',').map(|part| part.trim().parse()).collect();
        let numbers = numbers.map_err(|_| wrong)?;
        let [east, north, turned] = numbers.as_slice() else {
            return Err(wrong);
        };
        if *turned != 0.0 {
            return Err("it is turned, so north isn't up");
        }
        Ok(Vector2::new(*north, *east))
    }

    /// What each shade of the image says of a cell.
    fn shades(&self) -> Result<impl Fn(u8) -> Cell + use<>, &'static str> {
        if let Some(mode) = self.value("mode") {
            let mode = unquoted(mode).ok_or("its mode can't be read")?;
            if mode.eq_ignore_ascii_case("raw") {
                return Err("it is in raw mode");
            }
        }
        let taken_from = self.number("occupied_thresh")?;
        let free_below = self.number("free_thresh")?;
        let is_negative = self.number("negate")? != 0.0;
        Ok(move |shade: u8| {
            let shade = f64::from(shade) / 255.0;
            let darkness = if is_negative { shade } else { 1.0 - shade };
            if darkness > taken_from {
                Cell::Taken
            } else if darkness < free_below {
                Cell::Free
            } else {
                Cell::Unknown
            }
        })
    }
}

/// A text as YAML has it, without its quotes and without a comment behind it. Of the special letters in double quotes, it knows those that this crate writes.
fn unquoted(text: &str) -> Option<String> {
    if let Some(text) = text.strip_prefix('\'') {
        // Two quotes stand for one, which doesn't end the text.
        let mut plain = String::new();
        let mut rest = text;
        loop {
            let (part, after) = rest.split_once('\'')?;
            plain.push_str(part);
            let Some(after) = after.strip_prefix('\'') else {
                return is_only_comment(after).then_some(plain);
            };
            plain.push('\'');
            rest = after;
        }
    }
    let Some(text) = text.strip_prefix('"') else {
        let text = text.split(" #").next().unwrap_or_default().trim();
        return (!text.is_empty()).then(|| text.to_owned());
    };
    let mut letters = text.chars();
    let mut plain = String::new();
    loop {
        plain.push(match letters.next()? {
            '"' => return is_only_comment(letters.as_str()).then_some(plain),
            '\\' => match letters.next()? {
                'u' => char::from_u32(u32::from_str_radix(&letters.by_ref().take(4).collect::<String>(), 16).ok()?)?,
                letter @ ('"' | '\\') => letter,
                _ => return None,
            },
            letter => letter,
        });
    }
}

/// Whether nothing but a comment comes after a text in quotes.
fn is_only_comment(rest: &str) -> bool {
    let trimmed = rest.trim_start();
    trimmed.is_empty() || (trimmed.starts_with('#') && trimmed.len() < rest.len())
}

impl<'a> Image<'a> {
    /// The parts of a binary PGM file: `P5`, the width, the height and the brightest shade, then one byte for each cell.
    fn new(bytes: &'a [u8]) -> Result<Self, &'static str> {
        let mut rest = bytes.strip_prefix(b"P5").ok_or("it isn't a binary PGM image")?;
        let mut number = || {
            let (number, after) = next_number(rest).ok_or("the size of the image can't be read")?;
            rest = after;
            Ok::<_, &'static str>(number)
        };
        let (width, height, brightest) = (number()?, number()?, number()?);
        if brightest != 255 {
            return Err("it doesn't have 256 shades");
        }
        // One space or new line.
        let shades = rest.get(1..).unwrap_or_default();
        let count = width.checked_mul(height).filter(|count| *count > 0);
        let shades = count
            .and_then(|count| shades.get(..count))
            .ok_or("the image is empty or cut short")?;
        Ok(Self { width, shades })
    }
}

/// The next number, and what comes after it. A comment goes from `#` to the end of its line.
fn next_number(mut bytes: &[u8]) -> Option<(usize, &[u8])> {
    loop {
        bytes = bytes.trim_ascii_start();
        let Some(comment) = bytes.strip_prefix(b"#") else { break };
        let end = comment.iter().position(|byte| *byte == b'\n')?;
        bytes = comment.get(end..)?;
    }
    let digits = bytes.iter().take_while(|byte| byte.is_ascii_digit()).count();
    let (number, after) = bytes.split_at_checked(digits)?;
    Some((std::str::from_utf8(number).ok()?.parse().ok()?, after))
}

#[cfg(test)]
mod tests {
    use super::{next_number, unquoted};

    #[test]
    fn names_are_read_as_yaml_has_them() {
        for (text, name) in [
            ("office.pgm", Some("office.pgm")),
            ("office.pgm # the image", Some("office.pgm")),
            ("'it''s.pgm'", Some("it's.pgm")),
            (r#""a \"b\" \\: #c\u000A.pgm""#, Some("a \"b\" \\: #c\n.pgm")),
            (r#""a\x""#, None),
            ("\"a", None),
            ("'a", None),
            ("\"a\" # \"the\" image", Some("a")),
            ("'a' # the image's name", Some("a")),
            ("'a'b", None),
            ("\"a\"#b", None),
            ("", None),
        ] {
            assert_eq!(unquoted(text).as_deref(), name, "{text}");
        }
    }

    #[test]
    fn comments_in_an_image_are_skipped() {
        assert_eq!(next_number(b"\n# made by hand\n 12 7"), Some((12, &b" 7"[..])));
        assert_eq!(next_number(b"x"), None);
        assert_eq!(next_number(b"# no end"), None);
    }
}
