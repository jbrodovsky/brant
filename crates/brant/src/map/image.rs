//! Maps as files: a PGM image, and a YAML file that describes it. ROS tools use the same.

use std::fmt::Write as _;
use std::fs;
use std::path::Path;

use strapdown::uom::si::length::meter;

use crate::map::MapError;
use crate::map::grid::{Cell, OccupancyGrid, TAKEN_FROM};

/// The shades of free, unknown and taken cells that the ROS tools write.
const FREE: u8 = 254;
const UNKNOWN: u8 = 205;
const TAKEN: u8 = 0;
/// Which darkness counts as free in the files that are written. It is the usual number, just below that of an unknown cell.
const FREE_THRESHOLD: f64 = 0.196;

impl OccupancyGrid {
    /// Writes the map as a YAML file at `path`, and as a PGM image beside it with the same name.
    ///
    /// Other tools can read these, such as the map server of ROS or an image editor. North is up. How sure each cell is gets
    /// lost: it is free, taken or unknown.
    ///
    /// # Errors
    ///
    /// Returns [`MapError::File`] if a file can't be written, and [`MapError::Unsaved`] if `path` doesn't name one, if it ends in
    /// `.pgm`, which is for the image, or if the map is empty.
    pub fn save(&self, path: impl AsRef<Path>) -> Result<(), MapError> {
        let path = path.as_ref();
        let image = path.with_extension("pgm");
        let name = image.file_name().and_then(|name| name.to_str());
        let name = name.ok_or(MapError::Unsaved("its path names no file"))?;
        // Some file systems take small and capital letters for the same.
        if path
            .extension()
            .is_some_and(|extension| extension.eq_ignore_ascii_case("pgm"))
        {
            return Err(MapError::Unsaved(
                "its path has to be that of the YAML file, not of the image",
            ));
        }
        if self.width() == 0 {
            return Err(MapError::Unsaved("it is empty"));
        }
        for (path, bytes) in [
            (image.as_path(), self.to_pgm()),
            (path, self.to_yaml(name).into_bytes()),
        ] {
            fs::write(path, bytes).map_err(|source| MapError::File {
                path: path.to_owned(),
                source,
            })?;
        }
        Ok(())
    }

    fn to_pgm(&self) -> Vec<u8> {
        let shades: Vec<u8> = self
            .cells()
            .map(|(_, cell)| match cell {
                Cell::Unknown => UNKNOWN,
                Cell::Free => FREE,
                Cell::Taken => TAKEN,
            })
            .collect();
        let mut bytes = format!("P5\n{} {}\n255\n", self.width(), self.height()).into_bytes();
        for row in shades.chunks(self.width().max(1)).rev() {
            bytes.extend_from_slice(row);
        }
        bytes
    }

    fn to_yaml(&self, image: &str) -> String {
        let mut text = String::new();
        let corner = self.south_west();
        let cell = self.config().cell.get::<meter>();
        // Writing to a string can't fail.
        let _ = write!(
            text,
            "image: {}\nmode: trinary\nresolution: {cell}\norigin: [{}, {}, 0]\nnegate: 0\n\
             occupied_thresh: {TAKEN_FROM}\nfree_thresh: {FREE_THRESHOLD}\n",
            quoted(image),
            corner.y,
            corner.x
        );
        text
    }
}

/// A text as YAML takes it whatever is in it.
fn quoted(text: &str) -> String {
    let mut quoted = String::from('"');
    for letter in text.chars() {
        match letter {
            '"' | '\\' => quoted.extend(['\\', letter]),
            // Writing to a string can't fail.
            _ if letter.is_control() => drop(write!(quoted, "\\u{:04X}", u32::from(letter))),
            _ => quoted.push(letter),
        }
    }
    quoted.push('"');
    quoted
}

#[cfg(test)]
mod tests {
    use super::quoted;

    #[test]
    fn a_name_stays_one_text_in_yaml() {
        assert_eq!(quoted("office.pgm"), r#""office.pgm""#);
        assert_eq!(quoted(r#"a "b" \\: #c"#), r#""a \"b\" \\\\: #c""#);
        assert_eq!(quoted("a\nb"), r#""a\u000Ab""#);
    }
}
