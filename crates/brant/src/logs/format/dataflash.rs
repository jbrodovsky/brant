//! ArduPilot's DataFlash logs, the `.bin` files, written after what the files say of themselves.
//!
//! Each message starts with the bytes `A3 95` and the number of its kind. Messages of the kind `FMT` say what the
//! others hold: their length, a letter for the type of each field, and the names of the fields. A letter such as `c`
//! also says that the number is in hundredths, and the numbers of the [tables](Tables) are free of that.
//!
//! This is no translation of ArduPilot's code, which has a license that Brant can't use.

use std::collections::HashMap;

use super::builder::TableBuilder;
use crate::logs::bytes::{array, byte, text, u16_at, u64_at};
use crate::logs::table::{Tables, Text};

/// How each message starts.
pub const MAGIC: [u8; 2] = [0xa3, 0x95];

/// The length of a message's header.
const HEADER: usize = 3;
/// The kind of the messages that describe the others.
const FORMAT: u8 = 128;
/// The length of one of those.
const FORMAT_LENGTH: usize = 89;
/// The names of the field that says which of several sensors or filters a message is from.
const INSTANCES: &[&str] = &["I", "C", "IMU", "Inst", "Instance"];

/// A letter of a format: the type of a field.
#[derive(Clone, Copy, Debug)]
struct Letter {
    letter: u8,
    size: usize,
}

impl Letter {
    /// What `letter` stands for, or `None` if it isn't known.
    const fn of(letter: u8) -> Option<Self> {
        let size = match letter {
            b'b' | b'B' | b'M' => 1,
            b'h' | b'H' | b'c' | b'C' | b'g' => 2,
            b'i' | b'I' | b'e' | b'E' | b'L' | b'f' | b'n' => 4,
            b'd' | b'q' | b'Q' => 8,
            b'N' => 16,
            b'a' | b'Z' => 64,
            _ => return None,
        };
        Some(Self { letter, size })
    }

    /// The number of this type at `offset`, or `None` if it is a text or an array.
    fn read(self, bytes: &[u8], offset: usize) -> Option<f64> {
        let i16_at = || array(bytes, offset).map(i16::from_le_bytes).map(f64::from);
        let u16_at = || u16_at(bytes, offset).map(f64::from);
        let i32_at = || array(bytes, offset).map(i32::from_le_bytes).map(f64::from);
        let u32_at = || array(bytes, offset).map(u32::from_le_bytes).map(f64::from);
        match self.letter {
            b'b' => array(bytes, offset).map(i8::from_le_bytes).map(f64::from),
            b'B' | b'M' => byte(bytes, offset).map(f64::from),
            b'h' => i16_at(),
            b'H' => u16_at(),
            b'c' => i16_at().map(|number| number / 1e2),
            b'C' => u16_at().map(|number| number / 1e2),
            b'i' => i32_at(),
            b'I' => u32_at(),
            b'e' => i32_at().map(|number| number / 1e2),
            b'E' => u32_at().map(|number| number / 1e2),
            b'L' => i32_at().map(|number| number / 1e7),
            b'f' => array(bytes, offset).map(f32::from_le_bytes).map(f64::from),
            b'd' => array(bytes, offset).map(f64::from_le_bytes),
            b'q' => array(bytes, offset).map(|number| i64::from_le_bytes(number) as f64),
            b'Q' => u64_at(bytes, offset).map(|number| number as f64),
            _ => None,
        }
    }

    /// Whether it is a number.
    const fn is_number(self) -> bool {
        !matches!(self.letter, b'n' | b'N' | b'Z' | b'a' | b'g')
    }
}

/// One field of a message.
#[derive(Clone, Debug)]
struct Field {
    name: String,
    letter: Letter,
    /// Where it is after the message's header.
    offset: usize,
}

/// What the messages of one kind hold.
#[derive(Clone, Debug)]
struct Format {
    name: String,
    length: usize,
    fields: Vec<Field>,
    /// The places of its tables, by instance. Empty if nobody asked for it.
    places: HashMap<u8, usize>,
    wanted: bool,
}

impl Format {
    /// The format that a `FMT` message describes, whose content is `content`, with the number of its kind.
    fn parse(content: &[u8], wanted: &[&str]) -> Option<(u8, Self)> {
        let kind = byte(content, 0)?;
        let length = usize::from(byte(content, 1)?);
        let name = text(content.get(2..6)?);
        let letters = text(content.get(6..22)?);
        let names = text(content.get(22..86)?);
        let mut fields = Vec::new();
        let mut offset = 0_usize;
        for (letter, field) in letters.bytes().zip(names.split(',')) {
            let letter = Letter::of(letter)?;
            fields.push(Field {
                name: field.trim().to_owned(),
                letter,
                offset,
            });
            offset = offset.checked_add(letter.size)?;
        }
        // A description of something else than what is there would give nonsense.
        (offset.checked_add(HEADER)? == length).then(|| {
            let format = Self {
                wanted: wanted.contains(&name.as_str()),
                name,
                length,
                fields,
                places: HashMap::new(),
            };
            (kind, format)
        })
    }

    /// The field called `name`.
    fn field(&self, name: &str) -> Option<&Field> {
        self.fields.iter().find(|field| field.name == name)
    }

    /// The number in the field called `name` of a message with this `content`.
    fn number(&self, name: &str, content: &[u8]) -> Option<f64> {
        let field = self.field(name)?;
        field.letter.read(content, field.offset)
    }

    /// The words in the field called `name`.
    fn words(&self, name: &str, content: &[u8]) -> Option<String> {
        let field = self.field(name)?;
        let end = field.offset.checked_add(field.letter.size)?;
        Some(text(content.get(field.offset..end)?))
    }

    /// When the message was, in microseconds.
    fn time(&self, content: &[u8]) -> Option<u64> {
        let field = self.field("TimeUS").filter(|field| field.letter.letter == b'Q')?;
        u64_at(content, field.offset)
    }

    /// Which instance the message is from.
    fn instance(&self, content: &[u8]) -> u8 {
        self.fields
            .iter()
            .find(|field| INSTANCES.contains(&field.name.as_str()) && field.letter.size == 1)
            .and_then(|field| byte(content, field.offset))
            .unwrap_or(0)
    }

    /// The fields that are numbers, without the time.
    fn numbers(&self) -> impl Iterator<Item = &Field> {
        self.fields
            .iter()
            .filter(|field| field.letter.is_number() && field.name != "TimeUS")
    }
}

/// Reads a file.
#[derive(Debug)]
struct Reader<'a> {
    bytes: &'a [u8],
    wanted: &'a [&'a str],
    formats: HashMap<u8, Format>,
    builder: TableBuilder,
    log: Tables,
}

/// Reads the DataFlash log in `bytes`, with the data of the messages called `wanted`. The parameters and the messages in
/// words are always read. Whatever else the file has is passed over.
pub fn read(bytes: &[u8], wanted: &[&str]) -> Tables {
    let mut reader = Reader {
        bytes,
        wanted,
        formats: HashMap::new(),
        builder: TableBuilder::default(),
        log: Tables::default(),
    };
    let mut place = 0;
    while place < bytes.len() {
        place = reader.take(place).unwrap_or_else(|| reader.pass_over(place));
    }
    reader.log.tables = reader.builder.finish();
    reader.log
}

impl Reader<'_> {
    /// Takes in the message at `place`. Returns the place after it, or `None` if there is no message.
    fn take(&mut self, place: usize) -> Option<usize> {
        let (kind, length) = self.header(place)?;
        let end = place.checked_add(length)?;
        let content = self.bytes.get(place.checked_add(HEADER)?..end)?;
        if kind == FORMAT {
            if let Some((kind, format)) = Format::parse(content, self.wanted) {
                self.formats.insert(kind, format);
            }
        } else {
            self.take_content(kind, content);
        }
        Some(end)
    }

    /// The kind and the length of the message at `place`, if one starts there.
    fn header(&self, place: usize) -> Option<(u8, usize)> {
        let [first, second, kind] = array(self.bytes, place)?;
        if [first, second] != MAGIC {
            return None;
        }
        let length = if kind == FORMAT {
            FORMAT_LENGTH
        } else {
            self.formats.get(&kind)?.length
        };
        Some((kind, length))
    }

    /// The next place after `place` at which a message starts. Counts what is in between.
    fn pass_over(&mut self, place: usize) -> usize {
        let end = self.bytes.len();
        let next = (place.saturating_add(1)..end).find(|next| self.header(*next).is_some());
        let rest = self.bytes.get(place..next.unwrap_or(end)).unwrap_or_default();
        if next.is_some() {
            self.log.damage.skipped_bytes = self.log.damage.skipped_bytes.saturating_add(rest.len());
        } else {
            // The logger fills the last block of a file with zeros or ones, which is no damage.
            let is_filling = rest.iter().all(|byte| *byte == 0) || rest.iter().all(|byte| *byte == 0xff);
            self.log.damage.cut_short |= !is_filling;
        }
        next.unwrap_or(end)
    }

    /// Takes in the `content` of a message of this `kind`.
    fn take_content(&mut self, kind: u8, content: &[u8]) {
        let Some(format) = self.formats.get_mut(&kind) else {
            return;
        };
        match format.name.as_str() {
            "PARM" => {
                if let (Some(name), Some(value)) = (format.words("Name", content), format.number("Value", content)) {
                    self.log.parameters.entry(name).or_insert(value);
                }
            }
            "MSG" => {
                if let (Some(time), Some(words)) = (format.time(content), format.words("Message", content)) {
                    self.log.texts.push(Text {
                        time: time as f64 / 1e6,
                        text: words,
                    });
                }
            }
            _ if format.wanted => add_row(&mut self.builder, format, content),
            _ => {}
        }
    }
}

/// Adds a message with this `content` to the table of its `format` and instance.
fn add_row(builder: &mut TableBuilder, format: &mut Format, content: &[u8]) {
    let Some(time) = format.time(content) else {
        return;
    };
    let instance = format.instance(content);
    let place = if let Some(place) = format.places.get(&instance) {
        *place
    } else {
        let names = format.numbers().map(|field| field.name.as_str());
        let place = builder.place(&format.name, instance, names);
        format.places.insert(instance, place);
        place
    };
    let numbers: Option<Vec<f64>> = format
        .numbers()
        .map(|field| field.letter.read(content, field.offset))
        .collect();
    if let Some(numbers) = numbers {
        builder.add(place, time, numbers.into_iter());
    }
}
