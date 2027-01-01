//! PX4's [ULog](https://docs.px4.io/main/en/dev_log/ulog_file_format.html), written after its specification.
//!
//! A file is a header of 16 bytes and messages after it. Each has its length, a letter for its kind, and its content. A
//! message whose kind isn't known is passed over, as the specification demands. A damaged stretch is passed over up to
//! the next place from which a few messages in a row make sense, and its bytes are counted.

use std::collections::HashMap;
use std::rc::Rc;

use super::builder::TableBuilder;
use crate::logs::bytes::{array, byte, text, u16_at, u64_at};
use crate::logs::table::{Damage, Loss, Tables, Text};

/// How each file starts.
pub const MAGIC: [u8; 7] = [0x55, 0x4c, 0x6f, 0x67, 0x01, 0x12, 0x35];

/// The length of the file's header.
const FILE_HEADER: usize = 16;
/// The length of a message's header.
const HEADER: usize = 3;
/// Every kind of message that the specification has.
const KINDS: &[u8] = b"BFIMPQARDLCSO";
/// How many messages in a row have to make sense after a damaged stretch.
const CONVINCING: usize = 4;
/// How deep one message may be nested in another. PX4 nests one level.
const DEEPEST: usize = 8;
/// The most fields in one message, with each element of an array and each nested message counted, so that a damaged or
/// hostile format can use up neither the memory nor the time.
const MOST_FIELDS: usize = 4096;
/// The longest message, since its length is written with two bytes.
const LONGEST: usize = 65_535;
/// The incompatible features that this reader knows: data that were appended after a crash.
const KNOWN_FEATURES: [u8; 8] = [1, 0, 0, 0, 0, 0, 0, 0];

/// The file asks for a feature that this reader doesn't have.
#[derive(Clone, Copy, Debug, PartialEq, Eq, thiserror::Error)]
#[error("the file has features that this version can't read")]
pub struct Incompatible;

/// The type of a number.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Type {
    I8,
    U8,
    I16,
    U16,
    I32,
    U32,
    I64,
    U64,
    F32,
    F64,
}

impl Type {
    /// The type that the specification calls `name`. A character isn't one, since it is no number.
    fn named(name: &str) -> Option<Self> {
        Some(match name {
            "int8_t" => Self::I8,
            "uint8_t" | "bool" => Self::U8,
            "int16_t" => Self::I16,
            "uint16_t" => Self::U16,
            "int32_t" => Self::I32,
            "uint32_t" => Self::U32,
            "int64_t" => Self::I64,
            "uint64_t" => Self::U64,
            "float" => Self::F32,
            "double" => Self::F64,
            _ => return None,
        })
    }

    /// How many bytes it has.
    const fn size(self) -> usize {
        match self {
            Self::I8 | Self::U8 => 1,
            Self::I16 | Self::U16 => 2,
            Self::I32 | Self::U32 | Self::F32 => 4,
            Self::I64 | Self::U64 | Self::F64 => 8,
        }
    }

    /// The number of this type at `offset`.
    fn read(self, bytes: &[u8], offset: usize) -> Option<f64> {
        Some(match self {
            Self::I8 => f64::from(i8::from_le_bytes(array(bytes, offset)?)),
            Self::U8 => f64::from(byte(bytes, offset)?),
            Self::I16 => f64::from(i16::from_le_bytes(array(bytes, offset)?)),
            Self::U16 => f64::from(u16_at(bytes, offset)?),
            Self::I32 => f64::from(i32::from_le_bytes(array(bytes, offset)?)),
            Self::U32 => f64::from(u32::from_le_bytes(array(bytes, offset)?)),
            Self::I64 => i64::from_le_bytes(array(bytes, offset)?) as f64,
            Self::U64 => u64_at(bytes, offset)? as f64,
            Self::F32 => f64::from(f32::from_le_bytes(array(bytes, offset)?)),
            Self::F64 => f64::from_le_bytes(array(bytes, offset)?),
        })
    }
}

/// One field of a format: a name, its type, and how many there are.
#[derive(Clone, Debug)]
struct Field {
    kind: String,
    name: String,
    /// `None` if it isn't an array.
    count: Option<usize>,
}

impl Field {
    /// Reads a field such as `float[3] gyro_rad`.
    fn parse(field: &str) -> Option<Self> {
        let (kind, name) = field.trim().split_once(' ')?;
        let (kind, count) = match kind.split_once('[') {
            Some((kind, count)) => (kind, Some(count.strip_suffix(']')?.parse().ok()?)),
            None => (kind, None),
        };
        Some(Self {
            kind: kind.to_owned(),
            name: name.trim().to_owned(),
            count,
        })
    }

    /// The size of one element if the field holds no numbers that count, as characters and padding don't.
    fn skipped_size(&self) -> Option<usize> {
        if self.kind == "char" {
            return Some(1);
        }
        Type::named(&self.kind)
            .filter(|_| self.name.starts_with("_padding"))
            .map(Type::size)
    }
}

/// Where each number of a message is.
#[derive(Debug, Default)]
struct Layout {
    names: Vec<String>,
    numbers: Vec<(Type, usize)>,
    /// Where the time is.
    timestamp: Option<usize>,
    /// How many bytes a message has, with its padding.
    size: usize,
    /// How many fields there were so far, as [`MOST_FIELDS`] counts them.
    fields: usize,
}

impl Layout {
    /// The layout of the message called `name`, or `None` if its format doesn't make sense.
    fn of(name: &str, formats: &HashMap<String, Vec<Field>>) -> Option<Self> {
        let mut layout = Self::default();
        layout.add(name, "", formats, 0)?;
        Some(layout)
    }

    /// Adds the fields of the format called `name`, with `prefix` before their names.
    fn add(&mut self, name: &str, prefix: &str, formats: &HashMap<String, Vec<Field>>, depth: usize) -> Option<()> {
        if depth > DEEPEST {
            return None;
        }
        for field in formats.get(name)? {
            if let Some(size) = field.skipped_size() {
                self.count_fields(1)?;
                self.grow(size.checked_mul(field.count.unwrap_or(1))?)?;
                continue;
            }
            self.count_fields(field.count.unwrap_or(1).max(1))?;
            for index in 0..field.count.unwrap_or(1) {
                let element = field.count.map_or_else(String::new, |_| format!("[{index}]"));
                let full_name = format!("{prefix}{}{element}", field.name);
                self.add_one(field, &full_name, formats, depth)?;
            }
        }
        Some(())
    }

    /// Adds one element of `field`, which is called `full_name`.
    fn add_one(
        &mut self,
        field: &Field,
        full_name: &str,
        formats: &HashMap<String, Vec<Field>>,
        depth: usize,
    ) -> Option<()> {
        let Some(kind) = Type::named(&field.kind) else {
            return self.add(&field.kind, &format!("{full_name}."), formats, depth.checked_add(1)?);
        };
        if full_name == "timestamp" {
            self.timestamp = Some(self.size);
        } else {
            self.names.push(full_name.to_owned());
            self.numbers.push((kind, self.size));
        }
        self.grow(kind.size())
    }

    /// Counts `more` fields. `None` if that makes too many.
    fn count_fields(&mut self, more: usize) -> Option<()> {
        self.fields = self.fields.checked_add(more)?;
        (self.fields <= MOST_FIELDS).then_some(())
    }

    /// Makes the message longer by `size` bytes. `None` if no message can be that long.
    fn grow(&mut self, size: usize) -> Option<()> {
        self.size = self.size.checked_add(size)?;
        (self.size <= LONGEST).then_some(())
    }
}

/// A kind of message that the file has data of.
#[derive(Clone, Debug)]
struct Subscription {
    /// `None` if nobody asked for it.
    wanted: Option<(usize, Rc<Layout>)>,
}

/// Reads a file.
#[derive(Debug)]
struct Reader<'a> {
    bytes: &'a [u8],
    wanted: &'a [&'a str],
    formats: HashMap<String, Vec<Field>>,
    subscriptions: HashMap<u16, Subscription>,
    builder: TableBuilder,
    /// Where each appended part starts.
    appended_at: Vec<usize>,
    /// The time of the newest data, in seconds.
    now: f64,
    log: Tables,
}

/// Reads the ULog in `bytes`, with the data of the messages called `wanted`. Whatever else the file has is passed over.
///
/// # Errors
///
/// Returns [`Incompatible`] if the file says that a reader like this one would misunderstand it.
pub fn read(bytes: &[u8], wanted: &[&str]) -> Result<Tables, Incompatible> {
    let mut reader = Reader {
        bytes,
        wanted,
        formats: HashMap::new(),
        subscriptions: HashMap::new(),
        builder: TableBuilder::default(),
        appended_at: Vec::new(),
        now: u64_at(bytes, 8).map_or(0.0, |start| start as f64 / 1e6),
        log: Tables::default(),
    };
    reader.read_flags()?;
    let mut start = FILE_HEADER;
    for end in reader.appended_at.clone().into_iter().chain([bytes.len()]) {
        reader.read_part(start, end);
        start = end;
    }
    reader.log.tables = reader.builder.finish();
    Ok(reader.log)
}

impl Reader<'_> {
    /// Reads the message with the flags, which is the first one if there is one.
    fn read_flags(&mut self) -> Result<(), Incompatible> {
        let Some((b'B', content)) = self.message(FILE_HEADER, self.bytes.len()) else {
            return Ok(());
        };
        let features: [u8; 8] = array(content, 8).unwrap_or_default();
        if features
            .iter()
            .zip(KNOWN_FEATURES)
            .any(|(has, known)| has & !known != 0)
        {
            return Err(Incompatible);
        }
        self.appended_at = [16, 24, 32]
            .into_iter()
            .filter_map(|offset| u64_at(content, offset))
            .filter_map(|offset| usize::try_from(offset).ok())
            .filter(|offset| (FILE_HEADER..self.bytes.len()).contains(offset))
            .collect();
        self.appended_at.sort_unstable();
        Ok(())
    }

    /// The kind and the content of the message at `place`, if it ends before `end`.
    fn message(&self, place: usize, end: usize) -> Option<(u8, &[u8])> {
        let length = usize::from(u16_at(self.bytes, place)?);
        let kind = byte(self.bytes, place.checked_add(2)?)?;
        let start = place.checked_add(HEADER)?;
        let stop = start.checked_add(length)?;
        let content = self.bytes.get(start..stop).filter(|_| stop <= end)?;
        Some((kind, content))
    }

    /// Whether a few messages in a row from `place` on make sense, or all up to `end`.
    fn makes_sense(&self, mut place: usize, end: usize) -> bool {
        for _ in 0..CONVINCING {
            if place == end {
                return true;
            }
            let Some((kind, content)) = self.message(place, end) else {
                return false;
            };
            if !KINDS.contains(&kind) || !self.fits(kind, content) {
                return false;
            }
            place = place.saturating_add(HEADER).saturating_add(content.len());
        }
        true
    }

    /// Whether `content` can be that of a message of this `kind`.
    fn fits(&self, kind: u8, content: &[u8]) -> bool {
        match kind {
            b'D' => u16_at(content, 0).is_some_and(|id| self.subscriptions.contains_key(&id)),
            b'O' => content.len() == 2,
            b'S' => content.len() == 8,
            _ => !content.is_empty(),
        }
    }

    /// Reads the messages from `start` to `end`.
    fn read_part(&mut self, start: usize, end: usize) {
        let mut place = start;
        while place < end {
            let next = self.message(place, end).and_then(|(kind, content)| {
                let next = place.checked_add(HEADER)?.checked_add(content.len())?;
                // A kind that isn't known may be new. It may also be damage, and then what follows makes no sense.
                let believable = if KINDS.contains(&kind) {
                    self.fits(kind, content)
                } else {
                    self.makes_sense(next, end)
                };
                believable.then_some((kind, place.checked_add(HEADER)?..next))
            });
            if let Some((kind, range)) = next {
                place = range.end;
                self.take(kind, range);
            } else {
                place = self.pass_over(place, end);
            }
        }
    }

    /// The next place after `place` from which on messages make sense. Counts what is in between.
    fn pass_over(&mut self, place: usize, end: usize) -> usize {
        let from = place.saturating_add(1);
        let next = (from..end).find(|next| self.makes_sense(*next, end));
        let Damage {
            skipped_bytes,
            cut_short,
        } = &mut self.log.damage;
        if next.is_some() {
            *skipped_bytes = skipped_bytes.saturating_add(next.unwrap_or(end).saturating_sub(place));
        } else {
            *cut_short = true;
        }
        next.unwrap_or(end)
    }

    /// Takes in the message of this `kind` whose content is at `range`.
    fn take(&mut self, kind: u8, range: std::ops::Range<usize>) {
        let Some(content) = self.bytes.get(range) else {
            return;
        };
        match kind {
            b'F' => self.take_format(content),
            b'I' => self.take_information(content),
            b'P' => self.take_parameter(content),
            b'A' => self.take_subscription(content),
            b'D' => self.take_data(content),
            b'L' => self.take_text(content, 1),
            b'C' => self.take_text(content, 3),
            b'O' => self.take_dropout(content),
            _ => {}
        }
    }

    fn take_format(&mut self, content: &[u8]) {
        let text = text(content);
        let Some((name, fields)) = text.split_once(':') else {
            return;
        };
        let fields = fields.split(';').filter_map(Field::parse).collect();
        self.formats.insert(name.to_owned(), fields);
    }

    fn take_information(&mut self, content: &[u8]) {
        let Some((key, value)) = key_and_value(content) else {
            return;
        };
        let Some((kind, name)) = key.split_once(' ') else {
            return;
        };
        let value = Type::named(kind).map_or_else(
            || kind.starts_with("char").then(|| text(value)),
            |kind| kind.read(value, 0).map(|number| number.to_string()),
        );
        if let Some(value) = value {
            self.log.information.insert(name.to_owned(), value);
        }
    }

    fn take_parameter(&mut self, content: &[u8]) {
        let Some((key, value)) = key_and_value(content) else {
            return;
        };
        let number = key
            .split_once(' ')
            .and_then(|(kind, name)| Some((name, Type::named(kind)?.read(value, 0)?)));
        if let Some((name, number)) = number {
            self.log.parameters.entry(name.to_owned()).or_insert(number);
        }
    }

    fn take_subscription(&mut self, content: &[u8]) {
        let (Some(instance), Some(id)) = (byte(content, 0), u16_at(content, 1)) else {
            return;
        };
        let name = text(content.get(3..).unwrap_or_default());
        let layout = self
            .wanted
            .contains(&name.as_str())
            .then(|| Layout::of(&name, &self.formats))
            .flatten();
        let wanted = layout.map(|layout| {
            let names = layout.names.iter().map(String::as_str);
            (self.builder.place(&name, instance, names), Rc::new(layout))
        });
        self.subscriptions.insert(id, Subscription { wanted });
    }

    fn take_data(&mut self, content: &[u8]) {
        let subscription = u16_at(content, 0).and_then(|id| self.subscriptions.get(&id));
        let Some(Subscription {
            wanted: Some((table, layout)),
        }) = subscription
        else {
            return;
        };
        let data = content.get(2..).unwrap_or_default();
        let Some(time) = layout.timestamp.and_then(|offset| u64_at(data, offset)) else {
            return;
        };
        // The padding at the end isn't written, so a message can be shorter than its layout. A number that isn't there
        // means that the message is damaged.
        let numbers: Option<Vec<f64>> = layout
            .numbers
            .iter()
            .map(|(kind, offset)| kind.read(data, *offset))
            .collect();
        let Some(numbers) = numbers.filter(|_| data.len() <= layout.size) else {
            self.log.damage.skipped_bytes = self.log.damage.skipped_bytes.saturating_add(content.len());
            return;
        };
        self.now = time as f64 / 1e6;
        self.builder.add(*table, time, numbers.into_iter());
    }

    /// Takes in a message in words, whose time is at `offset`.
    fn take_text(&mut self, content: &[u8], offset: usize) {
        let (Some(time), Some(words)) = (u64_at(content, offset), content.get(offset.saturating_add(8)..)) else {
            return;
        };
        self.log.texts.push(Text {
            time: time as f64 / 1e6,
            text: text(words),
        });
    }

    fn take_dropout(&mut self, content: &[u8]) {
        if let Some(milliseconds) = u16_at(content, 0) {
            self.log.losses.push(Loss {
                time: self.now,
                duration: f64::from(milliseconds) / 1e3,
            });
        }
    }
}

/// The key of an information or a parameter, such as `float EKF2_GPS_DELAY`, and the bytes of its value.
fn key_and_value(content: &[u8]) -> Option<(String, &[u8])> {
    let length = usize::from(byte(content, 0)?);
    let (key, value) = content.get(1..)?.split_at_checked(length)?;
    Some((text(key), value))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The layout of the message `a` in a file with these `formats`.
    fn layout(formats: &[(&str, &str)]) -> Option<Layout> {
        let formats = formats
            .iter()
            .map(|(name, fields)| {
                let fields = fields.split(';').filter_map(Field::parse).collect();
                ((*name).to_owned(), fields)
            })
            .collect();
        Layout::of("a", &formats)
    }

    #[test]
    fn characters_and_padding_only_take_room() {
        let layout = layout(&[("a", "uint64_t timestamp;char[10] name;uint8_t[6] _padding0;float[2] x")]).unwrap();
        assert_eq!(layout.names, ["x[0]", "x[1]"]);
        assert_eq!(layout.numbers, [(Type::F32, 24), (Type::F32, 28)]);
        assert_eq!((layout.timestamp, layout.size), (Some(0), 32));
    }

    #[test]
    fn a_format_that_is_too_large_is_refused_at_once() {
        // Going through any of these one by one would take hours.
        assert!(layout(&[("a", "char[18446744073709551615] x")]).is_none());
        assert!(layout(&[("a", "uint64_t[18446744073709551615] _padding0")]).is_none());
        assert!(layout(&[("a", "float[18446744073709551615] x")]).is_none());
        assert!(layout(&[("a", "b[18446744073709551615] x"), ("b", "")]).is_none());
        let nested = [("a", "b[4000] x"), ("b", "c[4000] x"), ("c", "d[4000] x"), ("d", "")];
        assert!(layout(&nested).is_none());
        assert!(layout(&[("a", "a x")]).is_none(), "it holds itself");
    }
}
