//! Writes ArduPilot's log format, DataFlash.

/// How each message begins.
const START: [u8; 2] = [0xA3, 0x95];
/// The number of the message that describes the others, and its length.
const DESCRIPTION: u8 = 128;
const DESCRIPTION_LENGTH: u8 = 89;

/// Makes a DataFlash log, message by message.
#[derive(Debug)]
pub struct DataFlashWriter {
    bytes: Vec<u8>,
    /// The kinds of messages so far. Their place gives their number.
    names: Vec<String>,
}

impl Default for DataFlashWriter {
    fn default() -> Self {
        Self::new()
    }
}

impl DataFlashWriter {
    /// An empty log.
    pub fn new() -> Self {
        let mut writer = Self {
            bytes: Vec::new(),
            names: Vec::new(),
        };
        writer.describe(
            DESCRIPTION,
            DESCRIPTION_LENGTH,
            "FMT",
            "BBnNZ",
            "Type,Length,Name,Format,Columns",
        );
        writer
    }

    /// Adds a message called `name`. Its fields are a time in microseconds, and then `columns`, whose types are the
    /// letters in `format`, and whose bytes are in `content`.
    pub fn message(&mut self, name: &str, format: &str, columns: &str, time_us: u64, content: &[u8]) {
        let place = self.names.iter().position(|other| other == name).unwrap_or_else(|| {
            self.names.push(name.to_owned());
            let place = self.names.len().saturating_sub(1);
            // The start with the number, and the time.
            let length = u8::try_from(content.len()).unwrap_or(u8::MAX).saturating_add(11);
            let columns = format!("TimeUS,{columns}");
            self.describe(number(place), length, name, &format!("Q{format}"), &columns);
            place
        });
        self.bytes.extend(START);
        self.bytes.push(number(place));
        self.bytes.extend(time_us.to_le_bytes());
        self.bytes.extend(content);
    }

    /// Adds a message whose fields are all of the type `f`.
    pub fn floats(&mut self, name: &str, columns: &str, time_us: u64, numbers: &[f32]) {
        let content: Vec<u8> = numbers.iter().flat_map(|number| number.to_le_bytes()).collect();
        self.message(name, &"f".repeat(numbers.len()), columns, time_us, &content);
    }

    /// Adds a parameter.
    pub fn parameter(&mut self, name: &str, number: f32) {
        let content = [padded::<16>(name).as_slice(), &number.to_le_bytes()].concat();
        self.message("PARM", "Nf", "Name,Value", 0, &content);
    }

    /// The file.
    pub fn finish(self) -> Vec<u8> {
        self.bytes
    }

    fn describe(&mut self, number: u8, length: u8, name: &str, format: &str, columns: &str) {
        self.bytes.extend(START);
        self.bytes.extend([DESCRIPTION, number, length]);
        self.bytes.extend(padded::<4>(name));
        self.bytes.extend(padded::<16>(format));
        self.bytes.extend(padded::<64>(columns));
    }
}

/// The number of the kind of message at this `place`.
fn number(place: usize) -> u8 {
    u8::try_from(place).unwrap_or(0).saturating_add(1)
}

/// `text` with zeros behind it, or cut.
fn padded<const LENGTH: usize>(text: &str) -> [u8; LENGTH] {
    let mut padded = [0; LENGTH];
    for (place, byte) in padded.iter_mut().zip(text.bytes()) {
        *place = byte;
    }
    padded
}
