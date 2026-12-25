//! Writes PX4's log format, [ULog](https://docs.px4.io/main/en/dev_log/ulog_file_format.html).

/// One message with data, still without its place in the file.
#[derive(Debug)]
struct Row {
    time_us: u64,
    content: Vec<u8>,
}

/// Collects topics and parameters, and makes a ULog of them.
///
/// Every field is a `double`, which PX4 itself uses for few of them. A reader has to go by the type in the file.
#[derive(Debug, Default)]
pub struct UlogWriter {
    definitions: Vec<u8>,
    subscriptions: Vec<u8>,
    rows: Vec<Row>,
    topics: u16,
}

impl UlogWriter {
    /// A log of this `release` of PX4: major, minor, patch and 255 for a finished release.
    pub fn new(release: [u8; 4]) -> Self {
        let mut writer = Self::default();
        let number = u32::from_be_bytes(release).to_le_bytes();
        writer.define(b'I', "uint32_t ver_sw_release", &number);
        writer.define(b'I', "char[8] ver_hw", b"MADE_UP1");
        writer
    }

    /// Adds a whole number as a parameter.
    pub fn parameter(&mut self, name: &str, number: i32) {
        self.define(b'P', &format!("int32_t {name}"), &number.to_le_bytes());
    }

    fn define(&mut self, kind: u8, key: &str, value: &[u8]) {
        let length = u8::try_from(key.len()).unwrap_or(u8::MAX);
        let content = [&[length], key.as_bytes(), value].concat();
        self.definitions.extend(message(kind, &content));
    }

    /// Adds the topic called `name` with these `fields`. Each row has its time in microseconds, and a number for each
    /// field.
    pub fn topic(&mut self, name: &str, fields: &[&str], rows: impl IntoIterator<Item = (u64, Vec<f64>)>) {
        let described: Vec<String> = fields.iter().map(|field| format!("double {field};")).collect();
        let format = format!("{name}:uint64_t timestamp;{}", described.concat());
        self.definitions.extend(message(b'F', format.as_bytes()));
        let number = self.topics.to_le_bytes();
        self.topics = self.topics.saturating_add(1);
        let subscription = [&[0], number.as_slice(), name.as_bytes()].concat();
        self.subscriptions.extend(message(b'A', &subscription));
        self.rows.extend(rows.into_iter().map(|(time_us, numbers)| {
            let mut content = number.to_vec();
            content.extend(time_us.to_le_bytes());
            content.extend(numbers.iter().flat_map(|number| number.to_le_bytes()));
            Row { time_us, content }
        }));
    }

    /// The file. Its rows are in the order of time, but those of one topic stay in the order in which they came.
    pub fn finish(mut self) -> Vec<u8> {
        self.rows.sort_by_key(|row| row.time_us);
        self.finish_unsorted()
    }

    /// The file with its rows in the order in which they came.
    pub fn finish_unsorted(self) -> Vec<u8> {
        let mut file = b"ULog\x01\x12\x35\x01".to_vec();
        file.extend(0_u64.to_le_bytes());
        file.extend(self.definitions);
        file.extend(self.subscriptions);
        file.extend(self.rows.iter().flat_map(|row| message(b'D', &row.content)));
        file
    }
}

/// A message of this `kind`.
fn message(kind: u8, content: &[u8]) -> Vec<u8> {
    let length = u16::try_from(content.len()).unwrap_or(u16::MAX);
    [&length.to_le_bytes(), [kind].as_slice(), content].concat()
}
