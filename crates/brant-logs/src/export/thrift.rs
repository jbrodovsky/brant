//! The compact protocol of Apache Thrift, in which Parquet writes what it says about its data.

/// The kinds of fields that Parquet's descriptions need, with their numbers in the protocol.
#[derive(Clone, Copy, Debug)]
#[repr(u8)]
pub(super) enum Kind {
    Int32 = 5,
    Int64 = 6,
    Binary = 8,
    List = 9,
    Struct = 12,
}

/// The fields of a struct, which have to be added in the order of their numbers, at most 15 apart.
#[derive(Clone, Debug, Default)]
pub(super) struct Fields {
    bytes: Vec<u8>,
    last: u8,
}

impl Fields {
    fn field(mut self, number: u8, kind: Kind) -> Self {
        let step = number.saturating_sub(self.last);
        self.bytes.push((step << 4) | kind as u8);
        self.last = number;
        self
    }

    pub(super) fn int32(self, number: u8, value: i32) -> Self {
        let mut fields = self.field(number, Kind::Int32);
        push_int(&mut fields.bytes, i64::from(value));
        fields
    }

    pub(super) fn int64(self, number: u8, value: i64) -> Self {
        let mut fields = self.field(number, Kind::Int64);
        push_int(&mut fields.bytes, value);
        fields
    }

    pub(super) fn binary(self, number: u8, value: &[u8]) -> Self {
        let mut fields = self.field(number, Kind::Binary);
        fields.bytes.extend(binary(value));
        fields
    }

    pub(super) fn structure(self, number: u8, value: Self) -> Self {
        let mut fields = self.field(number, Kind::Struct);
        fields.bytes.extend(value.finish());
        fields
    }

    /// A list of `items`, which are written already and all of one `kind`.
    pub(super) fn list(self, number: u8, kind: Kind, items: &[Vec<u8>]) -> Self {
        let mut fields = self.field(number, Kind::List);
        if let Ok(count @ 0..=14) = u8::try_from(items.len()) {
            fields.bytes.push((count << 4) | kind as u8);
        } else {
            fields.bytes.push(0xF0 | kind as u8);
            push_unsigned(&mut fields.bytes, items.len() as u64);
        }
        fields.bytes.extend(items.iter().flatten());
        fields
    }

    /// The bytes of the whole struct.
    pub(super) fn finish(mut self) -> Vec<u8> {
        self.bytes.push(0);
        self.bytes
    }
}

/// An integer, as an item of a list.
pub(super) fn int(value: i32) -> Vec<u8> {
    let mut bytes = Vec::new();
    push_int(&mut bytes, i64::from(value));
    bytes
}

/// Bytes with their number before them, as an item of a list.
pub(super) fn binary(value: &[u8]) -> Vec<u8> {
    let mut bytes = Vec::new();
    push_unsigned(&mut bytes, value.len() as u64);
    bytes.extend_from_slice(value);
    bytes
}

/// Adds a signed integer, so that one near 0 is short whatever its sign.
fn push_int(bytes: &mut Vec<u8>, value: i64) {
    push_unsigned(bytes, ((value << 1) ^ (value >> 63)).cast_unsigned());
}

/// Adds `value`, 7 bits in each byte, the lowest first. All bytes but the last have their highest bit set.
pub(super) fn push_unsigned(bytes: &mut Vec<u8>, mut value: u64) {
    loop {
        let [low, ..] = value.to_le_bytes();
        value >>= 7;
        if value == 0 {
            bytes.push(low & 0x7F);
            return;
        }
        bytes.push(low | 0x80);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn integers_are_as_the_protocol_says() {
        for (value, bytes) in [(0, vec![0]), (-1, vec![1]), (1, vec![2]), (150, vec![0xAC, 2])] {
            assert_eq!(int(value), bytes, "{value}");
        }
    }

    #[test]
    fn a_struct_has_steps_between_its_fields_and_ends_with_0() {
        let inner = Fields::default().binary(1, b"ab");
        let bytes = Fields::default().int32(1, 1).structure(4, inner).finish();
        assert_eq!(bytes, [0x15, 2, 0x3C, 0x18, 2, b'a', b'b', 0, 0]);
    }

    #[test]
    fn a_long_list_has_its_length_after_its_kind() {
        let list = |count| Fields::default().list(1, Kind::Int32, &vec![int(1); count]).finish();
        assert_eq!(list(2), [0x19, 0x25, 2, 2, 0]);
        assert_eq!(list(15)[..4], [0x19, 0xF5, 15, 2]);
    }
}
