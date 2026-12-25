//! Whether a device is working.

use strapdown::Micros;

/// What a device is doing, as far as its bytes show.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LinkState {
    /// Nothing has come from it yet.
    Waiting,
    /// It sends what it should.
    Working,
    /// Nothing comes any more.
    Silent {
        /// When the last byte came.
        since: Micros,
    },
    /// Bytes come, but they make no sense. The baud rate may be wrong, or it is another device.
    Garbled {
        /// When the last good message came, or the first byte if there was none.
        since: Micros,
    },
}

/// Watches what comes from a device. A driver tells it of each byte and of each good message.
#[derive(Clone, Copy, Debug)]
pub struct Link {
    patience: Micros,
    last_byte: Option<Micros>,
    /// The last good message, or the first byte before there was one.
    good_since: Option<Micros>,
}

impl Link {
    /// The link to a device that sends a good message at least once in `patience`.
    pub const fn new(patience: Micros) -> Self {
        Self {
            patience,
            last_byte: None,
            good_since: None,
        }
    }

    /// A byte came.
    pub fn byte(&mut self, now: Micros) {
        self.last_byte = Some(now);
        self.good_since.get_or_insert(now);
    }

    /// A message was complete and right.
    pub const fn message(&mut self, now: Micros) {
        self.good_since = Some(now);
    }

    /// What the device is doing now.
    pub fn state(&self, now: Micros) -> LinkState {
        let (Some(last_byte), Some(good_since)) = (self.last_byte, self.good_since) else {
            return LinkState::Waiting;
        };
        let is_over = |since: Micros| now.since(since).is_some_and(|passed| passed > self.patience);
        if is_over(last_byte) {
            LinkState::Silent { since: last_byte }
        } else if is_over(good_since) {
            LinkState::Garbled { since: good_since }
        } else {
            LinkState::Working
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{Link, LinkState};
    use strapdown::Micros;

    #[test]
    fn says_what_the_device_does() {
        let mut link = Link::new(Micros(100));
        assert_eq!(link.state(Micros(1_000)), LinkState::Waiting);
        link.byte(Micros(1_000));
        link.message(Micros(1_000));
        assert_eq!(link.state(Micros(1_100)), LinkState::Working);
        assert_eq!(link.state(Micros(1_101)), LinkState::Silent { since: Micros(1_000) });
        link.byte(Micros(1_150));
        assert_eq!(link.state(Micros(1_150)), LinkState::Garbled { since: Micros(1_000) });
    }
}
