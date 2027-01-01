//! Brings a mission over from a ground station, item by item. The vehicle's side asks for each.

use crate::MOST_ITEMS;
use mavlink::dialects::common::MISSION_ITEM_INT_DATA;
use strapdown::Micros;

use super::Items;
use crate::mavlink::reader::Peer;

/// How long an item can take, and how often it is asked for.
const PATIENCE: Micros = Micros(1_000_000);
const TRIES: u8 = 5;

/// A mission of which some items are missing.
#[derive(Debug, Clone, Copy)]
pub(in crate::mavlink) struct Transfer {
    pub(in crate::mavlink) from: Peer,
    pub(in crate::mavlink) items: Items,
    count: u16,
    asked_at: Micros,
    tries: u8,
}

/// What comes next in a transfer.
#[derive(Debug, Clone, Copy)]
pub(in crate::mavlink) enum Next {
    /// Ask for the item with this number.
    Ask(u16),
    /// All items are there.
    Complete,
    /// Wait.
    Nothing,
    /// The ground station doesn't answer any more.
    GivenUp,
}

impl Transfer {
    /// One of `count` items. `None` if there is no room for so many.
    pub(in crate::mavlink) fn new(from: Peer, count: u16, now: Micros) -> Option<Self> {
        (usize::from(count) <= MOST_ITEMS).then(|| Self {
            from,
            items: Items::default(),
            count,
            asked_at: now,
            tries: 1,
        })
    }

    /// The number of the item that is needed next.
    pub(in crate::mavlink) fn wanted(&self) -> u16 {
        self.items.count()
    }

    /// Takes `item`. One that comes a second time changes nothing.
    pub(in crate::mavlink) fn hear(&mut self, now: Micros, item: &MISSION_ITEM_INT_DATA) -> Next {
        if item.seq != self.wanted() {
            return Next::Nothing;
        }
        self.items.push(item.into());
        if self.wanted() == self.count {
            return Next::Complete;
        }
        self.asked_at = now;
        self.tries = 1;
        Next::Ask(self.wanted())
    }

    /// Asks again if the answer takes too long.
    pub(in crate::mavlink) fn step(&mut self, now: Micros) -> Next {
        if now.since(self.asked_at).is_none_or(|age| age < PATIENCE) {
            return Next::Nothing;
        }
        if self.tries >= TRIES {
            return Next::GivenUp;
        }
        self.tries = self.tries.saturating_add(1);
        self.asked_at = now;
        Next::Ask(self.wanted())
    }
}
