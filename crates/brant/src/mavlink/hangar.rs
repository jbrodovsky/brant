//! The mission that the vehicle is to fly, on both sides: as the ground station wrote it, and as the vehicle has it.

use crate::msgs::{mission_checksum, upload};
use brant_msgs::message::MissionAnswer;
use strapdown::Micros;

use crate::mavlink::mission::{Flyable, Items, Refused, StartPlace, convert, has_moved};
use crate::mavlink::reader::Peer;
use crate::mavlink::voice::Output;

/// How long the vehicle has for its answer, and how often it gets the mission before that is given up.
const PATIENCE: Micros = Micros(1_000_000);
const TRIES: u8 = 5;

/// A mission that has been sent to the vehicle.
#[derive(Debug, Clone, Copy)]
struct Load {
    /// The new items, if a ground station has sent some, and which one.
    order: Option<(Items, Peer)>,
    flyable: Flyable,
    sent_at: Micros,
    tries: u8,
}

/// What became of a mission that a ground station has sent.
#[derive(Debug, Clone, Copy)]
pub(super) enum Loading {
    /// The vehicle has it.
    Done(Peer),
    /// The vehicle doesn't take it.
    Refused(Peer, brant_msgs::message::MissionRefusal),
    /// No ground station waits for this.
    Nothing,
}

/// Keeps the mission, and brings it to the vehicle.
///
/// MAVLink gives places on the Earth or in the vehicle's local frame, and Brant wants them from its start. So a vehicle that has been moved gets its
/// mission again, with other numbers.
#[derive(Debug, Clone)]
pub(super) struct Hangar {
    loiter_radius_m: f64,
    items: Items,
    /// What the vehicle has of these items. `None` if that is something else.
    loaded: Option<Flyable>,
    load: Option<Load>,
}

impl Hangar {
    /// One without a mission.
    pub(super) fn new(loiter_radius_m: f64) -> Self {
        Self {
            loiter_radius_m,
            items: Items::default(),
            loaded: None,
            load: None,
        }
    }

    pub(super) const fn items(&self) -> &Items {
        &self.items
    }

    /// The number that the ground station shows for the vehicle's item with this one.
    pub(super) fn number_of(&self, item: u8) -> u8 {
        self.loaded.as_ref().map_or(item, |loaded| loaded.number_of(item))
    }

    /// What keeps the vehicle from flying what the ground station shows.
    pub(super) const fn why_not_ready(&self) -> Option<&'static str> {
        if self.load.is_some() {
            return Some("the mission is still on its way to the vehicle");
        }
        if self.items.is_empty() {
            return Some("it has no mission");
        }
        match self.loaded {
            Some(_) => None,
            None => Some("the vehicle doesn't have this mission. Send it again"),
        }
    }

    pub(super) fn is_loading_for_somebody(&self) -> bool {
        self.load.is_some_and(|load| load.order.is_some())
    }

    /// Sends the `items` of a ground station to a vehicle that would start at `start`.
    pub(super) fn load(
        &mut self,
        now: Micros,
        by: Peer,
        items: &Items,
        start: StartPlace,
        out: &mut impl FnMut(Output),
    ) -> Result<(), Refused> {
        let flyable = convert(items, start, self.loiter_radius_m)?;
        self.send(now, Some((items, by)), &flyable, out);
        Ok(())
    }

    fn send(&mut self, now: Micros, order: Option<(&Items, Peer)>, flyable: &Flyable, out: &mut impl FnMut(Output)) {
        self.load = Some(Load {
            order: order.map(|(items, by)| (*items, by)),
            flyable: *flyable,
            sent_at: now,
            tries: 1,
        });
        upload(&flyable.mission).for_each(|item| out(Output::Vehicle(item)));
    }

    /// Sends the mission again if the vehicle has been moved to another `start`.
    pub(super) fn follow(
        &mut self,
        now: Micros,
        start: StartPlace,
        out: &mut impl FnMut(Output),
    ) -> Result<(), Refused> {
        let Some(loaded) = self.loaded.filter(|_| self.load.is_none()) else {
            return Ok(());
        };
        if !has_moved(&loaded.start, &start) {
            return Ok(());
        }
        // What the vehicle has isn't what the ground station shows any more.
        self.loaded = None;
        let flyable = convert(&self.items, start, self.loiter_radius_m)?;
        self.send(now, None, &flyable, out);
        Ok(())
    }

    /// Sends the mission to a vehicle that has forgotten it.
    pub(super) fn load_again(&mut self, now: Micros, out: &mut impl FnMut(Output)) {
        if self.load.is_none()
            && let Some(loaded) = self.loaded.take()
        {
            self.send(now, None, &loaded, out);
        }
    }

    /// Takes in the answer of the vehicle.
    pub(super) fn hear(&mut self, now: Micros, answer: &MissionAnswer, out: &mut impl FnMut(Output)) -> Loading {
        use brant_msgs::message::MissionRefusal;
        let is_this = |load: &mut Load| mission_checksum(&load.flyable.mission) == answer.mission;
        let Some(load) = self.load.take_if(is_this) else {
            return Loading::Nothing;
        };
        match (answer.result, load.order) {
            (Err(MissionRefusal::WrongChecksum), _) if load.tries < TRIES => {
                self.load = Some(load);
                self.repeat(now, out);
                Loading::Nothing
            }
            (Err(refusal), Some((_, by))) => Loading::Refused(by, refusal),
            // It has been armed meanwhile, for the mission that it had.
            (Err(_), None) => Loading::Nothing,
            (Ok(()), order) => {
                self.loaded = Some(load.flyable);
                let Some((items, by)) = order else {
                    return Loading::Nothing;
                };
                self.items = items;
                Loading::Done(by)
            }
        }
    }

    /// Sends the mission again if the vehicle takes too long. Returns who has to hear that it is given up.
    pub(super) fn step(&mut self, now: Micros, out: &mut impl FnMut(Output)) -> Option<Peer> {
        let load = self.load.as_ref()?;
        if now.since(load.sent_at).is_none_or(|age| age < PATIENCE) {
            return None;
        }
        if load.tries < TRIES {
            self.repeat(now, out);
            return None;
        }
        // The vehicle may have it nevertheless.
        self.loaded = None;
        self.load.take()?.order.map(|(_, by)| by)
    }

    fn repeat(&mut self, now: Micros, out: &mut impl FnMut(Output)) {
        if let Some(load) = &mut self.load {
            load.sent_at = now;
            load.tries = load.tries.saturating_add(1);
            upload(&load.flyable.mission).for_each(|item| out(Output::Vehicle(item)));
        }
    }
}
