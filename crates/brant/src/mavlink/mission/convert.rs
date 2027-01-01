//! Turns the items of a ground station into those that Brant flies.
//!
//! An item can become two. A take-off with a place is one, since Brant climbs where it stands and flies there then. What
//! Brant can't do as it is written is refused, and not done in another way.

use core::fmt;

use crate::{MOST_ITEMS, Mission, MissionItem};
use brant_msgs::message::Place;
use mavlink::dialects::common::{MavCmd, MavFrame, MavMissionResult};
use strapdown::nalgebra::{Vector2, Vector3};
use strapdown::uom::si::f64::{Length, Time};
use strapdown::uom::si::{length, time};
use strapdown::{NavError, TangentPlane};

use super::{Item, Items};
use crate::mavlink::settings::Origin;

/// Two places that are closer than this are one, in metres. `brant` flies no shorter way.
const SAME_PLACE: f64 = 1.0;
/// The same for the start of a vehicle in a local frame.
const SAME_PLACE_IN_A_ROOM: f64 = 0.1;
/// A metre of an item in a local frame.
const PER_METRE: f64 = 1e4;
/// If a take-off names a place this close, the vehicle climbs where it stands, in metres. In a local frame, that is [`SAME_PLACE`].
const BESIDE_THE_START: f64 = 10.0;
/// How far from the start a place can be, in metres. This is to find mistakes, not what a vehicle can fly.
const FARTHEST: f64 = 100_000.0;
/// This stands for a latitude, a longitude or a place in a local frame that isn't given.
const NOT_GIVEN: i32 = i32::MAX;

/// `MAV_FRAME_GLOBAL_RELATIVE_ALT_INT`. It is deprecated and means the same as the one without `INT`, and ground stations
/// send it.
const RELATIVE_ALT_INT: u32 = 6;

/// Why a mission of a ground station can't be flown.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(in crate::mavlink) struct Refused {
    /// Which item is wrong. The first is zero. `None` if it is the mission as a whole.
    pub(in crate::mavlink) sequence: Option<u16>,
    pub(in crate::mavlink) result: MavMissionResult,
    reason: &'static str,
}

impl Refused {
    pub(in crate::mavlink) const fn item(sequence: u16, result: MavMissionResult, reason: &'static str) -> Self {
        Self {
            sequence: Some(sequence),
            result,
            reason,
        }
    }

    pub(in crate::mavlink) const fn whole(result: MavMissionResult, reason: &'static str) -> Self {
        Self {
            sequence: None,
            result,
            reason,
        }
    }
}

impl fmt::Display for Refused {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if let Some(sequence) = self.sequence {
            write!(f, "item {}: ", number_of(sequence))?;
        }
        f.write_str(self.reason)
    }
}

/// How a ground station counts the item with this `sequence` for people.
pub(in crate::mavlink) const fn number_of(sequence: u16) -> u16 {
    sequence.saturating_add(1)
}

/// A mission that the vehicle can get, and which items of the ground station its items are from.
#[derive(Debug, Clone, Copy)]
pub(in crate::mavlink) struct Flyable {
    pub(in crate::mavlink) mission: Mission,
    sequences: [u16; MOST_ITEMS],
    /// From where its places are measured.
    pub(in crate::mavlink) start: StartPlace,
}

impl Flyable {
    /// The number that the ground station shows for the vehicle's item with this number, counted from 1 too.
    pub(in crate::mavlink) fn number_of(&self, item: u8) -> u8 {
        let sequence = usize::from(item)
            .checked_sub(1)
            .and_then(|place| self.sequences.get(place));
        sequence.map_or(item, |sequence| u8::try_from(number_of(*sequence)).unwrap_or(u8::MAX))
    }
}

/// From where the places of a mission are measured: where the vehicle stands.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(in crate::mavlink) enum StartPlace {
    Geodetic(Origin),
    /// To the north, to the east and down from the origin of the vehicle's own frame, in metres.
    Local(Vector3<f64>),
}

impl From<&Place> for StartPlace {
    fn from(place: &Place) -> Self {
        match *place {
            Place::Geodetic {
                latitude_deg,
                longitude_deg,
                height_m,
            } => Self::Geodetic(Origin {
                latitude_deg,
                longitude_deg,
                height_m: f64::from(height_m),
            }),
            Place::Local { position_ned_m } => Self::Local(Vector3::from(position_ned_m).cast()),
        }
    }
}

/// Whether the two are so far apart that a mission has to be converted anew. In a room, small ways count.
pub(in crate::mavlink) fn has_moved(from: &StartPlace, to: &StartPlace) -> bool {
    match (from, to) {
        (StartPlace::Geodetic(from), StartPlace::Geodetic(to)) => has_moved_on_the_earth(from, to),
        (StartPlace::Local(from), StartPlace::Local(to)) => !is_within(SAME_PLACE_IN_A_ROOM, (to - from).norm()),
        _ => true,
    }
}

/// Whether a distance is at most this. One that isn't a number isn't.
fn is_within(most: f64, distance: f64) -> bool {
    distance <= most
}

fn has_moved_on_the_earth(from: &Origin, to: &Origin) -> bool {
    let distance = from.to_geodetic().and_then(|from| {
        let to = to.to_geodetic()?;
        Ok((to.to_ecef() - from.to_ecef()).norm())
    });
    !distance.is_ok_and(|distance| is_within(SAME_PLACE, distance.get::<length::meter>()))
}

/// The mission of these `items` for a vehicle that starts at `start`. A loiter without a radius gets that of
/// `loiter_radius_m`.
pub(in crate::mavlink) fn convert(items: &Items, start: StartPlace, loiter_radius_m: f64) -> Result<Flyable, Refused> {
    let mut route = Route::new(start, loiter_radius_m).map_err(|_| {
        Refused::whole(
            MavMissionResult::MAV_MISSION_ERROR,
            "the start of the vehicle is no place",
        )
    })?;
    for (sequence, item) in (0..).zip(items.iter()) {
        route
            .add(sequence, item)
            .map_err(|(result, reason)| Refused::item(sequence, result, reason))?;
    }
    route.finish()
}

/// What is wrong with an item.
type Wrong = (MavMissionResult, &'static str);

const NO_ROOM: Wrong = (
    MavMissionResult::MAV_MISSION_NO_SPACE,
    "Brant can't fly that many. A return, a hold at a waypoint and a landing elsewhere count twice",
);

/// The part of a mission that has been converted.
struct Route {
    /// Has its origin at the start. `None` in a local frame.
    plane: Option<TangentPlane>,
    start: StartPlace,
    loiter_radius_m: f64,
    items: [MissionItem; MOST_ITEMS],
    sequences: [u16; MOST_ITEMS],
    count: usize,
    /// The last place, to the north and to the east of the start, and its height above it.
    place: Vector2<f64>,
    height: f64,
}

impl Route {
    fn new(start: StartPlace, loiter_radius_m: f64) -> Result<Self, NavError> {
        let plane = match start {
            StartPlace::Geodetic(origin) => Some(TangentPlane::new(origin.to_geodetic()?)),
            StartPlace::Local(place) if place.iter().all(|number| number.is_finite()) => None,
            StartPlace::Local(_) => return Err(NavError::NonFinite { what: "start" }),
        };
        Ok(Self {
            plane,
            start,
            loiter_radius_m,
            items: [MissionItem::Land; MOST_ITEMS],
            sequences: [0; MOST_ITEMS],
            count: 0,
            place: Vector2::zeros(),
            height: 0.0,
        })
    }

    /// Adds what an item of the ground station asks for.
    fn add(&mut self, sequence: u16, item: &Item) -> Result<(), Wrong> {
        if item.autocontinue == 0 {
            let reason = "Brant doesn't stop after an item. Use a loiter, or tell it to hold";
            return Err((MavMissionResult::MAV_MISSION_UNSUPPORTED, reason));
        }
        match item.command {
            MavCmd::MAV_CMD_NAV_TAKEOFF => self.take_off(sequence, item),
            MavCmd::MAV_CMD_NAV_WAYPOINT => self.waypoint(sequence, item),
            MavCmd::MAV_CMD_NAV_LOITER_TIME => self.loiter(sequence, item),
            MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH => self.push(sequence, MissionItem::Return),
            MavCmd::MAV_CMD_NAV_LAND => self.land(sequence, item),
            _ => Err((
                MavMissionResult::MAV_MISSION_UNSUPPORTED,
                "Brant flies only take-offs, waypoints, loiters with a time, returns and landings",
            )),
        }
    }

    fn take_off(&mut self, sequence: u16, item: &Item) -> Result<(), Wrong> {
        self.height = self.height_of(item)?;
        self.push(
            sequence,
            MissionItem::TakeOff {
                height: meters(self.height),
            },
        )?;
        match self.place_of(item)? {
            Some(place) if place.norm() > self.beside_the_start() => self.fly_to(sequence, place),
            _ => Ok(()),
        }
    }

    const fn beside_the_start(&self) -> f64 {
        match self.start {
            StartPlace::Geodetic(_) => BESIDE_THE_START,
            StartPlace::Local(_) => SAME_PLACE,
        }
    }

    fn waypoint(&mut self, sequence: u16, item: &Item) -> Result<(), Wrong> {
        let [hold, acceptance, pass, heading] = item.numbers;
        is_zero(
            acceptance,
            MavMissionResult::MAV_MISSION_INVALID_PARAM2,
            "Brant has its own acceptance radius",
        )?;
        is_zero(
            pass,
            MavMissionResult::MAV_MISSION_INVALID_PARAM3,
            "Brant can't pass a waypoint at a distance",
        )?;
        is_zero(
            heading,
            MavMissionResult::MAV_MISSION_INVALID_PARAM4,
            "Brant chooses its heading itself",
        )?;
        if hold < 0.0 {
            let reason = "it can't hold for less than no time";
            return Err((MavMissionResult::MAV_MISSION_INVALID_PARAM1, reason));
        }
        self.height = self.height_of(item)?;
        let place = self.place_of(item)?.ok_or(NO_PLACE)?;
        self.fly_to(sequence, place)?;
        if hold > 0.0 {
            return self.stay(sequence, hold, self.loiter_radius_m);
        }
        Ok(())
    }

    fn loiter(&mut self, sequence: u16, item: &Item) -> Result<(), Wrong> {
        let [seconds, _, radius, _] = item.numbers;
        let radius = f64::from(radius);
        if radius < 0.0 {
            let reason = "Brant circles only to the right, so the radius can't be below zero";
            return Err((MavMissionResult::MAV_MISSION_INVALID_PARAM3, reason));
        }
        let height = self.height_of(item)?;
        match self.place_of(item)?.filter(|place| !self.is_at(place)) {
            Some(place) => {
                self.height = height;
                self.fly_to(sequence, place)?;
            }
            None if (height - self.height).abs() >= SAME_PLACE => {
                let reason = "Brant can't climb or descend on the spot. Change the height on the way there";
                return Err((MavMissionResult::MAV_MISSION_INVALID_PARAM7, reason));
            }
            None => {}
        }
        let radius = if radius > 0.0 { radius } else { self.loiter_radius_m };
        self.stay(sequence, seconds, radius)
    }

    fn stay(&mut self, sequence: u16, seconds: f32, radius_m: f64) -> Result<(), Wrong> {
        let loiter = MissionItem::Loiter {
            duration: Time::new::<time::second>(f64::from(seconds)),
            radius: meters(radius_m),
        };
        self.push(sequence, loiter)
    }

    fn land(&mut self, sequence: u16, item: &Item) -> Result<(), Wrong> {
        let [.., heading] = item.numbers;
        is_zero(
            heading,
            MavMissionResult::MAV_MISSION_INVALID_PARAM4,
            "Brant chooses its heading itself",
        )?;
        // One that is in no frame has no place either: the vehicle lands where it is.
        if item.frame != MavFrame::MAV_FRAME_MISSION {
            self.check_frame(item)?;
            let place = self.place_of(item)?;
            if let Some(place) = place.filter(|place| !self.is_at(place)) {
                // The vehicle comes down there, from the height that it has.
                self.fly_to(sequence, place)?;
            }
        } else if Self::has_place(item) {
            self.check_frame(item)?;
        }
        self.push(sequence, MissionItem::Land)
    }

    fn fly_to(&mut self, sequence: u16, place: Vector2<f64>) -> Result<(), Wrong> {
        self.place = place;
        let waypoint = MissionItem::Waypoint {
            north: meters(place.x),
            east: meters(place.y),
            height: meters(self.height),
        };
        self.push(sequence, waypoint)
    }

    /// Whether the vehicle is at `place` already.
    fn is_at(&self, place: &Vector2<f64>) -> bool {
        (place - self.place).norm() < SAME_PLACE
    }

    fn push(&mut self, sequence: u16, item: MissionItem) -> Result<(), Wrong> {
        let (Some(place), Some(number)) = (self.items.get_mut(self.count), self.sequences.get_mut(self.count)) else {
            return Err(NO_ROOM);
        };
        *place = item;
        *number = sequence;
        self.count = self.count.saturating_add(1);
        if item == MissionItem::Return {
            self.place = Vector2::zeros();
        }
        Ok(())
    }

    /// Whether `item` says where it is, though it is in no frame. Zeros mean nothing then.
    fn has_place(item: &Item) -> bool {
        [item.x, item.y]
            .iter()
            .any(|number| *number != NOT_GIVEN && *number != 0)
    }

    /// Where `item` is, to the north and to the east of the start. `None` if it doesn't say.
    fn place_of(&self, item: &Item) -> Result<Option<Vector2<f64>>, Wrong> {
        let place = match (self.start, &self.plane) {
            (StartPlace::Geodetic(start), Some(plane)) => self.place_on_the_earth(item, &start, plane)?,
            (StartPlace::Local(start), _) => place_in_a_room(item)?.map(|place| place - start.xy()),
            (StartPlace::Geodetic(_), None) => return Err(NO_PLACE),
        };
        if place.is_some_and(|place| place.norm() > FARTHEST) {
            let reason = "it is more than 100 km from the vehicle";
            return Err((MavMissionResult::MAV_MISSION_INVALID_PARAM5_X, reason));
        }
        Ok(place)
    }

    fn place_on_the_earth(
        &self,
        item: &Item,
        start: &Origin,
        plane: &TangentPlane,
    ) -> Result<Option<Vector2<f64>>, Wrong> {
        let is_given = |number: i32| number != NOT_GIVEN && number != 0;
        if !is_given(item.x) && !is_given(item.y) {
            return Ok(None);
        }
        let place = Origin {
            latitude_deg: f64::from(item.x) * 1e-7,
            longitude_deg: f64::from(item.y) * 1e-7,
            height_m: start.height_m + self.height,
        };
        let place = place.to_geodetic().map_err(|_| NO_PLACE)?;
        Ok(Some(plane.to_local(&place.to_ecef()).si().xy()))
    }

    /// How high above the start an item is.
    fn height_of(&self, item: &Item) -> Result<f64, Wrong> {
        self.check_frame(item)?;
        Ok(match self.start {
            StartPlace::Geodetic(_) => f64::from(item.z),
            // That is down from the origin.
            StartPlace::Local(start) => start.z - f64::from(item.z),
        })
    }

    /// Refuses places and heights that aren't in the frame of the vehicle: in degrees and above the start on the Earth, and otherwise in
    /// metres from the origin.
    fn check_frame(&self, item: &Item) -> Result<(), Wrong> {
        let (is_right, reason) = match self.start {
            StartPlace::Geodetic(_) => (
                item.frame == MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT || item.frame as u32 == RELATIVE_ALT_INT,
                "its height has to be above the start, not above the sea or the ground",
            ),
            StartPlace::Local(_) => (
                item.frame == MavFrame::MAV_FRAME_LOCAL_NED,
                "the vehicle is nowhere on the Earth, and takes only places in LOCAL_NED",
            ),
        };
        if is_right {
            return Ok(());
        }
        Err((MavMissionResult::MAV_MISSION_UNSUPPORTED_FRAME, reason))
    }

    /// The whole mission. After a return, Brant wants to be told to land, and MAVLink doesn't say that.
    fn finish(mut self) -> Result<Flyable, Refused> {
        let last = self.count.checked_sub(1);
        let last = last.and_then(|last| Some((self.items.get(last)?, *self.sequences.get(last)?)));
        if let Some((MissionItem::Return, sequence)) = last {
            self.push(sequence, MissionItem::Land)
                .map_err(|(result, reason)| Refused::item(sequence, result, reason))?;
        }
        let items = self.items.get(..self.count).unwrap_or_default();
        let mission = Mission::new(items).map_err(|error| Refused {
            sequence: error
                .item
                .and_then(|item| self.sequences.get(item.checked_sub(1)?).copied()),
            result: MavMissionResult::MAV_MISSION_INVALID,
            reason: error.problem,
        })?;
        Ok(Flyable {
            mission,
            sequences: self.sequences,
            start: self.start,
        })
    }
}

const NO_PLACE: Wrong = (MavMissionResult::MAV_MISSION_INVALID_PARAM5_X, "it has no place");

fn meters(number: f64) -> Length {
    Length::new::<length::meter>(number)
}

/// Where `item` is from the origin of a local frame, to the north and to the east. `None` if it doesn't say.
///
/// # Errors
///
/// If it says only one of them.
fn place_in_a_room(item: &Item) -> Result<Option<Vector2<f64>>, Wrong> {
    match (item.x, item.y) {
        (NOT_GIVEN, NOT_GIVEN) => Ok(None),
        (NOT_GIVEN, _) | (_, NOT_GIVEN) => Err(NO_PLACE),
        (north, east) => Ok(Some(Vector2::new(f64::from(north), f64::from(east)) / PER_METRE)),
    }
}

/// Refuses a number that asks for something that Brant doesn't do. NaN is how MAVLink asks for nothing.
fn is_zero(number: f32, result: MavMissionResult, reason: &'static str) -> Result<(), Wrong> {
    if number == 0.0 || number.is_nan() {
        Ok(())
    } else {
        Err((result, reason))
    }
}
