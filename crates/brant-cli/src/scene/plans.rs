//! Where a vehicle should go, and where it may not.

use brant_flight::{Fences, Geofence, Mission, MissionItem};
use serde::{Deserialize, Serialize};
use strapdown::uom::si::f64::Length;
use strapdown::uom::si::length::meter;

use super::{are_finite, limit};

/// Where a vehicle may not go.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FenceVolumes {
    /// The fences.
    pub fences: Vec<FenceVolume>,
    /// It has to stay above this. `None` is any height.
    pub floor_m: Option<f64>,
    /// It has to stay below this.
    pub ceiling_m: Option<f64>,
}

/// A fence, as a volume with upright sides.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FenceVolume {
    /// Whether the vehicle has to stay inside. Otherwise, it has to stay outside.
    pub is_keep_in: bool,
    /// North and east of each corner. The last is joined to the first.
    pub corners_m: Vec<[f64; 2]>,
    /// `None` is the ground, and all below.
    pub bottom_m: Option<f64>,
    /// `None` is the sky.
    pub top_m: Option<f64>,
}

/// Where a vehicle should go, on its way out and back.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PlannedPath {
    /// The items of the mission. The number of one is what the status of the vehicle has as its item. The first is number 1.
    pub items: Vec<PlannedItem>,
}

/// An item of a mission, and where the vehicle is once it is done.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct PlannedItem {
    /// What it does.
    pub kind: ItemKind,
    /// How far north.
    pub north_m: f64,
    /// How far east.
    pub east_m: f64,
    /// How high.
    pub height_m: f64,
    /// Of the circle that a vehicle flies which can't hover.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub radius_m: Option<f64>,
}

/// What an item of a mission does.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ItemKind {
    /// It climbs from the ground.
    TakeOff,
    /// It goes straight to a place.
    Waypoint,
    /// It stays at the place before.
    Loiter,
    /// It goes back over all waypoints to the start, no lower than at the height for that.
    Return,
    /// It lands at the place before.
    Land,
}

/// The way that a robot has in mind to its goal, and how much room it wants on it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PlannedWay {
    /// Places on it, north and east, from the robot to the goal. Empty if it has no way.
    pub way_m: Vec<[f64; 2]>,
    /// How far the robot reaches to each side.
    pub radius_m: f64,
    /// It never comes nearer to anything than this.
    pub clearance_m: f64,
    /// It prefers this much room to each side.
    pub margin_m: f64,
}

impl PlannedWay {
    pub(super) fn is_finite(&self) -> bool {
        are_finite(self.way_m.iter().flatten()) && are_finite([&self.radius_m, &self.clearance_m, &self.margin_m])
    }
}

impl From<&Fences> for FenceVolumes {
    fn from(fences: &Fences) -> Self {
        Self {
            fences: fences.iter().map(FenceVolume::from).collect(),
            floor_m: limit(fences.height_limits().floor()),
            ceiling_m: limit(fences.height_limits().ceiling()),
        }
    }
}

impl FenceVolumes {
    pub(super) fn is_finite(&self) -> bool {
        let is_finite = |fence: &FenceVolume| {
            are_finite(fence.corners_m.iter().flatten()) && are_finite(fence.bottom_m.iter().chain(&fence.top_m))
        };
        self.fences.iter().all(is_finite) && are_finite(self.floor_m.iter().chain(&self.ceiling_m))
    }

    /// Whether the vehicle may go anywhere.
    pub const fn are_none(&self) -> bool {
        self.fences.is_empty() && self.floor_m.is_none() && self.ceiling_m.is_none()
    }
}

impl From<&Geofence> for FenceVolume {
    fn from(fence: &Geofence) -> Self {
        let corner = |place: brant_flight::Place| [place.north, place.east].map(|side| side.get::<meter>());
        Self {
            is_keep_in: fence.is_keep_in(),
            corners_m: fence.places().map(corner).collect(),
            bottom_m: limit(fence.bottom()),
            top_m: limit(fence.top()),
        }
    }
}

impl PlannedPath {
    pub(super) fn is_finite(&self) -> bool {
        let is_finite = |item: &PlannedItem| {
            are_finite(
                [&item.north_m, &item.east_m, &item.height_m]
                    .into_iter()
                    .chain(&item.radius_m),
            )
        };
        self.items.iter().all(is_finite)
    }

    /// The path of a vehicle that is armed at the origin.
    pub fn of(mission: &Mission) -> Self {
        let mut at = PlannedItem {
            kind: ItemKind::TakeOff,
            north_m: 0.0,
            east_m: 0.0,
            height_m: 0.0,
            radius_m: None,
        };
        let mut items = Vec::new();
        for item in mission.items() {
            at = at.then(item);
            items.push(at);
        }
        Self { items }
    }

    /// The same for a vehicle that never leaves the ground or the water, whatever heights its mission has.
    #[must_use]
    pub fn at_the_bottom(mut self) -> Self {
        self.items.iter_mut().for_each(|item| item.height_m = 0.0);
        self
    }

    /// The path of a robot on a floor to these places, north and east in metres.
    pub fn to_places(places: impl IntoIterator<Item = [f64; 2]>) -> Self {
        let item = |[north_m, east_m]: [f64; 2]| PlannedItem {
            kind: ItemKind::Waypoint,
            north_m,
            east_m,
            height_m: 0.0,
            radius_m: None,
        };
        Self {
            items: places.into_iter().map(item).collect(),
        }
    }
}

impl PlannedItem {
    /// The `item` that comes after this one.
    fn then(self, item: &MissionItem) -> Self {
        let meters = |length: Length| length.get::<meter>();
        let here = Self { radius_m: None, ..self };
        match *item {
            MissionItem::TakeOff { height } => Self {
                kind: ItemKind::TakeOff,
                height_m: meters(height),
                ..here
            },
            MissionItem::Waypoint { north, east, height } => Self {
                kind: ItemKind::Waypoint,
                north_m: meters(north),
                east_m: meters(east),
                height_m: meters(height),
                ..here
            },
            MissionItem::Loiter { radius, .. } => Self {
                kind: ItemKind::Loiter,
                radius_m: Some(meters(radius)),
                ..here
            },
            MissionItem::Return => Self {
                kind: ItemKind::Return,
                north_m: 0.0,
                east_m: 0.0,
                ..here
            },
            MissionItem::Land => Self {
                kind: ItemKind::Land,
                height_m: 0.0,
                ..here
            },
        }
    }
}
