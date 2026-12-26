//! The way that a mission asks for, and where along it a vehicle is.

use brant_cli::config::{ItemConfig, MissionConfig};
use num_traits::ToPrimitive;
use strapdown::nalgebra::Vector3;

use crate::CompareError;
use crate::flight::TruePoint;

/// A vehicle turns at a waypoint no farther from it than this, seen from above, in metres. If it does, it hasn't been
/// there. A wrong height doesn't count here, because it has its own score.
const CORNER: f64 = 10.0;
/// The first station is so many metres along the route. Before it, it isn't clear whether a vehicle is still climbing, or
/// is on its way with a wrong height.
const FIRST_STATION: u32 = 5;
/// The route counts while the vehicle is above this part of the height of its take-off. A receiver that drifts can carry it
/// past a station on its way up or down.
const CLIMBED: f64 = 0.5;
/// A leg is level if its ends differ by less than this, in metres.
const LEVEL: f64 = 0.1;

/// A place, as metres north, east and up from the start.
type Place = Vector3<f64>;

/// The way between the climb and the descent: straight from each waypoint to the next. Its metres are counted as seen from
/// above, so that a wrong height doesn't count as a wrong place too.
#[derive(Clone, Debug, PartialEq)]
pub struct Route {
    /// The top of the climb, and then each waypoint.
    points: Vec<Place>,
    hover: Option<Hover>,
}

/// A stop on the way.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hover {
    /// Where.
    pub place: Place,
    /// For how long, in seconds.
    pub seconds: f64,
}

/// When a vehicle came past one station of the route.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Passage {
    /// How far along the route the station is, in metres.
    pub along: f64,
    /// Which point of the flight's truth that was, counted from 0.
    pub index: usize,
    /// How far the vehicle was beside the route, in metres.
    pub beside: f64,
    /// How far it was above the route, in metres.
    pub above: f64,
    /// Whether the route is level there.
    pub is_level: bool,
}

/// One straight part of a route.
#[derive(Clone, Copy, Debug)]
struct Segment {
    from: Place,
    to: Place,
    /// How far along the route it begins.
    begin: f64,
}

impl Segment {
    /// How long it is, seen from above, in metres.
    fn length(&self) -> f64 {
        (self.to - self.from).xy().norm()
    }

    /// How far along the segment `place` is, seen from above, in metres, between its ends.
    fn along(&self, place: &Place) -> f64 {
        let along = (place - self.from).xy().dot(&(self.to - self.from).xy()) / self.length();
        along.max(0.0).min(self.length())
    }

    fn at(&self, along: f64) -> Place {
        self.from + (self.to - self.from) * (along / self.length())
    }

    /// How far beside the segment `place` is, in metres.
    fn distance(&self, place: &Place) -> f64 {
        (place - self.at(self.along(place))).xy().norm()
    }
}

impl Route {
    /// The route of `mission`.
    ///
    /// # Errors
    ///
    /// Returns a [`CompareError::Mission`] if it isn't a take-off, two or more waypoints with at most one loiter after
    /// the first, and a landing. A return isn't allowed, because the two autopilots go different ways back. Nor is a
    /// fence, because only Brant would be told of it.
    pub fn new(mission: &MissionConfig) -> Result<Self, CompareError> {
        let refuse = |why| Err(CompareError::Mission(why));
        let [ItemConfig::TakeOff { height_m }, ways @ .., ItemConfig::Land {}] = mission.item.as_slice() else {
            return refuse("it has to begin with a take-off and end with a landing");
        };
        if !mission.fence.is_empty() {
            return refuse("it has a fence, and PX4 isn't told of it");
        }
        let mut points = vec![Vector3::new(0.0, 0.0, *height_m)];
        let mut hover = None;
        for item in ways {
            match *item {
                ItemConfig::Waypoint {
                    north_m,
                    east_m,
                    height_m,
                } => {
                    let place = Vector3::new(north_m, east_m, height_m);
                    if points.last().is_some_and(|last| (last - place).xy().norm() < CORNER) {
                        return refuse("two waypoints are almost above each other");
                    }
                    points.push(place);
                }
                ItemConfig::Loiter { seconds, .. } if hover.is_none() && points.len() > 1 => {
                    hover = points.last().map(|place| Hover { place: *place, seconds });
                }
                ItemConfig::Loiter { .. } => return refuse("it can have one loiter, after its first waypoint"),
                ItemConfig::Return {} => {
                    return refuse("PX4 returns another way than Brant, so state the way back as waypoints");
                }
                _ => return refuse("it can have only one take-off and one landing"),
            }
        }
        if points.len() < 3 {
            return refuse("it needs two waypoints");
        }
        Ok(Self { points, hover })
    }

    /// The top of the climb, and then each waypoint.
    pub fn points(&self) -> &[Place] {
        &self.points
    }

    /// Where the vehicle stops on the way, if it does.
    pub const fn hover(&self) -> Option<&Hover> {
        self.hover.as_ref()
    }

    /// Where it lands, at the height of the ground.
    pub fn landing(&self) -> Place {
        let last = self.points.last().copied().unwrap_or_default();
        Vector3::new(last.x, last.y, 0.0)
    }

    /// How long the route is, in metres.
    pub fn length(&self) -> f64 {
        self.segments().iter().map(Segment::length).sum()
    }

    fn segments(&self) -> Vec<Segment> {
        let mut begin = 0.0;
        let ends = self.points.iter().zip(self.points.iter().skip(1));
        ends.map(|(from, to)| {
            let segment = Segment {
                from: *from,
                to: *to,
                begin,
            };
            begin += segment.length();
            segment
        })
        .collect()
    }

    /// When the vehicle came past each metre of the route, from the fifth on. A flight that didn't come to its end has fewer
    /// passages.
    ///
    /// These stations are passed once, in their order, so a stop doesn't count more than the way there. If the vehicle cuts a
    /// corner, what it left out counts with the distance from where it cut.
    pub fn passages(&self, truth: &[TruePoint]) -> Vec<Passage> {
        let segments = self.segments();
        let mut current = 0;
        let mut passages = Vec::new();
        let mut next = FIRST_STATION;
        let climbed = self.points.first().map_or(0.0, |point| point.z) * CLIMBED;
        let on_the_way = truth
            .iter()
            .enumerate()
            .skip_while(|(_, point)| point.place.z < climbed)
            .take_while(|(_, point)| point.place.z >= climbed);
        for (index, point) in on_the_way {
            let Some(mut segment) = segments.get(current) else {
                break;
            };
            if let Some(after) = segments.get(current.saturating_add(1))
                && (segment.to - point.place).xy().norm() < CORNER
                && after.distance(&point.place) < segment.distance(&point.place)
            {
                current = current.saturating_add(1);
                add_passages(segment, &mut next, segment.length(), (index, point), &mut passages);
                segment = after;
            }
            add_passages(
                segment,
                &mut next,
                segment.along(&point.place),
                (index, point),
                &mut passages,
            );
        }
        passages
    }
}

/// Adds the stations of `segment` from `next` on up to those that are `along` it, all for one point of the truth.
fn add_passages(
    segment: &Segment,
    next: &mut u32,
    along: f64,
    (index, point): (usize, &TruePoint),
    passages: &mut Vec<Passage>,
) {
    let Some(last) = (segment.begin + along).floor().to_u32().filter(|last| last >= next) else {
        return;
    };
    let here = segment.at(segment.along(&point.place));
    for metre in *next..=last {
        let station = segment.at(f64::from(metre) - segment.begin);
        // Close to the station, only the distance to the side counts, and not how far the vehicle has gone since.
        let nearest = if (here - station).xy().norm() < 1.0 {
            here
        } else {
            station
        };
        let off = point.place - nearest;
        passages.push(Passage {
            along: f64::from(metre),
            index,
            beside: off.xy().norm(),
            above: off.z,
            is_level: (segment.to.z - segment.from.z).abs() < LEVEL,
        });
    }
    *next = last.saturating_add(1);
}
