//! How well a vehicle flew its mission, by the truth alone.

use strapdown::nalgebra::Vector3;

use crate::flight::{Flight, TruePoint};
use crate::route::{Passage, Route};

/// The vehicle flies as soon as it is this far above the ground, in metres.
const LIFT_OFF: f64 = 0.3;
/// A flight has come to the end of its route if it was within this many metres of it. It is more than the receiver can be
/// wrong by.
const ROUTE_END: f64 = 10.0;
/// A landing may be so many metres from its place, seen from above. More is another place, however soft it was.
const FARTHEST_LANDING: f64 = 10.0;
/// The hover begins when the vehicle is this close to its place, seen from above and in metres, and this slow, in m/s.
const HOVER_DISTANCE: f64 = 3.0;
const HOVER_SPEED: f64 = 1.0;
/// So many seconds at the beginning and at the end of the hover don't count.
const HOVER_MARGIN: f64 = 5.0;
/// The first contact with the ground may be this fast, in m/s. More counts as a crash.
const HARDEST_LANDING: f64 = 2.0;

/// The RMS and the largest of some distances, in metres.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Spread {
    /// The root of the mean square.
    pub rms: f64,
    /// The largest.
    pub largest: f64,
}

impl Spread {
    /// That of `numbers`, or `None` if there are none.
    pub fn of(numbers: impl IntoIterator<Item = f64>) -> Option<Self> {
        let (mut count, mut squares, mut largest) = (0.0, 0.0, 0.0_f64);
        for number in numbers {
            count += 1.0;
            squares += number * number;
            largest = largest.max(number.abs());
        }
        (count > 0.0).then(|| Self {
            rms: f64::sqrt(squares / count),
            largest,
        })
    }
}

/// The scores of one flight. What it didn't come to is `None`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Score {
    /// Whether it flew the whole route, and landed softly and at its place.
    pub is_finished: bool,
    /// How far it was beside the route, over all of its metres.
    pub beside_route: Option<Spread>,
    /// How far above or below it, where it is level. Where it climbs, a mission doesn't say how: Brant flies straight to
    /// the next waypoint, and PX4 climbs first.
    pub height_off_route: Option<Spread>,
    /// How far it was from the place of the hover, seen from above.
    pub hover: Option<Spread>,
    /// How far from its place it touched the ground, in metres.
    pub landing_distance: Option<f64>,
    /// How fast it touched the ground, in m/s.
    pub landing_speed: Option<f64>,
    /// How long it was in the air, in seconds.
    pub duration: Option<f64>,
    /// The largest speed over the ground, in m/s.
    pub largest_speed: f64,
}

impl Score {
    /// That of `flight`, which should have flown along `route` and has these `passages` of it.
    pub fn new(route: &Route, flight: &Flight, passages: &[Passage]) -> Self {
        let came_to_the_end = passages
            .last()
            .is_some_and(|last| last.along > route.length() - ROUTE_END);
        let landing = flight.contact.and_then(|contact| {
            let point = flight.truth.iter().find(|point| point.time >= contact.time)?;
            Some((contact, point))
        });
        let landing_distance = landing.map(|(_, point)| level_distance(&point.place, &route.landing()));
        let is_soft = landing.is_some_and(|(contact, _)| contact.sink_rate < HARDEST_LANDING);
        let is_at_its_place = landing_distance.is_some_and(|distance| distance < FARTHEST_LANDING);
        let lift_off = flight.truth.iter().find(|point| point.place.z > LIFT_OFF);
        let speeds = flight.truth.iter().map(|point| point.velocity.xy().norm());
        Self {
            is_finished: came_to_the_end && is_soft && is_at_its_place,
            beside_route: Spread::of(passages.iter().map(|passage| passage.beside)),
            height_off_route: Spread::of(
                passages
                    .iter()
                    .filter(|passage| passage.is_level)
                    .map(|passage| passage.above),
            ),
            hover: hover(route, &flight.truth),
            landing_distance,
            landing_speed: landing.map(|(contact, _)| contact.sink_rate),
            duration: landing
                .zip(lift_off)
                .map(|((contact, _), lift_off)| contact.time.as_seconds() - lift_off.time.as_seconds()),
            largest_speed: speeds.fold(0.0, f64::max),
        }
    }
}

fn level_distance(one: &Vector3<f64>, other: &Vector3<f64>) -> f64 {
    (one - other).xy().norm()
}

/// How well the vehicle stayed at its place in the middle of its stop.
fn hover(route: &Route, truth: &[TruePoint]) -> Option<Spread> {
    let hover = route.hover()?;
    let arrives = truth.iter().find(|point| {
        level_distance(&point.place, &hover.place) < HOVER_DISTANCE && point.velocity.norm() < HOVER_SPEED
    })?;
    let begin = arrives.time.as_seconds() + HOVER_MARGIN;
    let end = arrives.time.as_seconds() + hover.seconds - HOVER_MARGIN;
    let counts = |point: &&TruePoint| (begin..end).contains(&point.time.as_seconds());
    let counted = truth.iter().filter(counts);
    Spread::of(counted.map(|point| level_distance(&point.place, &hover.place)))
}
