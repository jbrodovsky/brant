//! Recognizes places where the robot was before.

use strapdown::nalgebra::{Matrix3, Vector2, Vector3};
use strapdown::uom::si::length::meter;

use crate::map::MapperConfig;
use crate::map::graph::Link;
use crate::map::matching::{FEWEST, WallsFrom, covariance_of, match_points};
use crate::map::place::{Uncertain, wrapped};
use crate::map::record::MapRecord;
use crate::map::search::{Field, Region};
use crate::map::surfaces::{Surface, Surfaces};

/// A place where the robot was before is looked for within this many metres, and farther if the robot isn't sure where it is.
const NEAR: f64 = 2.0;
/// How many places before and after that one its walls are taken from.
const AROUND: usize = 4;
/// At most so many places are tried for each new one.
const MOST_TRIED: usize = 2;
/// Once the robot seems to be back at one of them, it might also be at one that looks the same. So places at least this many metres apart
/// are tried, too, but no more than so many.
const APART: f64 = 2.0;
const MOST_ALIKE: usize = 16;
/// The newest fits as well at one of those if no more than this part of its points fewer are on walls there.
const AS_WELL: f64 = 0.05;
/// A scan has to fit this well to those walls, and a second place where it fits has to be this much worse.
const LEAST_SCORE: f64 = 0.55;
const CLEARLY: f64 = 0.85;
/// This part of its points has to be on them.
const LEAST_OVERLAP: f64 = 0.65;
/// Nothing that is farther from a place than this counts there, in metres. So the field in which it is looked for stays small.
const FARTHEST: f64 = 40.0;
/// And however unsure the robot is, it isn't looked for farther away than this.
const MOST_REACH: f64 = 10.0;
/// The side of the cells in which it is looked for, in metres.
const CELL: f64 = 0.05;
/// How far off a found place may be, as the square of standard deviations. One in a thousand is off by more.
const TOO_FAR: f64 = 16.3;
/// So many places in a row have to agree that the robot was there before.
pub(super) const AGREED: usize = 3;
/// Only the last so many places count for that.
const IN_A_ROW: usize = 8;
/// The deviations of a found place that no scan shows: 1 cm, and a quarter of a degree.
const HIDDEN: (f64, f64) = (0.01, 0.005);
/// The deviation in a direction of which the walls say nothing, in metres and radians.
pub(super) const UNKNOWN: f64 = 10.0;

/// Compares places with earlier ones, and closes a loop once enough of them agree.
#[derive(Clone, Debug)]
pub(super) struct LoopSearch {
    config: MapperConfig,
    /// Places that look like earlier ones, until enough agree.
    candidates: Vec<Link>,
}

impl LoopSearch {
    pub(super) const fn new(config: MapperConfig) -> Self {
        Self {
            config,
            candidates: Vec::new(),
        }
    }

    /// How many places the robot had left long enough ago when it came to this one that they count as earlier ones.
    pub(super) fn left_before(&self, record: &MapRecord, newest: usize) -> usize {
        record.left_before(newest, self.config.smallest_loop.get::<meter>())
    }

    /// Compares a place with those before `end` that may be near. Returns whether the poses have changed.
    pub(super) fn look(&mut self, record: &mut MapRecord, newest: usize, end: usize) -> bool {
        self.candidates.extend(self.recognize(record, newest, end));
        let oldest = newest.saturating_sub(IN_A_ROW);
        self.candidates.retain(|candidate| candidate.to >= oldest);
        self.close(record)
    }

    /// The earlier places from which the newest is recognized. None if it fits as well somewhere else.
    fn recognize(&self, record: &MapRecord, newest: usize, end: usize) -> Vec<Link> {
        let near = near(record, newest, end);
        let find = |(at, seen): &(usize, Uncertain)| compare(record, *at, newest, end, seen);
        let found: Vec<_> = nearest(&near).filter_map(find).collect();
        let Some(first) = found.first() else { return Vec::new() };
        let others: Vec<_> = alike(record, &near, first.link.from).filter_map(find).collect();
        let all = || found.iter().chain(&others);
        let best = all().fold(
            first,
            |best, other| if other.overlap > best.overlap { other } else { best },
        );
        let puts = |link: &Link| record.graph.place(link.from).then(&link.moved).position;
        // Where all see only one long wall, the places agree however far they are apart along it.
        let is_here = |other: &&Found| {
            let apart = (puts(&best.link) - puts(&other.link)).norm();
            apart < APART && self.agree(record, &best.link, &other.link)
        };
        if all().any(|other| !is_here(&other) && other.overlap > best.overlap - AS_WELL) {
            return Vec::new();
        }
        let here: Vec<_> = found.iter().filter(is_here).map(|found| found.link).collect();
        if here.is_empty() { vec![best.link] } else { here }
    }

    /// Closes the loops of all candidates of which enough agree.
    fn close(&self, record: &mut MapRecord) -> bool {
        let agrees = |one: &Link, other: &Link| one.to == other.to || self.agree(record, one, other);
        let agreed: Vec<_> = self
            .candidates
            .iter()
            .filter(|one| {
                let mut places: Vec<_> = self
                    .candidates
                    .iter()
                    .filter(|other| agrees(one, other))
                    .map(|other| other.to)
                    .collect();
                places.dedup();
                places.len() >= AGREED
            })
            .copied()
            .collect();
        if agreed.iter().all(|link| record.graph.has(link)) {
            return false;
        }
        for link in agreed {
            record.graph.close(link);
        }
        record.graph.settle();
        true
    }

    /// Whether two candidates say the same about where the robot is.
    fn agree(&self, record: &MapRecord, one: &Link, other: &Link) -> bool {
        let place = |at| record.graph.place(at);
        // From the earlier place of the other to its newest, but by way of the one.
        let there = place(other.from).to(&place(one.from));
        let onwards = place(one.to).to(&place(other.to));
        let seen = Uncertain {
            place: there,
            covariance: self.config.drifted(&there),
        };
        let seen = seen.then(&Uncertain {
            place: one.moved,
            covariance: covariance_of(&one.information, UNKNOWN),
        });
        let seen = seen.then(&Uncertain {
            place: onwards,
            covariance: self.config.drifted(&onwards),
        });
        is_possible(other, &seen)
    }
}

/// The places before `end` that the robot may be near, the nearest first, each with how the newest lies as seen from it.
fn near(record: &MapRecord, newest: usize, end: usize) -> Vec<(usize, Uncertain)> {
    let Some(now) = record.views.get(newest) else {
        return Vec::new();
    };
    if now.points().len() < FEWEST || end == 0 {
        return Vec::new();
    }
    let mut near: Vec<_> = record
        .graph
        .seen_from(newest)
        .into_iter()
        .take(end)
        .enumerate()
        .filter_map(|(at, seen)| Some((at, seen?)))
        .filter(|(_, seen)| seen.place.position.norm() < NEAR + 2.0 * seen.deviation())
        .collect();
    near.sort_by(|(_, one), (_, other)| one.place.position.norm().total_cmp(&other.place.position.norm()));
    near.into_iter().map(|(at, seen)| (at, seen.back())).collect()
}

/// The nearest of them that aren't next to each other on the way.
fn nearest(near: &[(usize, Uncertain)]) -> impl Iterator<Item = &(usize, Uncertain)> {
    let mut tried: Vec<usize> = Vec::new();
    let is_new = move |(at, _): &&(usize, Uncertain)| {
        let is_new = tried.iter().all(|other| at.abs_diff(*other) > AROUND);
        if is_new {
            tried.push(*at);
        }
        is_new
    };
    near.iter().filter(is_new).take(MOST_TRIED)
}

/// Those of them that stand apart from each other and from the place `found`, and saw enough to be taken for it.
fn alike<'a>(
    record: &'a MapRecord,
    near: &'a [(usize, Uncertain)],
    found: usize,
) -> impl Iterator<Item = &'a (usize, Uncertain)> {
    let position = |at: usize| record.graph.place(at).position;
    let mut tried = vec![position(found)];
    let is_new = move |(at, _): &&(usize, Uncertain)| {
        let here = position(*at);
        let sees = record.views.get(*at).is_some_and(|view| view.walls.len() >= FEWEST);
        let is_new = sees && tried.iter().all(|other| (here - other).norm() > APART);
        if is_new {
            tried.push(here);
        }
        is_new
    };
    near.iter().filter(is_new).take(MOST_ALIKE)
}

/// An earlier place that looks like the newest.
struct Found {
    link: Link,
    /// The part of the points of the newest that is on walls there.
    overlap: f64,
}

/// Looks for the newest place near an earlier one.
fn compare(record: &MapRecord, at: usize, newest: usize, end: usize, seen: &Uncertain) -> Option<Found> {
    let is_near = |point: &Vector2<f64>| point.norm() < FARTHEST;
    let view = record.views.get(newest)?;
    let mut points = view.points().to_vec();
    points.retain(is_near);
    let mut walls = walls_around(record, at, end);
    walls.retain(|wall| is_near(&wall.point));
    let ends: Vec<_> = walls.iter().map(|wall| wall.point).collect();
    let reach = (3.0 * seen.deviation() + 0.2).min(MOST_REACH);
    let region = Region {
        middle: seen.place,
        reach: Vector2::repeat(reach),
        turn: (3.0 * libm::sqrt(seen.covariance.m33) + 0.05).min(std::f64::consts::PI),
    };
    let fits = Field::new(&ends, CELL)?.search(&points, &region, LEAST_SCORE, CLEARLY, 2);
    // If there are two, nobody knows which one it is.
    let [fit] = fits.as_slice() else { return None };
    let from = WallsFrom::Earlier { lidar: view.lidar() };
    let found = match_points(&points, &Surfaces::new(&walls), from, fit.place)?;
    let (position, heading) = HIDDEN;
    let hidden = Vector3::new(position * position, position * position, heading * heading);
    let link = Link {
        from: at,
        to: newest,
        moved: found.place,
        information: less_sure(&found.information, &Matrix3::from_diagonal(&hidden)),
    };
    (found.overlap >= LEAST_OVERLAP && is_possible(&link, seen)).then_some(Found {
        link,
        overlap: found.overlap,
    })
}

/// The walls that were seen around an earlier place on the same drive, as seen from there. Only the places before `end` count.
/// With a later one, the robot would recognize the walls that it has just seen, where it believes them to be.
pub(super) fn walls_around(record: &MapRecord, at: usize, end: usize) -> Vec<Surface> {
    let here = record.graph.place(at);
    let drive = record.views.get(at).map(|view| view.drive);
    let first = at.saturating_sub(AROUND);
    let after = at.saturating_add(AROUND).saturating_add(1).min(end);
    let views = record.views.iter().zip(record.graph.places());
    views
        .take(after)
        .skip(first)
        .filter(|(view, _)| Some(view.drive) == drive)
        .flat_map(|(view, place)| {
            let seen = here.to(place);
            view.walls.iter().map(move |wall| wall.seen_from(&seen))
        })
        .collect()
}

/// The information that is left if something else is uncertain too. A direction of which nothing is known stays so.
fn less_sure(information: &Matrix3<f64>, covariance: &Matrix3<f64>) -> Matrix3<f64> {
    let rest = (Matrix3::identity() + covariance * information).try_inverse();
    let left = information * rest.unwrap_or_default();
    (left + left.transpose()) / 2.0
}

/// Whether a link can be true if the same place is thought to be there.
fn is_possible(link: &Link, seen: &Uncertain) -> bool {
    let off = link.moved.position - seen.place.position;
    let off = Vector3::new(off.x, off.y, wrapped(link.moved.heading - seen.place.heading));
    off.dot(&(less_sure(&link.information, &seen.covariance) * off)) < TOO_FAR
}
