//! Where a robot isn't welcome, or has to be slow.

use std::fmt::Debug;
use std::sync::Arc;

use strapdown::NavError;
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::f64::Velocity;
use strapdown::uom::si::velocity::meter_per_second;

use crate::route::error::check_positive;
use crate::route::ground::Frame;

/// What holds for a robot at a place.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum Rule {
    /// Nothing special.
    #[default]
    Free,
    /// It must not drive faster than this.
    AtMost(Velocity),
    /// No part of it may be there.
    Closed,
}

/// Something that knows more about the places on a map than the map does: zones, or a sensor of your own.
///
/// A [`Guide`](crate::route::Guide) asks it for every cell of the map each time it looks for a new way, so keep it quick. If
/// layers don't agree, the strictest counts. A layer that changes while the robot drives has its own lock or atomic.
///
/// # Examples
///
/// A robot that is kept out of the wet part of a hall:
///
/// ```
/// use std::sync::atomic::{AtomicBool, Ordering};
///
/// use brant::strapdown::nalgebra::Vector2;
/// use brant::route::{Layer, Rule};
///
/// #[derive(Debug)]
/// struct WetFloor {
///     is_wet: AtomicBool,
/// }
///
/// impl Layer for WetFloor {
///     fn rule(&self, place: Vector2<f64>) -> Rule {
///         if place.x > 5.0 && self.is_wet.load(Ordering::Relaxed) {
///             Rule::Closed
///         } else {
///             Rule::Free
///         }
///     }
/// }
///
/// let floor = WetFloor { is_wet: AtomicBool::new(true) };
/// assert_eq!(floor.rule(Vector2::new(6.0, 1.0)), Rule::Closed);
/// ```
pub trait Layer: Debug + Send + Sync {
    /// What holds at a place on the map, north and east in metres.
    fn rule(&self, place: Vector2<f64>) -> Rule;

    /// The strictest that holds anywhere in a cell of the map: a square around `middle` whose sides are `side` metres long.
    ///
    /// Unless you write it, this is what holds in its middle. So write it if something in the layer can be smaller than a cell.
    fn rule_in(&self, middle: Vector2<f64>, side: f64) -> Rule {
        let _ = side;
        self.rule(middle)
    }
}

/// A part of the floor with a rule of its own. It holds in every cell of the map that the zone touches, however little.
///
/// # Examples
///
/// ```
/// use brant::strapdown::nalgebra::Vector2;
/// use brant::strapdown::uom::si::{f64::Velocity, velocity::meter_per_second};
/// use brant::route::{Layer, Rule, Zone};
///
/// let slowly = Rule::AtMost(Velocity::new::<meter_per_second>(0.2));
/// let corners = [[0.0, 0.0], [0.0, 3.0], [2.0, 3.0], [2.0, 0.0]].map(Vector2::from);
/// let entrance = Zone::new(corners.to_vec(), slowly)?;
/// assert_eq!(entrance.rule(Vector2::new(1.0, 1.0)), slowly);
/// assert_eq!(entrance.rule(Vector2::new(1.0, 4.0)), Rule::Free);
/// # Ok::<(), brant::strapdown::NavError>(())
/// ```
#[derive(Clone, Debug, PartialEq)]
pub struct Zone {
    corners: Vec<Vector2<f64>>,
    rule: Rule,
}

impl Zone {
    /// The part of the floor within these corners, north and east in metres. Name them in their order around it, either way.
    ///
    /// # Errors
    ///
    /// Returns [`NavError::Invalid`] if there are fewer than three corners or the speed isn't more than zero, and
    /// [`NavError::NonFinite`] if a number isn't finite.
    pub fn new(corners: Vec<Vector2<f64>>, rule: Rule) -> Result<Self, NavError> {
        if corners.len() < 3 {
            return Err(NavError::Invalid {
                what: "zone: fewer than three corners",
            });
        }
        if !corners.iter().flatten().all(|number| number.is_finite()) {
            return Err(NavError::NonFinite {
                what: "corner of a zone",
            });
        }
        if let Rule::AtMost(speed) = rule {
            check_positive(speed.get::<meter_per_second>(), "speed in a zone")?;
        }
        Ok(Self { corners, rule })
    }

    /// Its corners, north and east in metres.
    pub fn corners(&self) -> &[Vector2<f64>] {
        &self.corners
    }

    /// What holds in it.
    pub const fn inside(&self) -> Rule {
        self.rule
    }

    /// Whether all of a cell of the map is in it: a square around `middle` whose sides are `side` metres long.
    pub fn has_all_of(&self, middle: Vector2<f64>, side: f64) -> bool {
        self.has(middle) && !self.has_edge_in(middle, side)
    }

    /// Whether a line from the place to the north crosses the edge an odd number of times.
    fn has(&self, place: Vector2<f64>) -> bool {
        let next = self.corners.iter().cycle().skip(1);
        let crossings = self.corners.iter().zip(next).filter(|(from, to)| {
            let is_across = (from.y > place.y) != (to.y > place.y);
            let along = (place.y - from.y) / (to.y - from.y);
            is_across && place.x < from.x + (to.x - from.x) * along
        });
        crossings.count() % 2 == 1
    }

    /// Whether an edge goes through the square around `middle`. To touch it from outside isn't enough.
    fn has_edge_in(&self, middle: Vector2<f64>, side: f64) -> bool {
        // Less than half, for the noise of rounding.
        let half = side * (0.5 - 1e-6);
        let next = self.corners.iter().cycle().skip(1);
        let mut edges = self.corners.iter().zip(next);
        edges.any(|(from, to)| is_through(from - middle, to - middle, half))
    }
}

/// Whether the line between two places goes through the square around zero, whose sides are `half` metres away from there.
fn is_through(from: Vector2<f64>, to: Vector2<f64>, half: f64) -> bool {
    let way = to - from;
    // The part of the line that is between the sides, first to the north and south, then also to the east and west.
    let (mut begin, mut end) = (0.0_f64, 1.0_f64);
    for (from, way) in [(from.x, way.x), (from.y, way.y)] {
        if way.abs() > 0.0 {
            let (one, other) = ((-half - from) / way, (half - from) / way);
            begin = begin.max(one.min(other));
            end = end.min(one.max(other));
        } else if from.abs() > half {
            return false;
        }
    }
    begin <= end
}

impl Layer for Zone {
    fn rule(&self, place: Vector2<f64>) -> Rule {
        if self.has(place) { self.rule } else { Rule::Free }
    }

    fn rule_in(&self, middle: Vector2<f64>, side: f64) -> Rule {
        // If no edge goes through the cell, all of it is on the same side as its middle.
        if self.has_edge_in(middle, side) {
            self.rule
        } else {
            self.rule(middle)
        }
    }
}

/// What the layers said for each cell of a map.
#[derive(Clone, Debug)]
pub(super) struct Rules {
    frame: Frame,
    /// The fastest that the robot may drive in each cell, in metres per second. Zero is closed, and infinite is free. Empty if
    /// everything is free.
    fastest: Vec<f64>,
    /// The closed cells beside open ones.
    edges: Vec<Vector2<f64>>,
}

impl Rules {
    pub(super) fn of(layers: &[Arc<dyn Layer>], frame: Frame) -> Self {
        let cells = if layers.is_empty() {
            0
        } else {
            frame.height.saturating_mul(frame.width)
        };
        let fastest = (0..cells).map(|index| {
            let place = frame.middle(index);
            layers.iter().fold(f64::INFINITY, |fastest, layer| {
                let rule = match layer.rule_in(place, frame.cell) {
                    Rule::Free => f64::INFINITY,
                    // A number that makes no sense is no speed at which to drive.
                    Rule::AtMost(speed) => Some(speed.get::<meter_per_second>())
                        .filter(|speed| *speed > 0.0)
                        .unwrap_or(0.0),
                    Rule::Closed => 0.0,
                };
                fastest.min(rule)
            })
        });
        let mut rules = Self {
            fastest: fastest.collect(),
            frame,
            edges: Vec::new(),
        };
        let edges = (0..cells).filter(|index| rules.is_edge(*index));
        rules.edges = edges.map(|index| frame.middle(index)).collect();
        rules
    }

    fn is_edge(&self, index: usize) -> bool {
        let is_closed = |index: usize| self.fastest(index) <= 0.0;
        is_closed(index)
            && self
                .frame
                .beside(index)
                .into_iter()
                .flatten()
                .any(|beside| !is_closed(beside))
    }

    /// The fastest that the robot may drive in a cell, in metres per second. Zero is closed.
    pub(super) fn fastest(&self, index: usize) -> f64 {
        self.fastest.get(index).copied().unwrap_or(f64::INFINITY)
    }

    /// The same at a place.
    pub(super) fn fastest_at(&self, place: Vector2<f64>) -> f64 {
        let index = self.frame.index(place);
        index.map_or(f64::INFINITY, |index| self.fastest(index))
    }

    pub(super) const fn are_none(&self) -> bool {
        self.fastest.is_empty()
    }

    /// The closed cells beside open ones that are within `reach` metres of a place.
    pub(super) fn edges_near(&self, place: Vector2<f64>, reach: f64) -> impl Iterator<Item = Vector2<f64>> + '_ {
        let edges = self.edges.iter().copied();
        edges.filter(move |edge| (edge - place).amax() < reach)
    }
}

#[cfg(test)]
mod tests {
    use super::{Layer, Rule, Rules, Zone};
    use crate::route::ground::Frame;
    use std::sync::Arc;
    use strapdown::nalgebra::Vector2;
    use strapdown::uom::si::f64::Velocity;
    use strapdown::uom::si::velocity::meter_per_second;

    fn slowly(speed: f64) -> Rule {
        Rule::AtMost(Velocity::new::<meter_per_second>(speed))
    }

    fn square(south: f64, west: f64, side: f64, rule: Rule) -> Zone {
        let corners = [[0.0, 0.0], [side, 0.0], [side, side], [0.0, side]];
        let corners = corners.map(|corner| Vector2::from(corner) + Vector2::new(south, west));
        Zone::new(corners.to_vec(), rule).unwrap()
    }

    #[test]
    fn a_zone_ends_at_its_edge_also_with_a_dent() {
        let corners = [[0.0, 0.0], [4.0, 0.0], [4.0, 4.0], [2.0, 1.0], [0.0, 4.0]].map(Vector2::from);
        for corners in [corners.to_vec(), corners.into_iter().rev().collect()] {
            let zone = Zone::new(corners, Rule::Closed).unwrap();
            for (place, rule) in [
                ([2.0, 0.5], Rule::Closed),
                ([3.8, 3.0], Rule::Closed),
                ([0.2, 3.0], Rule::Closed),
                // In the dent.
                ([2.0, 2.0], Rule::Free),
                ([-0.1, 1.0], Rule::Free),
                ([5.0, 1.0], Rule::Free),
                ([2.0, -0.1], Rule::Free),
            ] {
                assert_eq!(zone.rule(place.into()), rule, "{place:?}");
            }
        }
    }

    #[test]
    fn a_zone_that_makes_no_sense_is_refused() {
        let corners = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]].map(Vector2::from).to_vec();
        assert!(Zone::new(corners[..2].to_vec(), Rule::Closed).is_err());
        assert!(Zone::new(corners.clone(), slowly(0.0)).is_err());
        assert!(Zone::new(corners.clone(), slowly(f64::NAN)).is_err());
        let mut broken = corners;
        broken[1].x = f64::INFINITY;
        assert!(Zone::new(broken, Rule::Closed).is_err());
    }

    /// How many cells of 0.1 m a closed zone closes, and that those with its corners are among them.
    fn closed_cells(corners: &[[f64; 2]]) -> usize {
        let frame = Frame {
            south_west: Vector2::zeros(),
            cell: 0.1,
            height: 10,
            width: 10,
        };
        let zone = Zone::new(corners.iter().copied().map(Vector2::from).collect(), Rule::Closed).unwrap();
        let rules = Rules::of(&[Arc::new(zone)], frame);
        (0..100).filter(|index| rules.fastest(*index) <= 0.0).count()
    }

    #[test]
    fn a_zone_smaller_than_a_cell_closes_all_that_it_touches() {
        assert_eq!(
            closed_cells(&[[0.01, 0.01], [0.03, 0.01], [0.03, 0.03], [0.01, 0.03]]),
            1
        );
        // Over a corner of four cells.
        assert_eq!(
            closed_cells(&[[0.09, 0.09], [0.11, 0.09], [0.11, 0.11], [0.09, 0.11]]),
            4
        );
        // A strip of 2 cm between the middles, straight and slanted.
        assert_eq!(closed_cells(&[[0.01, 0.0], [0.03, 0.0], [0.03, 1.0], [0.01, 1.0]]), 10);
        assert_eq!(closed_cells(&[[0.01, 0.0], [0.03, 0.0], [0.13, 1.0], [0.11, 1.0]]), 12);
        // One along the borders of the cells closes no others.
        assert_eq!(closed_cells(&[[0.2, 0.3], [0.5, 0.3], [0.5, 0.7], [0.2, 0.7]]), 12);
    }

    #[test]
    fn the_strictest_layer_counts() {
        let frame = Frame {
            south_west: Vector2::zeros(),
            cell: 0.1,
            height: 40,
            width: 40,
        };
        let layers: [Arc<dyn Layer>; 3] = [
            Arc::new(square(0.0, 0.0, 2.0, slowly(0.3))),
            Arc::new(square(1.0, 1.0, 2.0, slowly(0.1))),
            Arc::new(square(2.5, 2.5, 1.0, Rule::Closed)),
        ];
        let rules = Rules::of(&layers, frame);
        for (place, fastest) in [
            ([0.5, 0.5], 0.3),
            ([1.5, 1.5], 0.1),
            ([2.8, 2.8], 0.0),
            ([3.9, 0.5], f64::INFINITY),
        ] {
            assert_eq!(rules.fastest_at(place.into()), fastest, "{place:?}");
        }
        // The edge of the closed square has 10 cells on each side.
        assert_eq!(rules.edges_near(Vector2::new(3.0, 3.0), 2.0).count(), 36);
        assert!(Rules::of(&[], frame).are_none());
    }
}
