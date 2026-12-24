//! The greatest height that a route may use, and what the vehicle can fly below it.

use brant_flight::PathPoint;
use strapdown::uom::si::f64::Length;

use super::rule::FlightRule;
use super::search::Search;
use super::{RouteError, RouteRequest, abilities_at};

/// Where the lower ceilings are between the ends of the route and the highest ceiling. They are closer to each other further
/// down, because every metre of climb costs.
const LOWER_CEILINGS: [f64; 3] = [0.5, 0.25, 0.125];

/// A height that no route goes above, and the rule for the vehicle as it flies there. It flies no worse further down.
#[derive(Debug, Clone)]
pub(super) struct Ceiling {
    pub(super) height: Length,
    pub(super) rule: FlightRule,
}

impl Ceiling {
    pub(super) fn new(request: &RouteRequest, height: Length) -> Result<Self, RouteError> {
        Ok(Self {
            height,
            rule: FlightRule::new(request, &abilities_at(request, height)?),
        })
    }

    /// The route between the `ends` that costs least below this ceiling, or nothing if there is no way.
    pub(super) fn route(&self, ends: [PathPoint; 2]) -> Option<Vec<PathPoint>> {
        Search::new(&self.rule, ends, self.height).route()
    }

    /// Whether there is a way by `rule` between the places at this height above the `ends`.
    pub(super) fn has_a_way_without_climb(&self, rule: &FlightRule, ends: [PathPoint; 2]) -> bool {
        let height = self.height;
        let ends = ends.map(|end| PathPoint { height, ..end });
        Search::new(rule, ends, height).route().is_some()
    }

    /// This ceiling and lower ones, down to the lowest, which is `at_the_ends` of the route.
    pub(super) fn with_lower_ones(self, request: &RouteRequest, at_the_ends: Self) -> Result<Vec<Self>, RouteError> {
        let (lowest, highest) = (at_the_ends.height, self.height);
        if highest <= lowest {
            return Ok(vec![self]);
        }
        let mut ceilings = vec![self];
        for part in LOWER_CEILINGS {
            ceilings.push(Self::new(request, lowest + part * (highest - lowest))?);
        }
        ceilings.push(at_the_ends);
        Ok(ceilings)
    }
}
