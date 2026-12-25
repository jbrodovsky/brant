//! Places that are linked by how each lies as seen from another, and the poses that fit all links best.

use std::cmp::Reverse;
use std::collections::BinaryHeap;

use strapdown::nalgebra::{Matrix3, Rotation2, Vector3};

use crate::matching::covariance_of;
use crate::place::{Place, Uncertain, wrapped};

/// The poses are improved at most so many times, each time from a new linearization.
const MOST_ROUNDS: u32 = 30;
/// Poses that change by less than this, in metres and radians, are settled.
const SETTLED: f64 = 1e-6;
/// The equations of a round are solved once what is left of them is this small a part of what there was.
const SOLVED: f64 = 1e-9;
/// At most so many steps for that.
const MOST_STEPS: u32 = 500;
/// A closed loop that is off by more than this, as the square of its standard deviations, loses its weight.
const DOUBTED: f64 = 10.0;
/// The least part of itself that is added to the diagonal of the equations, once a step has made the fit worse.
const LEAST_DAMPING: f64 = 1e-4;
/// The deviation of a direction of which a link says nothing, in metres and radians.
const UNKNOWN: f64 = 30.0;

/// How one place lies as seen from another.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Link {
    pub(crate) from: usize,
    pub(crate) to: usize,
    /// Where `to` is as seen from `from`.
    pub(crate) moved: Place,
    /// The inverse of the covariance of that. It is zero in a direction of which nothing is known.
    pub(crate) information: Matrix3<f64>,
}

impl Link {
    /// How far off it is with these poses, in the axes of the place it is from.
    fn error(&self, from: &Place, to: &Place) -> Vector3<f64> {
        let now = from.to(to);
        let off = now.position - self.moved.position;
        Vector3::new(off.x, off.y, wrapped(now.heading - self.moved.heading))
    }
}

/// The way of the robot as places, each linked to the one before, with loops that link places which the robot came to again.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Graph {
    places: Vec<Place>,
    /// From each place to the next.
    way: Vec<Link>,
    loops: Vec<Link>,
}

/// What a link adds to the equations of a round.
struct Term {
    from: usize,
    to: usize,
    /// The blocks of the matrix at `from`, at `to`, and between them.
    corner: Matrix3<f64>,
    far_corner: Matrix3<f64>,
    between: Matrix3<f64>,
}

/// The equations of one round. The matrix is sparse: blocks on its diagonal, and one for each link.
struct Equations {
    diagonal: Vec<Matrix3<f64>>,
    terms: Vec<Term>,
    right: Vec<Vector3<f64>>,
}

/// Solves the equations of the way alone, which is one pass forth and one back.
struct AlongTheWay {
    inverses: Vec<Matrix3<f64>>,
    /// What each place takes from the one before.
    before: Vec<Matrix3<f64>>,
}

impl Graph {
    pub(crate) fn new(start: Place) -> Self {
        Self {
            places: vec![start],
            way: Vec::new(),
            loops: Vec::new(),
        }
    }

    pub(crate) fn places(&self) -> &[Place] {
        &self.places
    }

    pub(crate) const fn last(&self) -> usize {
        self.way.len()
    }

    pub(crate) fn place(&self, at: usize) -> Place {
        self.places.get(at).copied().unwrap_or(Place::HERE)
    }

    /// Goes on to a new place.
    pub(crate) fn push(&mut self, moved: &Uncertain) {
        let from = self.last();
        self.places.push(self.place(from).then(&moved.place));
        self.way.push(Link {
            from,
            to: from.saturating_add(1),
            moved: moved.place,
            information: moved.covariance.try_inverse().unwrap_or_default(),
        });
    }

    /// Adds a loop, if it isn't there yet.
    pub(crate) fn close(&mut self, link: Link) {
        if !self.has(&link) {
            self.loops.push(link);
        }
    }

    pub(crate) fn has(&self, link: &Link) -> bool {
        let is_it = |other: &Link| (other.from, other.to) == (link.from, link.to);
        self.loops.iter().rev().any(is_it)
    }

    /// How many loops are closed and believed.
    pub(crate) fn believed(&self) -> usize {
        self.loops.iter().filter(|link| self.weight(link) > 0.5).count()
    }

    /// How uncertain each place is as seen from this one, by the surest way along the links.
    ///
    /// This is a little more than the truth, as it counts one way only (Olson, 2008).
    pub(crate) fn seen_from(&self, from: usize) -> Vec<Option<Uncertain>> {
        let mut neighbours: Vec<Vec<(usize, Uncertain)>> = vec![Vec::new(); self.places.len()];
        for link in self.way.iter().chain(self.believed_loops()) {
            let forth = Uncertain {
                place: self.place(link.from).to(&self.place(link.to)),
                covariance: covariance_of(&link.information, UNKNOWN),
            };
            for (at, to, seen) in [(link.from, link.to, forth), (link.to, link.from, forth.back())] {
                if let Some(neighbours) = neighbours.get_mut(at) {
                    neighbours.push((to, seen));
                }
            }
        }
        let mut seen: Vec<Option<Uncertain>> = vec![None; self.places.len()];
        // The bits of positive numbers have the order of the numbers.
        let rank = |seen: &Uncertain| seen.covariance.trace().max(0.0).to_bits();
        let mut open = vec![Some(Uncertain::HERE)];
        let mut order = BinaryHeap::from([Reverse((0, from, 0_usize))]);
        while let Some(Reverse((_, at, which))) = order.pop() {
            let Some(here) = open.get(which).copied().flatten() else {
                continue;
            };
            let Some(place @ None) = seen.get_mut(at) else { continue };
            *place = Some(here);
            for (to, step) in neighbours.get(at).into_iter().flatten() {
                if seen.get(*to).is_some_and(Option::is_none) {
                    let there = here.then(step);
                    order.push(Reverse((rank(&there), *to, open.len())));
                    open.push(Some(there));
                }
            }
        }
        seen
    }

    fn believed_loops(&self) -> impl Iterator<Item = &Link> {
        self.loops.iter().filter(|link| self.weight(link) > 0.5)
    }

    /// How much a loop counts, from 0 to 1. One that contradicts the others counts less and less, so that a wrong one is taken
    /// back. This is the scaling of Agarwal, Tipaldi, Spinello, Stachniss and Burgard (2013).
    fn weight(&self, link: &Link) -> f64 {
        let scale = (2.0 * DOUBTED / (DOUBTED + self.off(link))).min(1.0);
        scale * scale
    }

    /// How far off a link is, as the square of its standard deviations.
    fn off(&self, link: &Link) -> f64 {
        let error = link.error(&self.place(link.from), &self.place(link.to));
        error.dot(&(link.information * error))
    }

    /// How badly the poses fit all links. This is what [`settle`](Self::settle) makes as small as it can.
    fn misfit(&self) -> f64 {
        let way: f64 = self.way.iter().map(|link| self.off(link)).sum();
        // Its slope is the weight, so a loop that is far off adds at most three times the limit.
        let loops = self.loops.iter().map(|link| match self.off(link) {
            off if off > DOUBTED => DOUBTED * (3.0 * off - DOUBTED) / (DOUBTED + off),
            off => off,
        });
        way + loops.sum::<f64>()
    }

    /// Finds the poses that fit all links best. The first place stays where it is, and the poses never fit worse than before.
    pub(crate) fn settle(&mut self) {
        let mut damping = 0.0;
        for _ in 0..MOST_ROUNDS {
            if self.improve(&mut damping) {
                return;
            }
        }
    }

    /// One round of it. Returns whether the poses are settled.
    ///
    /// A step that makes the fit worse isn't taken. Then the next ones are shorter, as Levenberg (1944) and Marquardt (1963) do.
    fn improve(&mut self, damping: &mut f64) -> bool {
        let steps = self.equations(*damping).solve();
        let misfit = self.misfit();
        let before = self.places.clone();
        for (place, step) in self.places.iter_mut().zip(&steps) {
            place.position += step.xy();
            place.heading += step.z;
        }
        // Not so either if a step isn't a number.
        if self.misfit() <= misfit {
            *damping = if *damping > LEAST_DAMPING { *damping / 10.0 } else { 0.0 };
        } else {
            self.places = before;
            *damping = (*damping * 10.0).max(LEAST_DAMPING);
        }
        steps.iter().all(|step| step.amax() < SETTLED)
    }

    /// The more `damping`, the shorter the steps that solve them.
    fn equations(&self, damping: f64) -> Equations {
        let nothing = Matrix3::zeros();
        let mut equations = Equations {
            diagonal: vec![nothing; self.places.len()],
            terms: Vec::new(),
            right: vec![Vector3::zeros(); self.places.len()],
        };
        let way = self.way.iter().map(|link| (link, 1.0));
        let loops = self.loops.iter().map(|link| (link, self.weight(link)));
        for (link, weight) in way.chain(loops) {
            equations.add(link, weight, &self.place(link.from), &self.place(link.to));
        }
        for diagonal in &mut equations.diagonal {
            *diagonal += Matrix3::from_diagonal(&(diagonal.diagonal() * damping));
        }
        equations.hold_the_first();
        equations
    }
}

impl Equations {
    fn add(&mut self, link: &Link, weight: f64, from: &Place, to: &Place) {
        let error = link.error(from, to);
        let seen = from.to(to).position;
        let axes = Rotation2::new(-from.heading).to_homogeneous();
        // How the error changes with north, east and heading of the two places.
        let mut by_from = -axes;
        by_from.m13 = seen.y;
        by_from.m23 = -seen.x;
        let by_to = axes;
        let information = link.information * weight;
        let term = Term {
            from: link.from,
            to: link.to,
            corner: by_from.transpose() * information * by_from,
            far_corner: by_to.transpose() * information * by_to,
            between: by_from.transpose() * information * by_to,
        };
        let ends = [
            (term.from, term.corner, by_from.transpose()),
            (term.to, term.far_corner, by_to.transpose()),
        ];
        for (at, corner, change) in ends {
            if let Some(diagonal) = self.diagonal.get_mut(at) {
                *diagonal += corner;
            }
            if let Some(right) = self.right.get_mut(at) {
                *right -= change * information * error;
            }
        }
        self.terms.push(term);
    }

    fn hold_the_first(&mut self) {
        if let Some(diagonal) = self.diagonal.first_mut() {
            *diagonal = Matrix3::identity();
        }
        if let Some(right) = self.right.first_mut() {
            *right = Vector3::zeros();
        }
        self.terms.retain(|term| term.from != 0 && term.to != 0);
    }

    fn times(&self, steps: &[Vector3<f64>]) -> Vec<Vector3<f64>> {
        let mut product: Vec<_> = self
            .diagonal
            .iter()
            .zip(steps)
            .map(|(block, step)| block * step)
            .collect();
        let step = |at: usize| steps.get(at).copied().unwrap_or_default();
        for term in &self.terms {
            if let Some(product) = product.get_mut(term.from) {
                *product += term.between * step(term.to);
            }
            if let Some(product) = product.get_mut(term.to) {
                *product += term.between.transpose() * step(term.from);
            }
        }
        product
    }

    /// The method of conjugate gradients. Every step solves the way exactly, so what is left to find out are the loops, which are
    /// few.
    fn solve(&self) -> Vec<Vector3<f64>> {
        let way = AlongTheWay::new(self);
        let mut steps = vec![Vector3::zeros(); self.right.len()];
        let mut rest = self.right.clone();
        let mut towards = way.solve(&rest);
        let mut direction = towards.clone();
        let mut size = dot(&rest, &towards);
        let enough = size * SOLVED * SOLVED;
        for _ in 0..MOST_STEPS {
            // Written so that it also ends if the size isn't a number.
            let is_left = size > enough && size > f64::MIN_POSITIVE;
            let change = self.times(&direction);
            let slope = dot(&direction, &change);
            // Without a slope, the equations say nothing about this direction.
            if !(is_left && slope > f64::MIN_POSITIVE) {
                break;
            }
            let part = size / slope;
            add(&mut steps, part, &direction);
            add(&mut rest, -part, &change);
            towards = way.solve(&rest);
            let new = dot(&rest, &towards);
            let old = std::mem::replace(&mut direction, towards.clone());
            add(&mut direction, new / size, &old);
            size = new;
        }
        steps
    }
}

fn dot(one: &[Vector3<f64>], other: &[Vector3<f64>]) -> f64 {
    one.iter().zip(other).map(|(one, other)| one.dot(other)).sum()
}

fn add(to: &mut [Vector3<f64>], part: f64, more: &[Vector3<f64>]) {
    for (to, more) in to.iter_mut().zip(more) {
        *to += more * part;
    }
}

impl AlongTheWay {
    fn new(equations: &Equations) -> Self {
        // What links each place to the one before.
        let mut links = vec![Matrix3::zeros(); equations.diagonal.len()];
        for term in &equations.terms {
            if term.to == term.from.saturating_add(1)
                && let Some(link) = links.get_mut(term.to)
            {
                *link += term.between.transpose();
            }
        }
        let mut inverses: Vec<Matrix3<f64>> = Vec::with_capacity(links.len());
        let mut before = Vec::with_capacity(links.len());
        for (block, link) in equations.diagonal.iter().zip(&links) {
            let last = inverses.last().copied().unwrap_or_default();
            let share = link * last;
            let rest = block - share * link.transpose();
            inverses.push(rest.try_inverse().unwrap_or_default());
            before.push(share);
        }
        Self { inverses, before }
    }

    fn solve(&self, right: &[Vector3<f64>]) -> Vec<Vector3<f64>> {
        let mut last = Vector3::zeros();
        let forth: Vec<_> = right
            .iter()
            .zip(&self.before)
            .map(|(right, share)| {
                last = right - share * last;
                last
            })
            .collect();
        // What the place after takes from this one.
        let mut after = Vector3::zeros();
        let backwards = forth.iter().zip(&self.inverses).zip(&self.before).rev();
        let mut solution: Vec<_> = backwards
            .map(|((forth, inverse), share)| {
                let step = inverse * forth - after;
                after = share.transpose() * step;
                step
            })
            .collect();
        solution.reverse();
        solution
    }
}

#[cfg(test)]
mod tests {
    use super::{Graph, Link};
    use crate::place::{Place, Uncertain};
    use strapdown::nalgebra::{Matrix3, Vector2, Vector3};

    fn place(north: f64, east: f64, heading: f64) -> Place {
        Place {
            position: Vector2::new(north, east),
            heading,
        }
    }

    /// Twice around a square of 10 m by a robot that measures every way 1% too long and every turn 0.5 degrees too large, and
    /// where it truly was.
    fn twice_around() -> (Graph, Vec<Place>) {
        let mut graph = Graph::new(Place::HERE);
        let mut truth = vec![Place::HERE];
        let covariance = Matrix3::from_diagonal(&Vector3::new(4e-4, 4e-4, 1e-4));
        for step in 1..=80_u32 {
            let turn = if step % 10 == 0 { 90_f64.to_radians() } else { 0.0 };
            truth.push(truth.last().unwrap().then(&place(1.0, 0.0, turn)));
            let off = if turn > 0.0 { 0.5_f64.to_radians() } else { 0.0 };
            graph.push(&Uncertain {
                place: place(1.01, 0.0, turn + off),
                covariance,
            });
        }
        (graph, truth)
    }

    fn farthest_off(graph: &Graph, truth: &[Place]) -> f64 {
        let pairs = graph.places().iter().zip(truth);
        pairs
            .map(|(place, truth)| (place.position - truth.position).norm())
            .fold(0.0, f64::max)
    }

    /// The robot sees that it is at a place where it was before.
    fn seen(from: usize, to: usize, moved: Place) -> Link {
        Link {
            from,
            to,
            moved,
            information: Matrix3::from_diagonal_element(1e4),
        }
    }

    #[test]
    fn a_closed_loop_spreads_the_error() {
        let (mut graph, truth) = twice_around();
        let before = farthest_off(&graph, &truth);
        for at in [40, 60, 80] {
            graph.close(seen(at - 40, at, place(0.0, 0.0, 0.0)));
        }
        graph.settle();
        let after = farthest_off(&graph, &truth);
        assert!(before > 0.4 && after < before / 3.0, "{before} {after}");
        assert_eq!(graph.believed(), 3);
        // It is the best: every place is pushed as much to one side as to the other.
        let left = graph.equations(0.0).right;
        assert!(left.iter().all(|push| push.amax() < 1e-3));
    }

    #[test]
    fn a_wrong_loop_is_taken_back() {
        let (mut graph, truth) = twice_around();
        for at in [40, 50, 60, 70, 80] {
            graph.close(seen(at - 40, at, place(0.0, 0.0, 0.0)));
        }
        graph.settle();
        let right = farthest_off(&graph, &truth);
        // Two sides of the square look alike.
        graph.close(seen(5, 65, place(0.0, 0.0, 0.0)));
        graph.settle();
        let wrong = farthest_off(&graph, &truth);
        assert!(wrong < right + 0.02, "{right} {wrong}");
        assert_eq!(graph.believed(), 5);
    }

    #[test]
    fn a_loop_makes_places_surer() {
        let (mut graph, _) = twice_around();
        let deviation = |graph: &Graph| graph.seen_from(80)[2].unwrap().covariance.trace().sqrt();
        let before = deviation(&graph);
        graph.close(seen(0, 40, place(0.0, 0.0, 0.0)));
        graph.settle();
        assert!(deviation(&graph) < 0.8 * before);
        // As seen from there and as seen from here are the same.
        let there = graph.seen_from(80)[2].unwrap();
        let here = graph.seen_from(2)[80].unwrap().back();
        assert!((there.place.position - here.place.position).norm() < 1e-9);
        assert!((there.covariance - here.covariance).amax() < 1e-9 * there.covariance.amax());
    }

    /// The way is so uncertain that the loop bends it a lot. Then whole steps go too far.
    #[test]
    fn no_step_makes_the_fit_worse() {
        for turn in 1..=12 {
            let (mut graph, _) = twice_around();
            for link in &mut graph.way {
                link.information /= 1000.0;
            }
            let turn = 0.5 * f64::from(turn);
            let mut link = seen(0, 80, place(turn, -2.0 * turn, turn));
            link.information /= 100.0;
            graph.close(link);
            let mut damping = 0.0;
            for _ in 0..30 {
                let before = graph.misfit();
                graph.improve(&mut damping);
                let after = graph.misfit();
                assert!(after <= before * (1.0 + 1e-9), "{turn}: {before} {after}");
            }
        }
    }

    #[test]
    fn a_link_that_is_not_a_number_moves_nothing() {
        let (mut graph, _) = twice_around();
        graph.close(seen(0, 40, place(f64::NAN, 0.0, 0.0)));
        let before = graph.places().to_vec();
        graph.settle();
        assert_eq!(graph.places(), before);
    }
}
