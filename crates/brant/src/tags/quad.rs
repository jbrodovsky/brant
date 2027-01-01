//! Four straight edges, from the points of a border.

use num_traits::ToPrimitive;
use strapdown::nalgebra::{Matrix2, Vector2};

use crate::tags::Picture;
use crate::tags::regions::Border;

/// How far the points of an edge may be from a straight line: the mean of the squares, in pixels squared.
const LARGEST_SPREAD: f64 = 1.0;

/// An edge has to have this many points.
const LEAST_POINTS_ON_AN_EDGE: usize = 5;

/// So far from a first guess the true edge is looked for, in pixels, to each side.
const REACH: f64 = 2.5;

/// The same as a share of the width of a cell, for small tags. Two cells further in, the pattern has edges of its own.
const REACH_IN_CELLS: f64 = 1.0;

/// So many times it looks for the edges at most, and stops when no corner moves by more than so many pixels.
const MOST_LOOKS: u32 = 6;
const SETTLED: f64 = 0.02;

/// The share of an edge at each end that is left out: there, the next edge blurs it.
const MARGIN: f64 = 0.1;

/// A straight line.
#[derive(Clone, Copy, Debug)]
struct Line {
    point: Vector2<f64>,
    /// At a right angle to the line, with a length of one.
    normal: Vector2<f64>,
}

/// Points of a line, added up with their weights.
#[derive(Clone, Copy, Debug, Default)]
struct Sums {
    count: usize,
    weight: f64,
    first: Vector2<f64>,
    second: Matrix2<f64>,
}

impl Sums {
    fn add(&mut self, point: Vector2<f64>, weight: f64) {
        self.count = self.count.saturating_add(1);
        self.weight += weight;
        self.first += point * weight;
        self.second += point * point.transpose() * weight;
    }

    /// The line with the least squares, and the mean of the squares.
    fn line(&self) -> Option<(Line, f64)> {
        if self.count < 2 || self.weight <= 0.0 {
            return None;
        }
        let middle = self.first / self.weight;
        let spread = self.second / self.weight - middle * middle.transpose();
        let axes = spread.symmetric_eigen();
        let (smaller, value) = axes.eigenvalues.argmin();
        let normal = axes.eigenvectors.column_iter().nth(smaller)?.into_owned();
        Some((Line { point: middle, normal }, value))
    }
}

impl Line {
    fn distance(&self, point: Vector2<f64>) -> f64 {
        self.normal.dot(&(point - self.point))
    }

    fn meet(&self, other: &Self) -> Option<Vector2<f64>> {
        let rows = Matrix2::from_rows(&[self.normal.transpose(), other.normal.transpose()]);
        let sides = Vector2::new(self.normal.dot(&self.point), other.normal.dot(&other.point));
        // Nearly parallel ones meet far away.
        (rows.determinant().abs() > 0.05).then_some(())?;
        rows.lu().solve(&sides)
    }
}

/// Four corners, clockwise as one sees them in the picture.
pub(crate) type Corners = [Vector2<f64>; 4];

fn cross(one: Vector2<f64>, other: Vector2<f64>) -> f64 {
    one.x * other.y - one.y * other.x
}

/// Each corner with the next one.
const fn edges(corners: &Corners) -> [(Vector2<f64>, Vector2<f64>); 4] {
    let [first, second, third, fourth] = *corners;
    [(first, second), (second, third), (third, fourth), (fourth, first)]
}

/// How long the shortest edge is, in pixels.
fn shortest_edge(corners: &Corners) -> f64 {
    let lengths = edges(corners).map(|(from, to)| (to - from).norm());
    lengths.into_iter().fold(f64::INFINITY, f64::min)
}

/// Whether the corners go round clockwise, and each of them points outwards.
fn is_convex(corners: &Corners) -> bool {
    let [first, second, third, fourth] = edges(corners).map(|(from, to)| to - from);
    let turns = [
        cross(first, second),
        cross(second, third),
        cross(third, fourth),
        cross(fourth, first),
    ];
    // In a picture, y goes down.
    turns.iter().all(|turn| *turn > 0.0)
}

/// Where the four lines meet, each with the one before it.
fn corners_of(lines: [Line; 4]) -> Option<Corners> {
    let [first, second, third, fourth] = lines;
    Some([
        fourth.meet(&first)?,
        first.meet(&second)?,
        second.meet(&third)?,
        third.meet(&fourth)?,
    ])
}

/// The point that is furthest by this measure.
fn furthest(border: &Border, measure: impl Fn(Vector2<f64>) -> f64) -> Option<Vector2<f64>> {
    let points = border.iter().map(|point| (measure(*point), *point));
    points
        .max_by(|(one, _), (other, _)| one.total_cmp(other))
        .map(|(_, point)| point)
}

/// Four corners of the border if it had some, clockwise.
///
/// Whatever is furthest from anything in a figure with straight edges is a corner. So these are the corners of a square, however it
/// is seen.
fn guess(border: &Border) -> Option<Corners> {
    let middle = border.iter().sum::<Vector2<f64>>() / border.len() as f64;
    let first = furthest(border, |point| (point - middle).norm_squared())?;
    let second = furthest(border, |point| (point - first).norm_squared())?;
    let along = second - first;
    let third = furthest(border, |point| cross(along, point - first).abs())?;
    // Clockwise, so that what is outside has a negative side.
    let triangle = if cross(along, third - first) > 0.0 {
        [first, second, third]
    } else {
        [second, first, third]
    };
    let [one, two, three] = triangle;
    let sides = [(one, two, three), (two, three, one), (three, one, two)];
    let outside = |from: Vector2<f64>, to: Vector2<f64>, point: Vector2<f64>| -cross(to - from, point - from);
    // For each side, the point that makes the largest triangle with it.
    let found = sides.into_iter().filter_map(|(from, to, opposite)| {
        let point = furthest(border, |point| outside(from, to, point))?;
        Some((outside(from, to, point), [from, point, to, opposite]))
    });
    let (_, corners) = found.max_by(|(one, _), (other, _)| one.total_cmp(other))?;
    Some(corners)
}

/// The four corners of the border, if it has four straight edges of at least `least_edge` pixels.
pub(crate) fn fit(border: &Border, least_edge: f64) -> Option<Corners> {
    let guess = guess(border)?;
    (is_convex(&guess) && shortest_edge(&guess) >= least_edge).then_some(())?;
    let mut sums = [Sums::default(); 4];
    let sides = edges(&guess).map(|(from, to)| (from, (to - from).normalize()));
    for point in border {
        let distances = sides.map(|(from, along)| cross(along, point - from).abs());
        let nearest = distances
            .iter()
            .zip(&mut sums)
            .min_by(|(one, _), (other, _)| one.total_cmp(other));
        if let Some((_, sums)) = nearest {
            sums.add(*point, 1.0);
        }
    }
    let lines = each(sums, |sums| {
        let (line, spread) = sums.line()?;
        (sums.count >= LEAST_POINTS_ON_AN_EDGE && spread <= LARGEST_SPREAD).then_some(line)
    })?;
    let corners = corners_of(lines)?;
    (is_convex(&corners) && shortest_edge(&corners) >= least_edge).then_some(corners)
}

/// Calls a function with each of four, and gives nothing if it gives nothing for one of them.
fn each<T, U>(four: [T; 4], change: impl Fn(T) -> Option<U>) -> Option<[U; 4]> {
    let [first, second, third, fourth] = four.map(change);
    Some([first?, second?, third?, fourth?])
}

/// The same corners to a fraction of a pixel: each edge is put where the brightness changes most, from black inside to white outside.
///
/// It looks again from where it came to, as the first guess may be from the outer edge of the paper. Then only a part of the change
/// is within reach at first.
pub(crate) fn refine(picture: &Picture<'_>, corners: &Corners) -> Option<Corners> {
    let mut refined = *corners;
    for _ in 0..MOST_LOOKS {
        let before = refined;
        refined = look(picture, &before)?;
        if furthest_move(&before, &refined) < SETTLED {
            break;
        }
    }
    (furthest_move(corners, &refined) < 2.0 * REACH && is_convex(&refined)).then_some(refined)
}

fn furthest_move(before: &Corners, after: &Corners) -> f64 {
    let moves = before.iter().zip(after).map(|(before, after)| (after - before).norm());
    moves.fold(0.0, f64::max)
}

/// Finds the edges near these ones.
fn look(picture: &Picture<'_>, corners: &Corners) -> Option<Corners> {
    let reach = REACH.min(REACH_IN_CELLS * shortest_edge(corners) / 8.0);
    corners_of(each(edges(corners), |(from, to)| find_edge(picture, from, to, reach))?)
}

fn find_edge(picture: &Picture<'_>, from: Vector2<f64>, to: Vector2<f64>, reach: f64) -> Option<Line> {
    let along = to - from;
    let length = along.norm();
    // The corners go clockwise, so this points out of the tag.
    let outwards = Vector2::new(along.y, -along.x) / length;
    // Once in each pixel, and eight times at least.
    let steps = length.ceil().clamp(8.0, 400.0).to_u32()?;
    let mut sums = Sums::default();
    for step in 0..=steps {
        let share = MARGIN + (1.0 - 2.0 * MARGIN) * f64::from(step) / f64::from(steps);
        let place = from + along * share;
        if let Some((offset, weight)) = steepest(picture, place, outwards, reach) {
            sums.add(place + outwards * offset, weight);
        }
    }
    let (line, _) = sums.line()?;
    // Fewer than half of them mean that something is in front of the edge, or that it isn't in the picture.
    (sums.count >= (steps as usize).div_ceil(2) && line.distance(from).abs() < 2.0 * REACH).then_some(line)
}

/// How far along `outwards` the brightness rises most, and how much to count on that.
fn steepest(picture: &Picture<'_>, place: Vector2<f64>, outwards: Vector2<f64>, reach: f64) -> Option<(f64, f64)> {
    const STEPS: i32 = 10;
    let mut weights = 0.0;
    let mut offsets = 0.0;
    for step in -STEPS..=STEPS {
        let offset = reach * f64::from(step) / f64::from(STEPS);
        let at = |offset: f64| picture.sample(place + outwards * offset);
        let rise = (at(offset + 1.0)? - at(offset - 1.0)?).max(0.0);
        weights += rise * rise;
        offsets += rise * rise * offset;
    }
    // The noise of a dark picture alone doesn't make an edge.
    (weights > 400.0).then(|| (offsets / weights, 1.0))
}

#[cfg(test)]
mod tests {
    use super::{fit, guess};
    use num_traits::ToPrimitive;
    use strapdown::nalgebra::Vector2;

    /// Points on the edges of a figure, once in each pixel.
    fn border(corners: &[(f64, f64)]) -> Vec<Vector2<f64>> {
        let next = corners.iter().cycle().skip(1);
        let edges = corners
            .iter()
            .zip(next)
            .map(|(from, to)| (Vector2::new(from.0, from.1), Vector2::new(to.0, to.1)));
        let points = edges.flat_map(|(from, to)| {
            let steps = (to - from).norm().ceil().to_u32().unwrap();
            (0..steps).map(move |step| from + (to - from) * (f64::from(step) / f64::from(steps)))
        });
        points.collect()
    }

    #[test]
    fn it_finds_the_corners_however_a_square_is_seen() {
        for corners in [
            [(10.0, 10.0), (50.0, 10.0), (50.0, 50.0), (10.0, 50.0)],
            [(30.0, 5.0), (55.0, 30.0), (30.0, 55.0), (5.0, 30.0)],
            // From close by and from the side: the longest edge is longer than the diagonals.
            [(10.0, 10.0), (90.0, 40.0), (90.0, 60.0), (10.0, 110.0)],
            [(10.0, 10.0), (30.0, 12.0), (28.0, 90.0), (5.0, 80.0)],
        ] {
            let found = fit(&border(&corners), 8.0).unwrap();
            let expected = corners.map(|(x, y)| Vector2::new(x, y));
            let is_there = |corner: &Vector2<f64>| found.iter().any(|found| (found - corner).norm() < 0.6);
            assert!(expected.iter().all(is_there), "{found:?} instead of {expected:?}");
        }
    }

    #[test]
    fn what_is_round_or_has_three_corners_is_none() {
        let round = (0..200).map(|step| f64::from(step) * 0.01 * std::f64::consts::PI);
        let round: Vec<_> = round
            .map(|angle| Vector2::new(50.0 + 30.0 * angle.cos(), 50.0 + 30.0 * angle.sin()))
            .collect();
        assert_eq!(fit(&round, 8.0), None);
        let triangle = border(&[(10.0, 10.0), (90.0, 10.0), (50.0, 80.0)]);
        assert_eq!(fit(&triangle, 8.0), None);
        assert_eq!(guess(&Vec::new()), None);
    }
}
