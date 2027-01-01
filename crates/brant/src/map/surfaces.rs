//! The walls that a scan saw, as short pieces that point into the room.

use strapdown::nalgebra::{Matrix2, Rotation2, SymmetricEigen, Vector2, try_convert};

use crate::map::place::Place;
use crate::map::points::ScanPoints;

/// Which way a wall runs is found from the points within this many metres, or from two on each side if they are farther apart.
const PIECE: f64 = 0.2;
/// Two points one after the other that are farther apart than this aren't on one wall.
const LARGEST_GAP: f64 = 0.6;
/// How far the points may be off a straight line, as a standard deviation in metres.
const ROUGHEST: f64 = 0.03;
/// How many times longer than thick a piece of wall has to be.
const STRAIGHTEST: f64 = 4.0;
/// Within this sine of its angle to a wall, a ray may see either side. The direction of a piece is off by a few degrees.
const SIDEWAYS: f64 = 0.1;
/// The side of the squares in which pieces are looked up.
const SQUARE: f64 = 0.25;
/// Larger rooms get larger squares, so that there are never more than this many along a side.
const MOST_SQUARES: f64 = 512.0;

/// A short piece of a wall.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Surface {
    /// A point on it.
    pub(super) point: Vector2<f64>,
    /// The unit vector across it. If a scan saw it, this points to the side from which that was.
    pub(super) normal: Vector2<f64>,
}

impl Surface {
    /// The same piece with its normal towards the `lidar` that saw it.
    fn towards(self, lidar: Vector2<f64>) -> Self {
        let is_away = self.normal.dot(&(self.point - lidar)) > 0.0;
        Self {
            normal: if is_away { -self.normal } else { self.normal },
            ..self
        }
    }

    /// Whether something that looks in this direction sees the side of it that was seen before. Along the wall, that may be so.
    fn faces(&self, direction: Vector2<f64>) -> bool {
        self.normal.dot(&direction) < SIDEWAYS * direction.norm()
    }

    /// The same piece, as seen from where the robot that saw it is at `robot`.
    pub(super) fn seen_from(&self, robot: &Place) -> Self {
        Self {
            point: robot.out_of(self.point),
            normal: Rotation2::new(robot.heading) * self.normal,
        }
    }
}

/// The pieces of wall of one scan or more, sorted into squares so that the nearest is found fast.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Surfaces {
    corner: Vector2<f64>,
    square: f64,
    /// How many squares there are to the north and to the east.
    size: [usize; 2],
    /// Where the pieces of each square begin in the list, and at the end how many there are.
    begins: Vec<usize>,
    surfaces: Vec<Surface>,
}

/// The pieces of wall that a scan saw.
pub(super) fn surfaces_of(scan: &ScanPoints) -> Vec<Surface> {
    // They are in the order in which they were measured.
    let points = scan.points();
    let one = |at| Some(surface_at(points, at)?.towards(scan.sensor()));
    (0..points.len()).filter_map(one).collect()
}

/// The points beside `at` on one side that are on the same piece of wall.
fn neighbours<'a>(
    here: Vector2<f64>,
    beside: impl Iterator<Item = &'a Vector2<f64>>,
) -> impl Iterator<Item = Vector2<f64>> {
    let mut last = here;
    beside.enumerate().map_while(move |(count, point)| {
        let is_near = (point - last).norm() < LARGEST_GAP && (count < 2 || (point - here).norm() < PIECE);
        last = *point;
        is_near.then_some(*point)
    })
}

/// Fits a line to the points around one of them.
fn surface_at(points: &[Vector2<f64>], at: usize) -> Option<Surface> {
    let (before, rest) = points.split_at_checked(at)?;
    let (here, after) = rest.split_first()?;
    let beside = neighbours(*here, before.iter().rev()).chain(neighbours(*here, after.iter()));
    surface_through(*here, beside.chain([*here]))
}

/// The line through a group of points, at the one that is nearest to `here`.
pub(super) fn surface_through(here: Vector2<f64>, group: impl Iterator<Item = Vector2<f64>>) -> Option<Surface> {
    let mut sums = (0.0, Vector2::zeros(), Matrix2::zeros());
    for point in group.map(|point| point - here) {
        sums = (sums.0 + 1.0, sums.1 + point, sums.2 + point * point.transpose());
    }
    let (count, sum, squares) = sums;
    if count < 4.0 {
        return None;
    }
    let middle = sum / count;
    let shape = SymmetricEigen::new(squares / count - middle * middle.transpose());
    let thin = shape.eigenvalues.imin();
    let thickness = libm::sqrt(shape.eigenvalues.min().max(0.0));
    let length = libm::sqrt(shape.eigenvalues.max());
    let normal = shape.eigenvectors.column(thin).into_owned();
    (thickness < ROUGHEST && length > STRAIGHTEST * thickness).then_some(Surface {
        point: here + normal * middle.dot(&normal),
        normal,
    })
}

impl Surfaces {
    pub(super) fn new(surfaces: &[Surface]) -> Self {
        let points = || surfaces.iter().map(|surface| surface.point);
        let low = points().reduce(|low, point| low.inf(&point)).unwrap_or_default();
        let high = points().reduce(|high, point| high.sup(&point)).unwrap_or_default();
        let square = SQUARE.max((high - low).max() / MOST_SQUARES);
        let squares = |length: f64| number(libm::floor(length / square)).unwrap_or(0).saturating_add(1);
        let mut sorted = Self {
            corner: low,
            square,
            size: [squares(high.x - low.x), squares(high.y - low.y)],
            begins: Vec::new(),
            surfaces: Vec::new(),
        };
        let mut placed: Vec<_> = surfaces
            .iter()
            .map(|surface| (sorted.square_of(surface.point).unwrap_or(0), *surface))
            .collect();
        placed.sort_by_key(|(square, _)| *square);
        let count = sorted.size.iter().copied().fold(1, usize::saturating_mul);
        let begins = (0..=count).map(|square| placed.partition_point(|(of, _)| *of < square));
        sorted.begins = begins.collect();
        sorted.surfaces = placed.into_iter().map(|(_, surface)| surface).collect();
        sorted
    }

    #[cfg(test)]
    const fn len(&self) -> usize {
        self.surfaces.len()
    }

    /// The side of a square, in metres.
    pub(super) const fn side(&self) -> f64 {
        self.square
    }

    /// The row and column of a point, which may be outside.
    fn row_and_column(&self, point: Vector2<f64>) -> Vector2<f64> {
        ((point - self.corner) / self.square).map(libm::floor)
    }

    fn square_of(&self, point: Vector2<f64>) -> Option<usize> {
        let place = self.row_and_column(point);
        self.square_at(place.x, place.y)
    }

    fn square_at(&self, row: f64, column: f64) -> Option<usize> {
        let [rows, columns] = self.size;
        let row = number(row).filter(|row| *row < rows)?;
        let column = number(column).filter(|column| *column < columns)?;
        row.checked_mul(columns)?.checked_add(column)
    }

    fn in_square(&self, square: usize) -> &[Surface] {
        let begin = self.begins.get(square).copied().unwrap_or(0);
        let end = square.checked_add(1).and_then(|next| self.begins.get(next));
        let end = end.copied().unwrap_or(begin);
        self.surfaces.get(begin..end).unwrap_or_default()
    }

    /// The pieces of wall within `reach` of a point, which is at most the side of a square, with the squares of their distances.
    pub(super) fn within(&self, point: Vector2<f64>, reach: f64) -> impl Iterator<Item = (&Surface, f64)> {
        let place = self.row_and_column(point);
        let around = [-1.0, 0.0, 1.0].into_iter();
        let squares = around.flat_map(move |row| [-1.0, 0.0, 1.0].map(|column| (place.x + row, place.y + column)));
        squares
            .filter_map(|(row, column)| self.square_at(row, column))
            .flat_map(|square| self.in_square(square))
            .map(move |surface| (surface, (surface.point - point).norm_squared()))
            .filter(move |(_, distance)| *distance < reach * reach)
    }

    /// The piece of wall that is nearest to a point, if one is within `reach`, which is at most the side of a square. If the point was
    /// `seen` in some direction, pieces that were seen from their other side don't count: a wall between two rooms has two sides, a few
    /// centimetres apart.
    pub(super) fn nearest(&self, point: Vector2<f64>, reach: f64, seen: Option<Vector2<f64>>) -> Option<&Surface> {
        self.within(point, reach)
            .filter(|(surface, _)| seen.is_none_or(|direction| surface.faces(direction)))
            .min_by(|(_, one), (_, other)| one.total_cmp(other))
            .map(|(surface, _)| surface)
    }
}

/// A whole number that isn't negative, as one for a list.
fn number(of: f64) -> Option<usize> {
    let is_one = (0.0..f64::from(u32::MAX)).contains(&of);
    is_one.then(|| try_convert(of)).flatten()
}

#[cfg(test)]
mod tests {
    use super::{Surface, Surfaces};
    use crate::map::points::ScanPoints;
    use strapdown::Micros;
    use strapdown::nalgebra::Vector2;

    /// What a lidar in the middle of the robot sees.
    fn surfaces_of(points: &[Vector2<f64>]) -> Vec<Surface> {
        seen_by(Vector2::zeros(), points)
    }

    fn seen_by(lidar: Vector2<f64>, points: &[Vector2<f64>]) -> Vec<Surface> {
        super::surfaces_of(&ScanPoints::from_parts(Micros(0), lidar, points.to_vec()))
    }

    /// Two walls that meet at a right angle, a point each 5 cm.
    fn corner() -> Vec<Vector2<f64>> {
        let along = |step: u32| f64::from(step) * 0.05;
        let north = (0..40).map(|step| Vector2::new(2.0 - along(step), 0.0));
        let east = (1..40).map(|step| Vector2::new(0.0, along(step)));
        north.chain(east).collect()
    }

    #[test]
    fn a_wall_points_across_itself_and_a_corner_is_left_out() {
        let surfaces = surfaces_of(&corner());
        assert!(surfaces.len() > 70 && surfaces.len() < 79, "{}", surfaces.len());
        for surface in surfaces {
            let across = if surface.point.x > 0.1 {
                surface.normal.x
            } else {
                surface.normal.y
            };
            if surface.point.amax() > 0.25 {
                assert!(across.abs() < 1e-9, "{surface:?}");
            }
        }
    }

    #[test]
    fn single_points_are_no_wall() {
        let far_apart: Vec<_> = (0..20).map(|step| Vector2::new(f64::from(step), 0.0)).collect();
        assert_eq!(surfaces_of(&far_apart).len(), 0);
        assert_eq!(surfaces_of(&[]).len(), 0);
    }

    #[test]
    fn the_nearest_piece_is_found_as_by_looking_at_all() {
        let all = surfaces_of(&corner());
        let sorted = Surfaces::new(&all);
        assert_eq!(sorted.len(), all.len());
        for step in 0..500_u32 {
            let angle = f64::from(step);
            let point = Vector2::new(libm::sin(angle), libm::cos(1.7 * angle)) * 2.2;
            let distance = |at: Vector2<f64>| (at - point).norm();
            let nearest = all
                .iter()
                .map(|surface| distance(surface.point))
                .fold(f64::INFINITY, f64::min);
            let found = sorted.nearest(point, 0.25, None).map(|surface| distance(surface.point));
            assert_eq!(found, Some(nearest).filter(|nearest| *nearest < 0.25), "{point}");
        }
    }

    #[test]
    fn a_wall_is_only_found_from_the_side_from_which_it_was_seen() {
        // Two metres ahead of the lidar.
        let wall: Vec<_> = (0..40)
            .map(|step| Vector2::new(2.0, f64::from(step) * 0.05 - 1.0))
            .collect();
        let sorted = Surfaces::new(&surfaces_of(&wall));
        let from = |direction| sorted.nearest(Vector2::new(2.05, 0.0), 0.2, Some(direction)).is_some();
        assert!(from(Vector2::new(1.0, 0.5)) && !from(Vector2::new(-1.0, 0.5)));
        assert!(from(Vector2::new(-0.05, 1.0)), "along it, nobody can tell");
    }

    #[test]
    fn the_side_of_a_wall_is_the_one_that_the_lidar_sees_and_not_the_middle_of_the_robot() {
        // The robot is halfway through a door, in line with the wall beside it: the lidar at its front is 30 cm past the wall.
        let wall: Vec<_> = (0..40)
            .map(|step| Vector2::new(0.1, f64::from(step) * 0.05 + 0.5))
            .collect();
        let sees_south = |lidar| {
            let surfaces = seen_by(lidar, &wall);
            assert_ne!(surfaces, []);
            surfaces.iter().all(|surface| surface.normal.x < 0.0)
        };
        assert!(sees_south(Vector2::zeros()));
        assert!(!sees_south(Vector2::new(0.4, 0.0)));
    }

    #[test]
    fn nothing_is_near_if_there_is_nothing() {
        assert_eq!(Surfaces::new(&[]).nearest(Vector2::zeros(), 0.2, None), None);
    }
}
