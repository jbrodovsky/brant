//! Lanes on the floor that robots keep to.

use strapdown::NavError;
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::f64::Length;
use strapdown::uom::si::length::meter;

use crate::error::check_positive;
use crate::ground::Frame;

/// Where lanes are, a way beside them counts as so many times longer.
const BESIDE: f64 = 4.0;
/// At the edge of a lane, it counts as so much longer in addition. So robots keep to its middle, and away from those on the next one.
const EDGE: f64 = 1.0;
/// A step to a cell beside is against a lane if it goes back by more than this part of itself. A lane at any angle to the cells still
/// has two directions to go on in.
const BACK: f64 = -0.4;

/// Which way robots may drive on a [`Lane`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Traffic {
    /// Only from the first point of the lane to the last.
    OneWay,
    /// Both ways.
    BothWays,
}

/// A lane: a line on the floor with a width.
///
/// # Examples
///
/// Two lanes in a corridor that runs from west to east. Robots keep to the right:
///
/// ```
/// use brant_route::strapdown::nalgebra::Vector2;
/// use brant_route::strapdown::uom::si::{f64::Length, length::centimeter};
/// use brant_route::{Lane, Traffic};
///
/// let width = Length::new::<centimeter>(80.0);
/// let east = Lane::new(vec![Vector2::new(5.0, 0.5), Vector2::new(5.0, 15.5)], width, Traffic::OneWay)?;
/// let west = Lane::new(vec![Vector2::new(6.0, 15.5), Vector2::new(6.0, 0.5)], width, Traffic::OneWay)?;
/// # Ok::<(), brant_route::strapdown::NavError>(())
/// ```
#[derive(Clone, Debug, PartialEq)]
pub struct Lane {
    middle: Vec<Vector2<f64>>,
    /// Half its width, in metres.
    half: f64,
    traffic: Traffic,
}

impl Lane {
    /// `middle` has the points of the line in its middle, north and east on the map in metres.
    ///
    /// # Errors
    ///
    /// Returns [`NavError::Invalid`] if there are fewer than two points, if two that follow each other are the same, or if the width isn't
    /// more than zero, and [`NavError::NonFinite`] if a number isn't finite.
    pub fn new(middle: Vec<Vector2<f64>>, width: Length, traffic: Traffic) -> Result<Self, NavError> {
        if !middle.iter().flatten().all(|number| number.is_finite()) {
            return Err(NavError::NonFinite {
                what: "point of a lane",
            });
        }
        let mut pieces = middle.iter().zip(middle.iter().skip(1)).peekable();
        if pieces.peek().is_none() || pieces.any(|(from, to)| from == to) {
            return Err(NavError::Invalid {
                what: "lane: fewer than two points, or the same one twice in a row",
            });
        }
        let width = width.get::<meter>();
        check_positive(width, "width of a lane")?;
        Ok(Self {
            middle,
            half: width / 2.0,
            traffic,
        })
    }

    /// The points of the line in its middle, north and east in metres.
    pub fn middle(&self) -> &[Vector2<f64>] {
        &self.middle
    }

    /// How wide it is.
    pub fn width(&self) -> Length {
        Length::new::<meter>(2.0 * self.half)
    }

    /// Which way robots may drive on it.
    pub const fn traffic(&self) -> Traffic {
        self.traffic
    }

    /// What the lane says about a place, or `None` beside it.
    fn at(&self, place: Vector2<f64>) -> Option<On> {
        let pieces = self.middle.iter().zip(self.middle.iter().skip(1));
        let nearest = pieces.map(|(from, to)| {
            let way = to - from;
            let part = ((place - from).dot(&way) / way.norm_squared()).clamp(0.0, 1.0);
            ((place - from - way * part).norm(), way.normalize())
        });
        let (distance, way) = nearest.min_by(|(one, _), (other, _)| one.total_cmp(other))?;
        let off = distance / self.half;
        let detour = EDGE.mul_add(off * off, 1.0);
        (off <= 1.0).then_some(match self.traffic {
            Traffic::OneWay => On::OneWay(way, detour),
            Traffic::BothWays => On::Open(detour),
        })
    }
}

/// What the lanes say about a cell.
#[derive(Clone, Copy, Debug, PartialEq)]
enum On {
    /// No lane is there.
    Nothing,
    /// One may drive there in any direction: on a lane for both ways, or where one-way lanes cross. A way there counts so many times
    /// longer.
    Open(f64),
    /// One may only drive about this way. It counts so many times longer, too.
    OneWay(Vector2<f64>, f64),
}

/// What the lanes say for each cell of a map.
#[derive(Clone, Debug, Default)]
pub(crate) struct LaneMap {
    /// Empty if there are no lanes.
    cells: Vec<On>,
}

impl LaneMap {
    pub(crate) fn of(lanes: &[Lane], frame: &Frame) -> Self {
        let count = if lanes.is_empty() {
            0
        } else {
            frame.height.saturating_mul(frame.width)
        };
        let on = |index: usize| {
            let place = frame.middle(index);
            let mut on = lanes.iter().filter_map(|lane| lane.at(place));
            match (on.next(), on.next()) {
                (None, _) => On::Nothing,
                (Some(only), None) => only,
                // Where lanes cross or join, a robot changes from one to the other.
                (Some(_), Some(_)) => On::Open(1.0),
            }
        };
        Self {
            cells: (0..count).map(on).collect(),
        }
    }

    /// How many times longer a way through this cell counts.
    pub(crate) fn detour(&self, index: usize) -> f64 {
        match self.cells.get(index) {
            Some(On::Nothing) => BESIDE,
            Some(On::Open(detour) | On::OneWay(_, detour)) => *detour,
            None => 1.0,
        }
    }

    /// Whether a robot may go on from this cell to the ones to the north, south, east and west.
    pub(crate) fn may_go_on(&self, index: usize) -> [bool; 4] {
        let Some(On::OneWay(way, _)) = self.cells.get(index) else {
            return [true; 4];
        };
        [way.x, -way.x, way.y, -way.y].map(|along| along > BACK)
    }
}

#[cfg(test)]
mod tests {
    use super::{BESIDE, Lane, LaneMap, Traffic};
    use crate::ground::Frame;
    use strapdown::nalgebra::Vector2;
    use strapdown::uom::si::f64::Length;
    use strapdown::uom::si::length::meter;

    fn lane(points: &[[f64; 2]], traffic: Traffic) -> Lane {
        let points = points.iter().copied().map(Vector2::from).collect();
        Lane::new(points, Length::new::<meter>(0.6), traffic).unwrap()
    }

    #[test]
    fn a_lane_that_makes_no_sense_is_refused() {
        let width = Length::new::<meter>(1.0);
        let (one, other) = (Vector2::zeros(), Vector2::new(1.0, 0.0));
        for points in [vec![], vec![one], vec![one, one], vec![one, other * f64::NAN]] {
            assert!(Lane::new(points, width, Traffic::OneWay).is_err());
        }
        for width in [0.0, -1.0, f64::NAN] {
            assert!(Lane::new(vec![one, other], Length::new::<meter>(width), Traffic::OneWay).is_err());
        }
    }

    #[test]
    fn a_crossing_is_open_and_the_rest_goes_one_way() {
        let frame = Frame {
            south_west: Vector2::zeros(),
            cell: 0.1,
            height: 50,
            width: 50,
        };
        let north = lane(&[[0.0, 2.0], [5.0, 2.0]], Traffic::OneWay);
        let west = lane(&[[3.0, 5.0], [3.0, 0.0]], Traffic::OneWay);
        let map = LaneMap::of(&[north, west], &frame);
        let at = |place: [f64; 2]| frame.index(place.into()).unwrap();
        assert_eq!(map.may_go_on(at([1.0, 2.0])), [true, false, true, true]);
        assert_eq!(map.may_go_on(at([3.0, 4.0])), [true, true, false, true]);
        assert_eq!(map.may_go_on(at([3.0, 2.0])), [true; 4]);
        assert_eq!(map.may_go_on(at([1.0, 4.0])), [true; 4]);
        assert_eq!(map.detour(at([1.0, 4.0])), BESIDE);
        let (middle, edge) = (map.detour(at([1.0, 2.0])), map.detour(at([1.0, 2.2])));
        assert!(middle < 1.1 && edge > 1.5 && edge < BESIDE, "{middle} {edge}");
    }

    /// Whatever its angle, a robot can go on along the lane, and never back.
    #[test]
    fn every_lane_leads_on_and_never_back() {
        for degree in 0..360 {
            let (east, north) = f64::from(degree).to_radians().sin_cos();
            let lane = lane(&[[0.0, 0.0], [north, east]], Traffic::OneWay);
            let frame = Frame {
                south_west: Vector2::repeat(-0.05),
                cell: 0.1,
                height: 1,
                width: 1,
            };
            let may = LaneMap::of(&[lane], &frame).may_go_on(0);
            let steps = [[1.0, 0.0], [-1.0, 0.0], [0.0, 1.0], [0.0, -1.0]].map(Vector2::from);
            let way = Vector2::new(north, east);
            let open: Vec<_> = steps
                .iter()
                .zip(may)
                .filter(|(_, may)| *may)
                .map(|(step, _)| *step)
                .collect();
            assert!(open.iter().all(|step| step.dot(&way) > -0.5), "{degree}");
            // Some two of them span the way of the lane.
            let spans = |one: &Vector2<f64>, other: &Vector2<f64>| {
                (one * one.dot(&way).max(0.0) + other * other.dot(&way).max(0.0) - way).norm() < 1e-9
            };
            assert!(
                open.iter()
                    .any(|one| open.iter().any(|other| one != other && spans(one, other))),
                "{degree}"
            );
        }
    }
}
