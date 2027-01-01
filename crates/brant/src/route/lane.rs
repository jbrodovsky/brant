//! Lanes on the floor that robots keep to.

use strapdown::NavError;
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::f64::Length;
use strapdown::uom::si::length::meter;

use crate::route::error::check_positive;
use crate::route::ground::Frame;

/// Where lanes are, a way beside them counts as so many times longer.
const BESIDE: f64 = 4.0;
/// At the edge of a lane, it counts as so much longer in addition. So robots keep to its middle, and away from those on the next one.
const EDGE: f64 = 1.0;
/// A step to a cell beside is against a lane if it goes back by more than this part of itself. A lane at any angle to the cells still
/// has two directions to go on in.
const BACK: f64 = -0.4;
/// Two lanes run side by side, and don't cross, if the cosine of the angle between them is at least this: up to 15 degrees.
const SIDE_BY_SIDE: f64 = 0.966;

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
/// use brant::strapdown::nalgebra::Vector2;
/// use brant::strapdown::uom::si::{f64::Length, length::centimeter};
/// use brant::route::{Lane, Traffic};
///
/// let width = Length::new::<centimeter>(80.0);
/// let east = Lane::new(vec![Vector2::new(5.0, 0.5), Vector2::new(5.0, 15.5)], width, Traffic::OneWay)?;
/// let west = Lane::new(vec![Vector2::new(6.0, 15.5), Vector2::new(6.0, 0.5)], width, Traffic::OneWay)?;
/// # Ok::<(), brant::strapdown::NavError>(())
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
    /// A one-way lane must not cross itself, as robots wouldn't get past that place. Make a figure of eight from two lanes: where two
    /// cross, a robot may go on along either.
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

    /// The lane at a place, or `None` beside it.
    fn at(&self, place: Vector2<f64>) -> Option<Here> {
        let pieces = self.middle.iter().zip(self.middle.iter().skip(1));
        let nearest = pieces.map(|(from, to)| {
            let way = to - from;
            let part = ((place - from).dot(&way) / way.norm_squared()).clamp(0.0, 1.0);
            ((place - from - way * part).norm(), way.normalize())
        });
        let (distance, way) = nearest.min_by(|(one, _), (other, _)| one.total_cmp(other))?;
        let off = distance / self.half;
        (off <= 1.0).then_some(Here {
            way,
            off,
            traffic: self.traffic,
        })
    }
}

/// A lane at a place.
#[derive(Clone, Copy, Debug)]
struct Here {
    /// Which way it runs there, as a unit vector.
    way: Vector2<f64>,
    /// How far the place is from its middle, as a part of half its width.
    off: f64,
    traffic: Traffic,
}

impl Here {
    /// Whether this lane and another at the same place run the same way there, or against each other. Else they cross or join.
    fn is_beside(&self, other: &Self) -> bool {
        self.way.dot(&other.way).abs() >= SIDE_BY_SIDE
    }

    fn on(&self) -> On {
        let detour = EDGE.mul_add(self.off * self.off, 1.0);
        match self.traffic {
            Traffic::OneWay => On::OneWay(self.way, detour),
            Traffic::BothWays => On::Open(detour),
        }
    }
}

/// What the lanes say about a cell.
#[derive(Clone, Copy, Debug, PartialEq)]
enum On {
    /// No lane is there.
    Nothing,
    /// One may drive there in any direction: on a lane for both ways, or where lanes cross. A way there counts so many times longer.
    Open(f64),
    /// One may only drive about this way. It counts so many times longer, too.
    OneWay(Vector2<f64>, f64),
}

/// What the lanes say for each cell of a map.
#[derive(Clone, Debug, Default)]
pub(super) struct LaneMap {
    frame: Option<Frame>,
    /// Empty if there are no lanes.
    cells: Vec<On>,
}

impl LaneMap {
    pub(super) fn of(lanes: &[Lane], frame: &Frame) -> Self {
        if lanes.is_empty() {
            return Self::default();
        }
        let count = frame.height.saturating_mul(frame.width);
        // The lane that is nearest, and whether another crosses it.
        let mut lanes_at: Vec<Option<(Here, bool)>> = vec![None; count];
        for lane in lanes {
            for index in frame.box_around(&lane.middle, lane.half) {
                let (Some(at), Some(here)) = (lanes_at.get_mut(index), lane.at(frame.middle(index))) else {
                    continue;
                };
                *at = Some(at.map_or((here, false), |(other, is_crossed)| {
                    let nearer = if here.off < other.off { here } else { other };
                    (nearer, is_crossed || !here.is_beside(&other))
                }));
            }
        }
        let on = |at: Option<(Here, bool)>| match at {
            None => On::Nothing,
            // There, a robot changes from one to the other.
            Some((_, true)) => On::Open(1.0),
            // The nearer one of two that lie side by side counts.
            Some((here, false)) => here.on(),
        };
        Self {
            frame: Some(*frame),
            cells: lanes_at.into_iter().map(on).collect(),
        }
    }

    /// Whether it is for a map with these cells. Without lanes, it is for any.
    pub(super) fn is_for(&self, frame: &Frame) -> bool {
        self.frame.is_none_or(|own| own == *frame)
    }

    pub(super) const fn is_empty(&self) -> bool {
        self.cells.is_empty()
    }

    /// Whether a robot may drive this way at a place, straight on.
    pub(super) fn allows(&self, place: Vector2<f64>, way: Vector2<f64>) -> bool {
        let index = self.frame.and_then(|frame| frame.index(place));
        match index.and_then(|index| self.cells.get(index)) {
            Some(On::OneWay(lane, _)) => way.dot(lane) > BACK,
            Some(On::Nothing | On::Open(_)) | None => true,
        }
    }

    /// How many times longer a way through this cell counts.
    pub(super) fn detour(&self, index: usize) -> f64 {
        match self.cells.get(index) {
            Some(On::Nothing) => BESIDE,
            Some(On::Open(detour) | On::OneWay(_, detour)) => *detour,
            None => 1.0,
        }
    }

    /// Whether a robot may go on from this cell to the ones to the north, south, east and west.
    pub(super) fn may_go_on(&self, index: usize) -> [bool; 4] {
        let Some(On::OneWay(way, _)) = self.cells.get(index) else {
            return [true; 4];
        };
        [way.x, -way.x, way.y, -way.y].map(|along| along > BACK)
    }
}

#[cfg(test)]
mod tests {
    use super::{BESIDE, Lane, LaneMap, Traffic};
    use crate::route::ground::Frame;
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

    /// The strip on both belongs to the nearer one, and nobody drives there against it.
    #[test]
    fn two_lanes_that_overlap_side_by_side_stay_one_way() {
        let frame = Frame {
            south_west: Vector2::zeros(),
            cell: 0.05,
            height: 60,
            width: 60,
        };
        let east = lane(&[[1.0, 0.0], [1.0, 3.0]], Traffic::OneWay);
        let west = lane(&[[1.4, 3.0], [1.4, 0.0]], Traffic::OneWay);
        for lanes in [[east.clone(), west.clone()], [west, east]] {
            let map = LaneMap::of(&lanes, &frame);
            let at = |place: [f64; 2]| frame.index(place.into()).unwrap();
            assert_eq!(map.may_go_on(at([1.17, 1.5])), [true, true, true, false]);
            assert_eq!(map.may_go_on(at([1.22, 1.5])), [true, true, false, true]);
            assert!(map.detour(at([1.17, 1.5])) > 1.2);
        }
    }

    /// Only the box around a lane is looked at, also if a part of it is off the map.
    #[test]
    fn every_cell_on_a_lane_is_found() {
        let frame = Frame {
            south_west: Vector2::new(-1.0, 2.0),
            cell: 0.1,
            height: 30,
            width: 40,
        };
        for points in [
            [[-3.0, 1.0], [0.5, 4.0]],
            [[0.0, 3.0], [0.4, 3.0]],
            [[1.5, 9.0], [1.9, 5.5]],
        ] {
            let lane = lane(&points, Traffic::BothWays);
            let map = LaneMap::of(std::slice::from_ref(&lane), &frame);
            for index in 0..30 * 40 {
                assert_eq!(map.detour(index) < BESIDE, lane.at(frame.middle(index)).is_some());
            }
        }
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
