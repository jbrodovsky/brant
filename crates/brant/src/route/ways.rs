//! The fastest way to a goal from everywhere at once.

use std::cmp::Reverse;
use std::collections::BinaryHeap;
use std::sync::Arc;

use strapdown::nalgebra::Vector2;

use crate::route::driver::Limits;
use crate::route::ground::{Frame, Ground};
use crate::route::lane::LaneMap;

/// How many times longer the narrowest place counts, in addition.
const NARROW: f64 = 4.0;
/// How many cells apart the places of a way are.
const CELLS_APART: usize = 4;

/// How long it takes from every place on the ground to one goal, on the fastest way.
///
/// The ways aren't tied to the directions of the grid. This is the fast marching method (Sethian, 1996): the time spreads from
/// the goal like a wave that is slow where there is little room.
///
/// It takes a fixed time for a map: that of looking at each cell once. So it says just as fast that there is no way.
#[derive(Clone, Debug)]
pub(super) struct Ways {
    frame: Frame,
    goal: Vector2<f64>,
    /// In seconds, as the wave counts them. Infinite where no way leads to the goal.
    times: Vec<f64>,
    /// How many seconds the same ways truly take. A way beside a lane counts as longer than it is. Empty without lanes.
    seconds: Vec<f64>,
    /// In seconds for each metre. Infinite where the robot doesn't fit.
    slowness: Vec<f64>,
    /// The most of those that aren't infinite.
    slowest: f64,
    lanes: Arc<LaneMap>,
}

/// How long the robot takes for each metre with this much room to each side, or `None` if that is less than `least`. Little room
/// counts as slow.
fn seconds_per_metre(room: f64, least: f64, fastest: f64, limits: &Limits) -> Option<f64> {
    if room < least {
        return None;
    }
    let missing = (1.0 - room / limits.margin).max(0.0);
    Some((1.0 + NARROW * missing * missing) / limits.speed.min(fastest))
}

impl Ways {
    /// Looks for the ways to a goal, north and east in metres, or gives `None` if the robot doesn't fit there.
    pub(super) fn to(goal: Vector2<f64>, ground: &Ground, limits: &Limits) -> Option<Self> {
        Self::on_lanes(goal, ground, limits, &Arc::default())
    }

    /// The same where there are lanes.
    pub(super) fn on_lanes(goal: Vector2<f64>, ground: &Ground, limits: &Limits, lanes: &Arc<LaneMap>) -> Option<Self> {
        let clearance = ground.clearance();
        // The room on the map may be too small by about a cell, as a wall hardly ever ends where a cell does. So here the robot may
        // seem to have that much less than it wants, or it would find no way through a door that it fits through. The driver goes by
        // what the lidar sees, and always keeps all of it.
        let least = (limits.room - ground.frame().cell).max(0.0);
        let slowness: Vec<_> = clearance
            .iter()
            .enumerate()
            .map(|(index, clearance)| {
                let fastest = ground.rules().fastest(index);
                let slowness = seconds_per_metre(clearance - limits.radius, least, fastest, limits);
                slowness.map_or(f64::INFINITY, |slowness| slowness * lanes.detour(index))
            })
            .collect();
        let mut ways = Self {
            times: vec![f64::INFINITY; slowness.len()],
            seconds: vec![f64::INFINITY; if lanes.is_empty() { 0 } else { slowness.len() }],
            frame: *ground.frame(),
            goal,
            slowest: slowness
                .iter()
                .copied()
                .filter(|slowness| slowness.is_finite())
                .fold(0.0, f64::max),
            slowness,
            lanes: Arc::clone(lanes),
        };
        let at = ways.frame.index(goal).filter(|index| ways.fits(*index))?;
        ways.spread(at);
        Some(ways)
    }

    /// The goal, north and east in metres.
    pub(super) const fn goal(&self) -> Vector2<f64> {
        self.goal
    }

    pub(super) fn time_at(&self, index: usize) -> f64 {
        self.times.get(index).copied().unwrap_or(f64::INFINITY)
    }

    /// Whether a way leads from this cell to the goal.
    pub(super) fn gets_to(&self, index: usize) -> bool {
        self.time_at(index).is_finite()
    }

    fn slowness_at(&self, index: usize) -> f64 {
        self.slowness.get(index).copied().unwrap_or(f64::INFINITY)
    }

    fn fits(&self, index: usize) -> bool {
        self.slowness_at(index).is_finite()
    }

    pub(super) const fn frame(&self) -> &Frame {
        &self.frame
    }

    /// How many seconds a metre takes at a place, or `None` if the robot doesn't fit there. Little room counts as slow.
    pub(super) fn slowness_from(&self, place: Vector2<f64>) -> Option<f64> {
        let slowness = self.slowness_at(self.frame.index(place)?);
        slowness.is_finite().then_some(slowness)
    }

    /// The most seconds that a metre takes anywhere.
    pub(super) const fn slowest(&self) -> f64 {
        self.slowest
    }

    /// Whether the robot has room at a place, by its cell.
    pub(super) fn fits_at(&self, place: Vector2<f64>) -> bool {
        self.frame.index(place).is_some_and(|index| self.fits(index))
    }

    fn spread(&mut self, goal: usize) {
        let frame = self.frame;
        let mut is_settled = vec![false; self.times.len()];
        // The bits of positive numbers have the order of the numbers.
        let mut order = BinaryHeap::from([Reverse((0_u64, goal))]);
        if let Some(time) = self.times.get_mut(goal) {
            *time = 0.0;
        }
        while let Some(Reverse((_, index))) = order.pop() {
            let Some(settled @ false) = is_settled.get_mut(index) else {
                continue;
            };
            *settled = true;
            self.settle_seconds(index);
            for beside in frame.beside(index).into_iter().flatten() {
                if is_settled.get(beside).copied().unwrap_or(true) || !self.fits(beside) {
                    continue;
                }
                let time = self.arrival(beside);
                if let Some(old) = self.times.get_mut(beside)
                    && time < *old
                {
                    *old = time;
                    order.push(Reverse((time.to_bits(), beside)));
                }
            }
        }
    }

    /// Finds out how long the way from a cell truly takes, once that is known of all cells which it leads through.
    fn settle_seconds(&mut self, index: usize) {
        if self.seconds.is_empty() {
            return;
        }
        let here = self.time_at(index);
        let [north, south, east, west] = self.frame.beside(index);
        let [upwards, sideways] = self.earlier(index);
        let ends = [(upwards, north, south), (sideways, east, west)];
        // Each side counts as much as the way goes there.
        let sides = ends.map(|((time, side), up, down)| {
            let from = if side > 0.0 { up } else { down };
            let seconds = from.and_then(|from| self.seconds.get(from)).copied();
            let share = if time < here { here - time } else { 0.0 };
            seconds
                .filter(|_| share > 0.0)
                .map_or((0.0, 0.0), |seconds| (share, seconds))
        });
        let [(one, one_seconds), (other, other_seconds)] = sides;
        let step = self.slowness_at(index) * self.frame.cell / self.lanes.detour(index);
        let seconds = if one + other > 0.0 {
            (one * one_seconds + other * other_seconds + step * one.hypot(other)) / (one + other)
        } else {
            0.0
        };
        if let Some(settled) = self.seconds.get_mut(index) {
            *settled = seconds;
        }
    }

    /// The earlier of the times of the two cells on either side, to the north and south, and to the east and west. A cell to which
    /// a lane doesn't lead counts as never.
    fn earlier(&self, index: usize) -> [(f64, f64); 2] {
        let times = self
            .frame
            .beside(index)
            .map(|beside| beside.map_or(f64::INFINITY, |beside| self.time_at(beside)));
        let [north, south, east, west] = times;
        let [to_north, to_south, to_east, to_west] = self.lanes.may_go_on(index);
        let only = |may: bool, time: f64| if may { time } else { f64::INFINITY };
        let [north, south, east, west] = [
            only(to_north, north),
            only(to_south, south),
            only(to_east, east),
            only(to_west, west),
        ];
        // With the direction in which it lies.
        let pick = |up: f64, down: f64| if up < down { (up, 1.0) } else { (down, -1.0) };
        [pick(north, south), pick(east, west)]
    }

    /// When a wave from the cells beside gets here.
    fn arrival(&self, index: usize) -> f64 {
        let [(one, _), (other, _)] = self.earlier(index);
        let step = self.slowness_at(index) * self.frame.cell;
        let (early, late) = (one.min(other), one.max(other));
        let apart = late - early;
        if !late.is_finite() || apart >= step {
            return early + step;
        }
        (early + late + libm::sqrt(2.0 * step * step - apart * apart)) / 2.0
    }

    /// Which way leads to the goal the fastest, as a unit vector, or `None` at the goal and where no way leads there.
    pub(super) fn direction_at(&self, place: Vector2<f64>) -> Option<Vector2<f64>> {
        let index = self.frame.index(place)?;
        let here = self.time_at(index);
        if !here.is_finite() {
            return None;
        }
        let [north, east] = self
            .earlier(index)
            .map(|(time, side)| if time < here { (here - time) * side } else { 0.0 });
        Vector2::new(north, east).try_normalize(f64::MIN_POSITIVE)
    }

    /// The fastest way from a place to the goal, as places a few cells apart. Empty if no way leads there.
    ///
    /// It ends after as many steps as there are cells, whatever the map is like.
    pub(super) fn way_from(&self, place: Vector2<f64>) -> Vec<Vector2<f64>> {
        let (cell, mut at) = (self.frame.cell, place);
        let end = self.frame.index(self.goal);
        let mut way = Vec::new();
        for step in 0..self.times.len() {
            if self.frame.index(at) == end || (self.goal - at).norm() <= cell {
                break;
            }
            let Some(direction) = self.direction_at(at) else {
                return Vec::new();
            };
            if step % CELLS_APART == 0 {
                way.push(at);
            }
            at = self.beyond(at, at + direction * cell);
        }
        if way.is_empty() && !self.fits_at(place) {
            return way;
        }
        way.push(self.goal);
        way
    }

    /// The `next` place after `at`, or if the robot doesn't get to the goal from there, as beside the corner of a wall, the middle of the
    /// cell beside that is the nearest to the goal.
    fn beyond(&self, at: Vector2<f64>, next: Vector2<f64>) -> Vector2<f64> {
        if self.frame.index(next).is_some_and(|index| self.gets_to(index)) {
            return next;
        }
        let here = self.frame.index(at);
        let beside = here.into_iter().flat_map(|index| self.frame.beside(index)).flatten();
        let nearest = beside.min_by(|one, other| self.time_at(*one).total_cmp(&self.time_at(*other)));
        nearest.map_or(next, |index| self.frame.middle(index))
    }

    /// How many seconds it takes from a place to the goal, or `None` if no way leads there. Little room counts as more time, but
    /// lanes don't.
    pub(super) fn seconds_from(&self, place: Vector2<f64>) -> Option<f64> {
        let index = self.frame.index(place)?;
        let seconds = self.seconds.get(index).copied();
        let seconds = seconds.unwrap_or_else(|| self.time_at(index));
        self.within_cell(
            place,
            index,
            seconds,
            self.slowness_at(index) / self.lanes.detour(index),
        )
    }

    /// The same, but where there are lanes, a way beside them counts as longer. The least of it leads along the lanes.
    ///
    /// It is in seconds as they count where the robot is, at `robot`. So where it is far from every lane, all is as without any.
    pub(super) fn cost_from(&self, place: Vector2<f64>, robot: Vector2<f64>) -> Option<f64> {
        let index = self.frame.index(place)?;
        let cost = self.within_cell(place, index, self.time_at(index), self.slowness_at(index))?;
        let here = self.frame.index(robot).map_or(1.0, |index| self.lanes.detour(index));
        Some(cost / here)
    }

    /// The time at a place in a cell, if it is `time` in its middle.
    fn within_cell(&self, place: Vector2<f64>, index: usize, time: f64, slowness: f64) -> Option<f64> {
        let frame = &self.frame;
        let off = place - frame.middle(index);
        let nearer = self.direction_at(place).map_or(0.0, |way| way.dot(&off));
        time.is_finite().then_some(time - nearer * slowness)
    }
}

#[cfg(test)]
mod tests {
    use super::Ways;
    use crate::route::driver::Limits;
    use crate::route::ground::{Frame, Ground};
    use crate::route::lane::{Lane, LaneMap, Traffic};
    use crate::route::shape::Outline;
    use std::sync::Arc;
    use strapdown::nalgebra::Vector2;
    use strapdown::uom::si::f64::Length;
    use strapdown::uom::si::length::meter;

    /// 0.5 m/s, and it wants hardly any room.
    const LIMITS: Limits = Limits {
        outline: Outline::Round(0.1),
        radius: 0.1,
        speed: 0.5,
        turn: 1.0,
        faster: 0.5,
        slower: 1.0,
        turning: 3.0,
        margin: 0.001,
        room: 0.05,
        nearness: 0.05,
        alignment: 0.05,
        interval: 0.1,
        speeds: 7,
        turns: 21,
        ahead: 1.5,
    };

    /// A room of 5 by 8 m. A wall runs through it 4 m from the west, from the south up to `gap` metres before the north.
    fn room(gap: f64) -> Ground {
        let frame = Frame {
            south_west: Vector2::zeros(),
            cell: 0.05,
            height: 100,
            width: 160,
        };
        let is_wall = |place: Vector2<f64>| (4.0..4.05).contains(&place.y) && place.x < 5.0 - gap;
        let is_taken = (0..100 * 160).map(|index| is_wall(frame.middle(index)));
        Ground::of(frame, is_taken.collect())
    }

    #[test]
    fn open_ground_is_crossed_in_a_straight_line() {
        let goal = Vector2::new(1.0, 7.0);
        let ways = Ways::to(goal, &room(5.0), &LIMITS).unwrap();
        // At an angle that no grid has.
        for start in [[4.0, 5.0], [1.0, 1.0], [4.5, 1.3]].map(Vector2::from) {
            let straight = (goal - start).norm() / LIMITS.speed;
            let seconds = ways.seconds_from(start).unwrap();
            assert!(
                (seconds / straight - 1.0).abs() < 0.02,
                "{seconds} s and not {straight} s"
            );
            let off = ways.direction_at(start).unwrap().angle(&(goal - start));
            assert!(off < 0.05, "{off}");
        }
    }

    #[test]
    fn a_wall_is_gone_around_if_the_gap_is_wide_enough() {
        let (start, goal) = (Vector2::new(2.0, 2.0), Vector2::new(2.0, 6.0));
        let ways = Ways::to(goal, &room(1.0), &LIMITS).unwrap();
        // By the end of the wall, 4 m north, with 10 cm between. The wall is a cell thick, and the way there a little wider.
        let around = 2.0 * (Vector2::new(4.1, 4.0) - start).norm() / LIMITS.speed;
        let seconds = ways.seconds_from(start).unwrap();
        assert!((seconds / around - 1.0).abs() < 0.05, "{seconds} s and not {around} s");
        // The robot has 20 cm.
        let narrow = Ways::to(goal, &room(0.15), &LIMITS).unwrap();
        assert_eq!(narrow.seconds_from(start), None);
        assert_eq!(narrow.direction_at(start), None);
    }

    #[test]
    fn a_gap_is_too_narrow_if_the_driver_would_not_go_through() {
        let (start, goal) = (Vector2::new(2.0, 2.0), Vector2::new(2.0, 6.0));
        // The gap is 40 cm wide, and the robot 20 cm. So it has 10 cm to each side.
        for (room, fits) in [(0.05, true), (0.2, false)] {
            let ways = Ways::to(goal, &super::tests::room(0.4), &Limits { room, ..LIMITS }).unwrap();
            assert_eq!(ways.seconds_from(start).is_some(), fits, "{room}");
        }
    }

    #[test]
    fn a_goal_in_a_wall_or_off_the_map_has_no_ways() {
        for goal in [[2.0, 4.02], [2.0, 4.1], [2.0, 9.0]] {
            assert!(Ways::to(goal.into(), &room(1.0), &LIMITS).is_none(), "{goal:?}");
        }
    }

    /// Along the wall is a lane to the north, and nothing leads back but a way around it.
    #[test]
    fn a_way_follows_a_lane_and_never_goes_against_it() {
        let ground = room(5.0);
        let points = vec![Vector2::new(0.0, 4.0), Vector2::new(5.0, 4.0)];
        // It covers the whole room.
        let wide = Lane::new(points.clone(), Length::new::<meter>(20.0), Traffic::OneWay).unwrap();
        let lanes = Arc::new(LaneMap::of(&[wide], ground.frame()));
        let (south, north) = (Vector2::new(1.0, 4.0), Vector2::new(4.0, 4.0));
        let ways = Ways::on_lanes(north, &ground, &LIMITS, &lanes).unwrap();
        assert!((ways.seconds_from(south).unwrap() - 6.0).abs() < 0.3);
        let back = Ways::on_lanes(south, &ground, &LIMITS, &lanes).unwrap();
        assert_eq!(back.seconds_from(north), None);
        // Beside a narrow one, the robot can go back, but that counts four times.
        let narrow = Lane::new(points, Length::new::<meter>(1.0), Traffic::OneWay).unwrap();
        let lanes = Arc::new(LaneMap::of(&[narrow], ground.frame()));
        let back = Ways::on_lanes(south, &ground, &LIMITS, &lanes).unwrap();
        let cost = back.cost_from(north, south).unwrap();
        assert!((18.0..30.0).contains(&cost), "{cost}");
        // It truly takes 3 m along the lane, and to its side and back.
        let seconds = back.seconds_from(north).unwrap();
        assert!((7.0..9.5).contains(&seconds), "{seconds}");
        let first = back.direction_at(north).unwrap();
        assert!(first.x.abs() < 0.1, "{first}");
    }

    /// Beside the lane, a second is a second, and the driver sees the same as without one.
    #[test]
    fn a_lane_elsewhere_changes_no_times() {
        let ground = room(5.0);
        let lane = Lane::new(
            vec![Vector2::new(0.0, 7.0), Vector2::new(5.0, 7.0)],
            Length::new::<meter>(0.6),
            Traffic::BothWays,
        );
        let lanes = Arc::new(LaneMap::of(&[lane.unwrap()], ground.frame()));
        let goal = Vector2::new(1.0, 1.0);
        let free = Ways::to(goal, &ground, &LIMITS).unwrap();
        let ways = Ways::on_lanes(goal, &ground, &LIMITS, &lanes).unwrap();
        for place in [[4.0, 2.0], [1.3, 3.0], [2.0, 1.0]].map(Vector2::from) {
            let seconds = free.seconds_from(place).unwrap();
            assert_eq!(free.cost_from(place, goal), Some(seconds));
            assert!((ways.seconds_from(place).unwrap() - seconds).abs() < 1e-9);
            assert!((ways.cost_from(place, goal).unwrap() - seconds).abs() < 1e-9);
        }
    }
}
