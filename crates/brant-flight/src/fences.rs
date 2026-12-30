//! All the fences of a vehicle.

use strapdown::uom::si::f64::Length;
use strapdown::uom::si::length;
use strapdown::{Ecef, Geodetic, Position, TangentPlane, Vec3};

use crate::navigation_frame::FURTHEST_START;
use crate::{Geofence, GeofenceError, HeightLimits, Mission, MissionItem, NavigationFrame, Obstacle, Place};

/// How many [`Fences`] a vehicle can have.
pub const MOST_FENCES: usize = 8;

/// All areas that a vehicle has to stay inside of, or outside of, and [how low and how high](Self::with_height_limits) it may
/// fly. With none of them, it may fly anywhere.
///
/// **They are fixed to the Earth, or in a [local frame](NavigationFrame::Local).** With [`new`](Self::new), their corners are in
/// metres from an origin, on the plane that touches the Earth there. With [`local`](Self::local), they are in metres from the
/// origin of the frame, as on a map of a room, and no place on the Earth is needed.
///
/// They stay where they are if the vehicle is armed for another flight somewhere else, unlike the places of a [`Mission`],
/// which are measured from where it is armed. So the vehicle sees its fences as exactly as it knows where it started.
///
/// **More than 100 km from their origin, they forbid every place.** A vehicle with fences doesn't arm there: a fence that
/// far away can't be meant, and one that must not be entered would keep nobody out.
///
/// Give them to a [`Commander`](crate::Commander) with [`set_fences`](crate::Commander::set_fences). It has to navigate in the same
/// frame, or its vehicle [can't be armed](Obstacle::FencesInOtherFrame).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Fences {
    fences: [Option<Geofence>; MOST_FENCES],
    heights: HeightLimits,
    /// Where they are measured from. `None` is where the vehicle is armed, for heights without fences.
    plane: Option<TangentPlane>,
}

impl Fences {
    /// These `fences`, whose corners are measured from `origin`.
    ///
    /// # Errors
    ///
    /// Returns [`GeofenceError::TooManyFences`] if there are more than [`MOST_FENCES`].
    pub fn new(origin: Geodetic, fences: &[Geofence]) -> Result<Self, GeofenceError> {
        Self::on(TangentPlane::new(origin), fences)
    }

    /// These `fences`, whose corners are measured from the origin of a [local frame](NavigationFrame::Local), and not from
    /// where the vehicle starts in it.
    ///
    /// # Errors
    ///
    /// That of [`new`](Self::new).
    pub fn local(fences: &[Geofence]) -> Result<Self, GeofenceError> {
        Self::on(TangentPlane::local(), fences)
    }

    fn on(plane: TangentPlane, fences: &[Geofence]) -> Result<Self, GeofenceError> {
        let mut places = [None; MOST_FENCES];
        let used = places.get_mut(..fences.len()).ok_or(GeofenceError::TooManyFences)?;
        for (place, fence) in used.iter_mut().zip(fences) {
            *place = Some(*fence);
        }
        Ok(Self {
            fences: places,
            heights: HeightLimits::default(),
            plane: Some(plane),
        })
    }

    /// The same fences for a vehicle that also has to stay between these `heights`, in the place of those before.
    ///
    /// They are measured from the origin of the fences, as their corners are: that of [`new`](Self::new) has a height, and that of
    /// a [local frame](Self::local) is its zero. [`Fences::default`] has no origin, so its heights are measured from where the
    /// vehicle is armed.
    #[must_use]
    pub const fn with_height_limits(mut self, heights: HeightLimits) -> Self {
        self.heights = heights;
        self
    }

    /// The same without heights, for a vehicle that has none of its own.
    pub(crate) fn without_height_limits(self) -> Self {
        self.with_height_limits(HeightLimits::default())
    }

    fn are_none(&self) -> bool {
        self.fences.iter().all(Option::is_none) && self.heights == HeightLimits::default()
    }

    /// Whether they are for a vehicle that navigates in `frame`. No fences are for any.
    pub(crate) fn fit(&self, frame: NavigationFrame) -> bool {
        self.are_none() || self.plane.is_none_or(|plane| NavigationFrame::of(&plane) == frame)
    }

    /// Checks that a vehicle that is armed at their origin could fly `mission`. A [`Commander`](crate::Commander) does the same
    /// for the place where its vehicle stands, and also checks its [`return_height`](crate::CommanderConfig::return_height).
    ///
    /// # Errors
    ///
    /// Returns the first item that leads across a fence, as an [`Obstacle::CrossesFence`], or to a height that isn't between
    /// the limits, as an [`Obstacle::BelowFloor`] or an [`Obstacle::AboveCeiling`].
    pub fn check(&self, mission: &Mission) -> Result<(), Obstacle> {
        let start = self.plane.unwrap_or_else(TangentPlane::local).to_ecef(&Vec3::zeros());
        self.seen_from(&start).check(mission, None)
    }

    /// Where they are for a vehicle that is armed at `start`, in their own frame.
    pub(crate) fn seen_from(&self, start: &Vec3<Ecef, Position>) -> FencesFromStart {
        let Some(from_origin) = self.plane else {
            return FencesFromStart {
                heights: self.heights,
                ..FencesFromStart::default()
            };
        };
        let heights = self.heights.raised_by(height_above(start, &from_origin));
        let is_near = from_origin.to_local(start).norm() <= Length::new::<length::meter>(FURTHEST_START);
        // A place without a latitude isn't near either, and one that isn't a number is no place.
        let plane = NavigationFrame::of(&from_origin).plane_at(start);
        let Some(from_start) = plane.ok().filter(|_| is_near) else {
            return FencesFromStart {
                fences: self.fences,
                heights: self.heights.raised_by(Length::new::<length::meter>(f64::NAN)),
                are_too_far: true,
            };
        };
        let moved = |corner: Place| {
            let [north, east] = [corner.north, corner.east].map(|side| side.get::<length::meter>());
            let corner = Vec3::north_east_down::<length::meter>(north, east, 0.0);
            let corner = from_start
                .to_local(&from_origin.to_ecef(&corner))
                .get::<length::meter>();
            Place {
                north: Length::new::<length::meter>(corner.x),
                east: Length::new::<length::meter>(corner.y),
            }
        };
        FencesFromStart {
            fences: self.fences.map(|fence| fence.map(|fence| fence.with_corners(moved))),
            heights,
            are_too_far: false,
        }
    }
}

/// How much higher the origin of `plane` is than `start`. Not a number if one of them has no height.
fn height_above(start: &Vec3<Ecef, Position>, plane: &TangentPlane) -> Length {
    let frame = NavigationFrame::of(plane);
    let [origin, start] = [plane.to_ecef(&Vec3::zeros()), *start].map(|place| {
        frame
            .height_of(&place)
            .unwrap_or_else(|_| Length::new::<length::meter>(f64::NAN))
    });
    origin - start
}

/// What forbids a vehicle to be where it is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Breach {
    /// The fence with this number.
    Fence(usize),
    Floor,
    Ceiling,
}

/// [`Fences`] in metres from where the vehicle is armed, as the places of its mission are.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub(crate) struct FencesFromStart {
    fences: [Option<Geofence>; MOST_FENCES],
    /// Above the start.
    heights: HeightLimits,
    /// The fences then forbid every place, and the limits every height.
    are_too_far: bool,
}

impl FencesFromStart {
    /// The number of the first fence that forbids `place`. The first of all is number 1.
    pub(crate) fn forbidding(&self, place: Place) -> Option<usize> {
        self.numbered()
            .find_map(|(number, fence)| (self.are_too_far || !fence.allows(place)).then_some(number))
    }

    /// What forbids a vehicle to be at `place`, so high above the start. If several things do, it is the first fence, then the
    /// ceiling and then the floor.
    pub(crate) fn breached_at(&self, place: Place, height: Length) -> Option<Breach> {
        let by_height = if self.heights.is_too_high(height) {
            Some(Breach::Ceiling)
        } else {
            self.heights.is_too_low(height).then_some(Breach::Floor)
        };
        self.forbidding(place).map(Breach::Fence).or(by_height)
    }

    /// Checks that no part of `mission` is forbidden. A return follows the same lines backwards, no lower than `return_height`
    /// above the start, if that is known.
    ///
    /// A circle of a loiter isn't checked, because not every vehicle circles. A line may come as close to a fence as it
    /// likes.
    ///
    /// # Errors
    ///
    /// Returns the first item that leads across a fence or to a forbidden height, or that the vehicle would return too high.
    pub(crate) fn check(&self, mission: &Mission, return_height: Option<Length>) -> Result<(), Obstacle> {
        let start = Place {
            north: Length::default(),
            east: Length::default(),
        };
        if let Some(fence) = self.forbidding(start) {
            return Err(Obstacle::CrossesFence { item: 1, fence });
        }
        let mut from = start;
        for (item, content) in (1..).zip(mission.items()) {
            let (to, height) = match *content {
                MissionItem::TakeOff { height } => (start, height),
                MissionItem::Waypoint { north, east, height } => (Place { north, east }, height),
                MissionItem::Loiter { .. } | MissionItem::Return | MissionItem::Land => continue,
            };
            if let Some(fence) = self.crossed_by(from, to) {
                return Err(Obstacle::CrossesFence { item, fence });
            }
            self.check_height(item, height)?;
            from = to;
        }
        self.check_return(return_height)
    }

    /// The height changes evenly between two items, so it is allowed on the way if it is at both.
    fn check_height(&self, item: usize, height: Length) -> Result<(), Obstacle> {
        if self.heights.is_too_high(height) {
            Err(Obstacle::AboveCeiling { item })
        } else if self.heights.is_too_low(height) {
            Err(Obstacle::BelowFloor { item })
        } else {
            Ok(())
        }
    }

    /// Whatever the mission says, something can go wrong, and then the vehicle returns, or climbs that high after a descent.
    fn check_return(&self, return_height: Option<Length>) -> Result<(), Obstacle> {
        if return_height.is_some_and(|height| self.heights.is_too_high(height)) {
            Err(Obstacle::ReturnsAboveCeiling)
        } else {
            Ok(())
        }
    }

    /// The number of the first fence whose border is on the way between two places.
    fn crossed_by(&self, from: Place, to: Place) -> Option<usize> {
        self.numbered().find_map(|(number, fence)| {
            let is_crossed = fence.distance_from_border(from, to) <= Length::default();
            is_crossed.then_some(number)
        })
    }

    fn numbered(&self) -> impl Iterator<Item = (usize, &Geofence)> {
        (1..).zip(self.fences.iter().flatten())
    }
}

#[cfg(test)]
mod tests {
    use super::{Breach, Fences, FencesFromStart, MOST_FENCES};
    use crate::testing::{demo_mission, meters};
    use crate::{Geofence, GeofenceError, HeightLimits, Mission, MissionItem, NavigationFrame, Obstacle, Place};
    use std::vec;
    use strapdown::uom::si::angle;
    use strapdown::uom::si::f64::Angle;
    use strapdown::{Geodetic, LatitudeLongitude, TangentPlane, Vec3};

    fn place(north: f64, east: f64) -> Place {
        Place {
            north: meters(north),
            east: meters(east),
        }
    }

    fn on_earth(latitude: f64, longitude: f64) -> Geodetic {
        let below = LatitudeLongitude {
            latitude: Angle::new::<angle::degree>(latitude),
            longitude: Angle::new::<angle::degree>(longitude),
        };
        Geodetic::new(below, meters(200.0)).unwrap()
    }

    /// The place so many metres from `origin`.
    fn beside(origin: Geodetic, north: f64, east: f64) -> Geodetic {
        let place = Vec3::from_si([north, east, 0.0].into());
        Geodetic::from_ecef(&TangentPlane::new(origin).to_ecef(&place)).unwrap()
    }

    /// These fences for a vehicle that is armed at their origin.
    fn from_origin(fences: &[Geofence]) -> FencesFromStart {
        let origin = on_earth(45.0, 10.0);
        Fences::new(origin, fences).unwrap().seen_from(&origin.to_ecef())
    }

    /// The corners of a square with sides of 100 m.
    fn square(north: f64, east: f64) -> [Place; 4] {
        [[-50.0, -50.0], [50.0, -50.0], [50.0, 50.0], [-50.0, 50.0]].map(|[n, e]| place(north + n, east + e))
    }

    #[test]
    fn a_place_must_be_allowed_by_all_of_them() {
        let near = Geofence::keep_out(&square(200.0, 0.0)).unwrap();
        let far = Geofence::keep_out(&square(900.0, 0.0)).unwrap();
        let fences = from_origin(&[near, far]);
        assert_eq!(fences.forbidding(place(0.0, 0.0)), None);
        assert_eq!(fences.forbidding(place(210.0, 10.0)), Some(1));
        assert_eq!(fences.forbidding(place(900.0, 0.0)), Some(2));
        assert_eq!(FencesFromStart::default().forbidding(place(900.0, 0.0)), None);
    }

    /// The demo mission goes to a waypoint 800 m to the north and 300 m to the east, which is its item 2.
    #[test]
    fn a_mission_may_not_lead_across_a_fence() {
        let mission = Mission::new(&demo_mission()).unwrap();
        let check = |fence: Geofence| from_origin(&[fence]).check(&mission, None);
        let crossed = |item| Err(Obstacle::CrossesFence { item, fence: 1 });
        assert_eq!(check(Geofence::keep_out(&square(400.0, 0.0)).unwrap()), Ok(()));
        // In the middle of the line, at its end and at the start.
        assert_eq!(check(Geofence::keep_out(&square(400.0, 150.0)).unwrap()), crossed(2));
        assert_eq!(check(Geofence::keep_in(&square(0.0, 0.0)).unwrap()), crossed(2));
        assert_eq!(check(Geofence::keep_out(&square(0.0, 0.0)).unwrap()), crossed(1));
    }

    #[test]
    fn a_mission_can_be_checked_before_there_is_a_vehicle() {
        let mission = Mission::new(&demo_mission()).unwrap();
        let fences = |fence: Geofence| Fences::new(on_earth(45.0, 10.0), &[fence]).unwrap();
        let beside = fences(Geofence::keep_out(&square(400.0, 0.0)).unwrap());
        assert_eq!(beside.check(&mission), Ok(()));
        let around = fences(Geofence::keep_in(&square(0.0, 0.0)).unwrap());
        assert_eq!(
            around.check(&mission),
            Err(Obstacle::CrossesFence { item: 2, fence: 1 })
        );
        assert_eq!(Fences::default().check(&mission), Ok(()));
    }

    #[test]
    fn there_is_room_for_eight() {
        let fence = Geofence::keep_out(&square(0.0, 0.0)).unwrap();
        let origin = on_earth(45.0, 10.0);
        assert!(Fences::new(origin, &vec![fence; MOST_FENCES]).is_ok());
        let refused = Fences::new(origin, &vec![fence; MOST_FENCES + 1]);
        assert_eq!(refused, Err(GeofenceError::TooManyFences));
    }

    /// The square is 200 m north of its origin. From 5 km further east it is as far west, and still 200 m north. At 70° of
    /// latitude, north is another direction there: it differs by 0.12°, which is 10 m at that distance.
    #[test]
    fn a_fence_stays_where_it_is_when_the_vehicle_starts_elsewhere() {
        let origin = on_earth(70.0, 10.0);
        let fences = Fences::new(origin, &[Geofence::keep_out(&square(200.0, 0.0)).unwrap()]).unwrap();
        let start = beside(origin, 0.0, 5000.0);
        let from_there = fences.seen_from(&start.to_ecef());
        for [north, east] in [[151.0, 0.0], [249.0, 0.0], [200.0, -49.0], [200.0, 49.0]] {
            for (reach, is_forbidden) in [(1.0, true), (1.1, false)] {
                let point = beside(origin, 200.0 + (north - 200.0) * reach, east * reach);
                let seen = TangentPlane::new(start).to_local(&point.to_ecef());
                let seen = place(seen.si().x, seen.si().y);
                assert_eq!(
                    from_there.forbidding(seen).is_some(),
                    is_forbidden,
                    "{north} {east} {reach}"
                );
            }
        }
        assert_eq!(from_there.forbidding(place(200.0, 0.0)), None);
        assert_eq!(
            fences.seen_from(&origin.to_ecef()).forbidding(place(200.0, 0.0)),
            Some(1)
        );
    }

    #[test]
    fn fences_far_from_the_start_forbid_everything() {
        let origin = on_earth(45.0, 10.0);
        let fences = Fences::new(origin, &[Geofence::keep_out(&square(200.0, 0.0)).unwrap()]).unwrap();
        let forbidden_from = |start: Geodetic| fences.seen_from(&start.to_ecef()).forbidding(place(0.0, 0.0));
        assert_eq!(forbidden_from(beside(origin, 0.0, 99_000.0)), None);
        assert_eq!(forbidden_from(beside(origin, 0.0, 101_000.0)), Some(1));
        // Right on the other side of the Earth.
        assert_eq!(forbidden_from(on_earth(-45.0, -170.0)), Some(1));
        // Places that no alignment should give.
        for nowhere in [[0.0; 3], [f64::NAN; 3], [f64::INFINITY; 3]] {
            let from_there = fences.seen_from(&Vec3::from_si(nowhere.into()));
            assert_eq!(from_there.forbidding(place(0.0, 0.0)), Some(1), "{nowhere:?}");
        }
        for none in [Fences::default(), Fences::new(origin, &[]).unwrap()] {
            let from_there = none.seen_from(&on_earth(-45.0, -170.0).to_ecef());
            assert_eq!(from_there.forbidding(place(0.0, 0.0)), None);
        }
    }

    /// On a map, a vehicle that starts 30 m north and 40 m east of the origin sees them as much further south and west. Its height
    /// makes no difference.
    #[test]
    fn local_fences_are_measured_from_the_origin_of_the_frame() {
        let fences = Fences::local(&[Geofence::keep_out(&square(200.0, 0.0)).unwrap()]).unwrap();
        let from = |north, east| fences.seen_from(&Vec3::from_si([north, east, -7.0].into()));
        assert_eq!(from(0.0, 0.0).forbidding(place(200.0, 0.0)), Some(1));
        assert_eq!(from(30.0, 40.0).forbidding(place(170.0, -40.0)), Some(1));
        for (north, is_forbidden) in [(119.9, false), (120.1, true), (219.9, true), (220.1, false)] {
            let found = from(30.0, 40.0).forbidding(place(north, -40.0));
            assert_eq!(found.is_some(), is_forbidden, "{north}");
        }
        assert_eq!(from(150.1, 0.0).forbidding(place(0.0, 0.0)), Some(1));
        assert_eq!(from(101_000.0, 0.0).forbidding(place(0.0, 0.0)), Some(1));
        assert_eq!(from(f64::NAN, 0.0).forbidding(place(0.0, 0.0)), Some(1));
        let mission = Mission::new(&demo_mission()).unwrap();
        let across = Fences::local(&[Geofence::keep_out(&square(400.0, 150.0)).unwrap()]).unwrap();
        assert_eq!(
            across.check(&mission),
            Err(Obstacle::CrossesFence { item: 2, fence: 1 })
        );
    }

    fn heights(floor: Option<f64>, ceiling: Option<f64>) -> HeightLimits {
        HeightLimits::new(floor.map(meters), ceiling.map(meters)).unwrap()
    }

    /// The demo mission climbs to 60 m, and flies to its waypoint at 100 m.
    #[test]
    fn a_mission_has_to_stay_between_the_heights() {
        let mission = Mission::new(&demo_mission()).unwrap();
        let origin = on_earth(45.0, 10.0);
        for (floor, ceiling, expected) in [
            (Some(50.0), Some(120.0), Ok(())),
            (Some(60.1), None, Err(Obstacle::BelowFloor { item: 1 })),
            (None, Some(90.0), Err(Obstacle::AboveCeiling { item: 2 })),
            (None, Some(50.0), Err(Obstacle::AboveCeiling { item: 1 })),
        ] {
            let heights = heights(floor, ceiling);
            for fences in [
                Fences::default(),
                Fences::new(origin, &[]).unwrap(),
                Fences::local(&[]).unwrap(),
            ] {
                assert_eq!(fences.with_height_limits(heights).check(&mission), expected);
            }
        }
        let across = Fences::new(origin, &[Geofence::keep_out(&square(400.0, 150.0)).unwrap()]).unwrap();
        let both = across.with_height_limits(heights(None, Some(90.0)));
        assert_eq!(both.check(&mission), Err(Obstacle::CrossesFence { item: 2, fence: 1 }));
    }

    #[test]
    fn the_height_of_the_way_back_has_to_be_below_the_ceiling() {
        let below = Fences::default().with_height_limits(heights(None, Some(120.0)));
        let from_start = below.seen_from(&on_earth(45.0, 10.0).to_ecef());
        let check =
            |items: &[MissionItem], height| from_start.check(&Mission::new(items).unwrap(), Some(meters(height)));
        assert_eq!(check(&demo_mission(), 119.0), Ok(()));
        assert_eq!(check(&demo_mission(), 120.0), Err(Obstacle::ReturnsAboveCeiling));
        // Without a waypoint it doesn't return, but climbs to the same height after a descent.
        let up_and_down = [MissionItem::TakeOff { height: meters(60.0) }, MissionItem::Land];
        assert_eq!(check(&up_and_down, 119.0), Ok(()));
        assert_eq!(check(&up_and_down, 120.0), Err(Obstacle::ReturnsAboveCeiling));
    }

    #[test]
    fn a_fence_counts_before_the_heights() {
        let fences = Fences::local(&[Geofence::keep_out(&square(200.0, 0.0)).unwrap()]).unwrap();
        let fences = fences.with_height_limits(heights(Some(1.0), Some(5.0)));
        let from_start = fences.seen_from(&Vec3::zeros());
        for (north, height, expected) in [
            (0.0, 3.0, None),
            (0.0, 0.5, Some(Breach::Floor)),
            (0.0, 5.5, Some(Breach::Ceiling)),
            (200.0, 3.0, Some(Breach::Fence(1))),
            (200.0, 5.5, Some(Breach::Fence(1))),
        ] {
            assert_eq!(from_start.breached_at(place(north, 0.0), meters(height)), expected);
        }
    }

    /// The ceiling is 120 m above the origin. From a hill of 30 m, that is 90 m higher.
    #[test]
    fn heights_are_measured_from_the_origin_and_not_from_the_start() {
        let limits = heights(None, Some(120.0));
        let origin = on_earth(45.0, 10.0);
        let hill = Geodetic::from_ecef(&TangentPlane::new(origin).to_ecef(&Vec3::from_si([0.0, 0.0, -30.0].into())));
        let on_earth = Fences::new(origin, &[]).unwrap().with_height_limits(limits);
        let local = Fences::local(&[]).unwrap().with_height_limits(limits);
        for from_start in [
            on_earth.seen_from(&hill.unwrap().to_ecef()),
            local.seen_from(&Vec3::from_si([4.0, 5.0, -30.0].into())),
        ] {
            let breached_at = |height| from_start.breached_at(place(0.0, 0.0), meters(height));
            assert_eq!(breached_at(89.9), None);
            assert_eq!(breached_at(90.1), Some(Breach::Ceiling));
        }
        let from_nowhere = local.seen_from(&Vec3::from_si([f64::NAN; 3].into()));
        assert_eq!(
            from_nowhere.breached_at(place(0.0, 0.0), meters(1.0)),
            Some(Breach::Ceiling)
        );
    }

    #[test]
    fn heights_far_from_the_start_forbid_everything() {
        let origin = on_earth(45.0, 10.0);
        let local = Fences::local(&[]).unwrap();
        let here = place(0.0, 0.0);
        for (floor, ceiling, breach) in [(Some(-1e9), None, Breach::Floor), (None, Some(1e9), Breach::Ceiling)] {
            let heights = heights(floor, ceiling);
            let fences = Fences::new(origin, &[]).unwrap().with_height_limits(heights);
            let from = |east| fences.seen_from(&beside(origin, 0.0, east).to_ecef());
            assert_eq!(from(99_000.0).breached_at(here, meters(10.0)), None);
            assert_eq!(from(101_000.0).breached_at(here, meters(10.0)), Some(breach));
            let far = local
                .with_height_limits(heights)
                .seen_from(&Vec3::from_si([101_000.0, 0.0, 0.0].into()));
            assert_eq!(far.breached_at(here, meters(10.0)), Some(breach));
        }
    }

    #[test]
    fn heights_know_which_frame_they_are_for() {
        let limits = heights(None, Some(120.0));
        for (fences, frames) in [
            (Fences::new(on_earth(45.0, 10.0), &[]).unwrap(), [true, false]),
            (Fences::local(&[]).unwrap(), [false, true]),
            (Fences::default(), [true, true]),
        ] {
            let fences = fences.with_height_limits(limits);
            let fits = [NavigationFrame::Geodetic, NavigationFrame::Local].map(|frame| fences.fit(frame));
            assert_eq!(fits, frames);
            assert!(fences.without_height_limits().fit(NavigationFrame::Local));
        }
    }

    #[test]
    fn fences_know_which_frame_they_are_for() {
        let fence = [Geofence::keep_out(&square(200.0, 0.0)).unwrap()];
        let geodetic = Fences::new(on_earth(45.0, 10.0), &fence).unwrap();
        let local = Fences::local(&fence).unwrap();
        for (fences, frames) in [
            (geodetic, [true, false]),
            (local, [false, true]),
            // Where there is nothing, there is no mistake.
            (Fences::default(), [true, true]),
            (Fences::local(&[]).unwrap(), [true, true]),
        ] {
            let fits = [NavigationFrame::Geodetic, NavigationFrame::Local].map(|frame| fences.fit(frame));
            assert_eq!(fits, frames);
        }
        let too_many = Fences::local(&vec![fence[0]; MOST_FENCES + 1]);
        assert_eq!(too_many, Err(GeofenceError::TooManyFences));
    }
}
