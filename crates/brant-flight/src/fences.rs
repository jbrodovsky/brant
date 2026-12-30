//! All the fences of a vehicle.

use strapdown::uom::si::f64::Length;
use strapdown::uom::si::length;
use strapdown::{Ecef, Geodetic, Position, TangentPlane, Vec3};

use crate::navigation_frame::FURTHEST_START;
use crate::{Geofence, GeofenceError, HeightLimits, Mission, MissionItem, NavigationFrame, Obstacle, PathPoint, Place};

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

    /// Each of the fences.
    pub fn iter(&self) -> impl Iterator<Item = &Geofence> {
        self.fences.iter().flatten()
    }

    /// The heights between which the vehicle has to stay.
    pub const fn height_limits(&self) -> HeightLimits {
        self.heights
    }

    /// Where their corners and heights are measured from. `None` is where the vehicle is armed: only [`Fences::default`] has no
    /// origin.
    pub const fn plane(&self) -> Option<TangentPlane> {
        self.plane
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
        let shift = height_above(start, &from_origin);
        let heights = self.heights.raised_by(shift);
        let is_near = from_origin.to_local(start).norm() <= Length::new::<length::meter>(FURTHEST_START);
        // A place without a latitude isn't near either, and one that isn't a number is no place.
        let plane = NavigationFrame::of(&from_origin).plane_at(start);
        let Some(from_start) = plane.ok().filter(|_| is_near) else {
            return FencesFromStart {
                fences: self.fences,
                heights: self.heights.raised_by(Length::new::<length::meter>(f64::NAN)),
                are_too_far: true,
                stays_down: false,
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
            fences: self
                .fences
                .map(|fence| fence.map(|fence| fence.with_corners(moved).raised_by(shift))),
            heights,
            are_too_far: false,
            stays_down: false,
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
    /// Whether they are for a vehicle that has no height of its own. Then it is always at that of its start.
    stays_down: bool,
}

impl FencesFromStart {
    /// The same for a vehicle on the ground or on the water. Its height is that of its start, whatever its navigation or its mission
    /// says, and it has no [`HeightLimits`].
    pub(crate) fn for_one_that_stays_down(self) -> Self {
        Self {
            heights: HeightLimits::default(),
            stays_down: true,
            ..self
        }
    }

    /// What forbids a vehicle to be at `point`. Its height is above the start. If several things do, it is the first fence, then the
    /// ceiling and then the floor.
    pub(crate) fn breached_at(&self, point: PathPoint) -> Option<Breach> {
        let point = self.as_flown(point);
        let by_height = if self.heights.is_too_high(point.height) {
            Some(Breach::Ceiling)
        } else {
            self.heights.is_too_low(point.height).then_some(Breach::Floor)
        };
        self.first_fence(|fence| !fence.allows_at(&point))
            .map(Breach::Fence)
            .or(by_height)
    }

    /// Checks that no part of `mission` is forbidden. If something goes wrong after its first waypoint, a vehicle climbs to
    /// `return_height` above the start, wherever it is by then, and follows the same lines backwards. So that is checked too, if it
    /// is known.
    ///
    /// A circle of a loiter isn't checked, because not every vehicle circles. A line may come as close to a fence as it
    /// likes.
    ///
    /// # Errors
    ///
    /// Returns the first item that leads across a fence or to a forbidden height, or from which the way back does.
    pub(crate) fn check(&self, mission: &Mission, return_height: Option<Length>) -> Result<(), Obstacle> {
        let start = PathPoint::start(Length::default());
        if let Some(fence) = self.first_fence(|fence| !fence.allows_at(&start)) {
            return Err(Obstacle::CrossesFence { item: 1, fence });
        }
        let mut from = start;
        for (item, content) in (1..).zip(mission.items()) {
            let to = match content {
                MissionItem::Loiter { .. } => continue,
                // What comes after it is on the way back.
                MissionItem::Return => break,
                MissionItem::Land => PathPoint {
                    height: start.height,
                    ..from
                },
                MissionItem::TakeOff { .. } | MissionItem::Waypoint { .. } => {
                    self.as_flown(content.place(start.height).unwrap_or(from))
                }
            };
            if let Some(fence) = self.first_fence(|fence| fence.is_crossed_by(&from, &to)) {
                return Err(Obstacle::CrossesFence { item, fence });
            }
            if *content != MissionItem::Land {
                self.check_height(item, to.height)?;
            }
            from = to;
        }
        return_height
            .filter(|_| !self.stays_down)
            .map_or(Ok(()), |height| self.check_return(mission, height))
    }

    /// `point` as a vehicle that stays down gets there.
    fn as_flown(&self, point: PathPoint) -> PathPoint {
        let height = if self.stays_down {
            Length::default()
        } else {
            point.height
        };
        PathPoint { height, ..point }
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

    /// Checks the way back from anywhere on `mission`, also if that ends with a landing somewhere else: a failsafe may need it.
    /// Before the first waypoint, the vehicle just lands, but it climbs as high to go on after a descent.
    fn check_return(&self, mission: &Mission, return_height: Length) -> Result<(), Obstacle> {
        if self.heights.is_too_high(return_height) {
            return Err(Obstacle::ReturnsAboveCeiling);
        }
        let mut from = PathPoint::start(Length::default());
        for (item, content) in (1..).zip(mission.items()) {
            let Some(to) = content.place(Length::default()) else {
                continue;
            };
            let is_crossed = |fence: &Geofence| fence.is_crossed_in_climbs(&from, &to, return_height);
            if let Some(fence) = self.first_fence(is_crossed) {
                return Err(Obstacle::ReturnsAcrossFence { item, fence });
            }
            from = to;
        }
        Ok(())
    }

    /// The number of the first fence of which this is true. The first of all is number 1.
    fn first_fence(&self, is_in_the_way: impl Fn(&Geofence) -> bool) -> Option<usize> {
        self.numbered()
            .find_map(|(number, fence)| (self.are_too_far || is_in_the_way(fence)).then_some(number))
    }

    fn numbered(&self) -> impl Iterator<Item = (usize, &Geofence)> {
        (1..).zip(self.fences.iter().flatten())
    }
}

#[cfg(test)]
mod tests {
    use super::{Breach, Fences, FencesFromStart, MOST_FENCES};
    use crate::testing::{demo_mission, meters};
    use crate::{
        Geofence, GeofenceError, HeightLimits, Mission, MissionItem, NavigationFrame, Obstacle, PathPoint, Place,
    };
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

    impl FencesFromStart {
        /// The number of the first fence that forbids `place` at the height of the start.
        fn forbidding(&self, place: Place) -> Option<usize> {
            match self.breached_at(at(place, 0.0)) {
                Some(Breach::Fence(number)) => Some(number),
                _ => None,
            }
        }
    }

    fn at(Place { north, east }: Place, height: f64) -> PathPoint {
        PathPoint {
            north,
            east,
            height: meters(height),
        }
    }

    #[test]
    fn fences_say_what_they_were_made_of() {
        let corners = [place(0.0, 0.0), place(10.0, 0.0), place(10.0, 5.0)];
        let around = Geofence::keep_in(&corners).unwrap();
        let heights = HeightLimits::default();
        let origin = on_earth(45.0, 10.0);
        let fences = Fences::new(origin, &[around]).unwrap().with_height_limits(heights);
        assert_eq!(fences.iter().copied().collect::<vec::Vec<_>>(), [around]);
        assert_eq!(fences.height_limits(), heights);
        assert_eq!(fences.plane(), Some(TangentPlane::new(origin)));
        assert_eq!(Fences::default().plane(), None);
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
            assert_eq!(from_start.breached_at(at(place(north, 0.0), height)), expected);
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
            let breached_at = |height| from_start.breached_at(at(place(0.0, 0.0), height));
            assert_eq!(breached_at(89.9), None);
            assert_eq!(breached_at(90.1), Some(Breach::Ceiling));
        }
        let from_nowhere = local.seen_from(&Vec3::from_si([f64::NAN; 3].into()));
        assert_eq!(
            from_nowhere.breached_at(at(place(0.0, 0.0), 1.0)),
            Some(Breach::Ceiling)
        );
    }

    /// The demo mission climbs to 60 m at the start, and on its line to 100 m.
    #[test]
    fn a_mission_may_lead_over_and_under_a_volume() {
        let mission = Mission::new(&demo_mission()).unwrap();
        let check = |[north, east]: [f64; 2], bottom: Option<f64>, top: Option<f64>, return_height: f64| {
            let corners = square(north, east);
            let volume = Geofence::keep_out_volume(&corners, bottom.map(meters), top.map(meters)).unwrap();
            from_origin(&[volume]).check(&mission, Some(meters(return_height)))
        };
        let (at_the_start, on_the_way) = ([0.0, 0.0], [400.0, 150.0]);
        // The vehicle is 77 to 83 m high there.
        assert_eq!(check(on_the_way, None, Some(75.0), 80.0), Ok(()));
        // It climbs to 100 m, the height of its line, if it had to come down in between.
        assert_eq!(check(on_the_way, Some(101.0), None, 80.0), Ok(()));
        let crossed = |item| Err(Obstacle::CrossesFence { item, fence: 1 });
        assert_eq!(check(on_the_way, None, Some(78.0), 80.0), crossed(2));
        assert_eq!(check(on_the_way, Some(82.0), None, 80.0), crossed(2));
        // It could be asked to return from right below it.
        let returns_across = |item| Err(Obstacle::ReturnsAcrossFence { item, fence: 1 });
        assert_eq!(check(on_the_way, Some(85.0), Some(95.0), 90.0), returns_across(2));
        // The way back leads from 100 m down to 80 m, so it is higher there than both the way out and the height of the return.
        assert_eq!(check(on_the_way, Some(85.0), None, 80.0), returns_across(2));
        assert_eq!(check(on_the_way, Some(101.0), None, f64::NAN), returns_across(2));
        assert_eq!(check(at_the_start, Some(20.0), Some(30.0), 80.0), crossed(1));
        assert_eq!(check(at_the_start, Some(70.0), Some(75.0), 80.0), returns_across(1));
        assert_eq!(check(at_the_start, Some(101.0), None, 80.0), Ok(()));
    }

    /// It climbs to 80 m above the start if it had to come down, though its mission leads nowhere.
    #[test]
    fn a_mission_without_a_waypoint_has_to_climb_beside_a_volume() {
        let up_and_down = [MissionItem::TakeOff { height: meters(60.0) }, MissionItem::Land];
        let mission = Mission::new(&up_and_down).unwrap();
        let check = |bottom| {
            let above = Geofence::keep_out_volume(&square(0.0, 0.0), Some(meters(bottom)), None).unwrap();
            from_origin(&[above]).check(&mission, Some(meters(80.0)))
        };
        assert_eq!(check(81.0), Ok(()));
        assert_eq!(check(70.0), Err(Obstacle::ReturnsAcrossFence { item: 1, fence: 1 }));
    }

    /// It lands on its last place, and there is something.
    #[test]
    fn a_mission_may_not_land_on_a_volume() {
        let items = [
            MissionItem::TakeOff { height: meters(60.0) },
            demo_mission()[1],
            MissionItem::Land,
        ];
        let house = Geofence::keep_out_volume(&square(800.0, 300.0), None, Some(meters(20.0))).unwrap();
        assert_eq!(
            from_origin(&[house]).check(&Mission::new(&items).unwrap(), None),
            Err(Obstacle::CrossesFence { item: 3, fence: 1 })
        );
    }

    /// Its mission says 60 to 100 m, which means nothing to a robot on wheels.
    #[test]
    fn what_stays_down_passes_below_a_volume_and_has_no_limits() {
        let mission = Mission::new(&demo_mission()).unwrap();
        let bridge = Geofence::keep_out_volume(&square(400.0, 150.0), Some(meters(5.0)), None).unwrap();
        let house = Geofence::keep_out_volume(&square(400.0, 150.0), None, Some(meters(5.0))).unwrap();
        let limits = heights(Some(10.0), Some(20.0));
        for (volume, crossed) in [(bridge, false), (house, true)] {
            let origin = on_earth(45.0, 10.0);
            let fences = Fences::new(origin, &[volume]).unwrap().with_height_limits(limits);
            let from_start = fences.seen_from(&origin.to_ecef()).for_one_that_stays_down();
            assert_eq!(from_start.check(&mission, Some(meters(80.0))).is_err(), crossed);
            let breach = crossed.then_some(Breach::Fence(1));
            assert_eq!(from_start.breached_at(at(place(400.0, 150.0), 50.0)), breach);
        }
    }

    /// The volume is from 100 to 120 m above the origin, which is 30 m below the start.
    #[test]
    fn a_volume_is_as_high_as_its_origin_says() {
        let volume = Geofence::keep_out_volume(&square(0.0, 0.0), Some(meters(100.0)), Some(meters(120.0))).unwrap();
        let from_start = Fences::local(&[volume])
            .unwrap()
            .seen_from(&Vec3::from_si([0.0, 0.0, -30.0].into()));
        for (height, breach) in [
            (69.9, None),
            (70.0, Some(Breach::Fence(1))),
            (90.0, Some(Breach::Fence(1))),
            (90.1, None),
            (f64::NAN, Some(Breach::Fence(1))),
        ] {
            assert_eq!(from_start.breached_at(at(place(0.0, 0.0), height)), breach, "{height}");
        }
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
            assert_eq!(from(99_000.0).breached_at(at(here, 10.0)), None);
            assert_eq!(from(101_000.0).breached_at(at(here, 10.0)), Some(breach));
            let far = local
                .with_height_limits(heights)
                .seen_from(&Vec3::from_si([101_000.0, 0.0, 0.0].into()));
            assert_eq!(far.breached_at(at(here, 10.0)), Some(breach));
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
