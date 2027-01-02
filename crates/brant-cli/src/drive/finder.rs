//! What finds the robot by its lidar: the map that it makes, or one that it has already.

use brant::map::{LaserScan, Localizer, LocalizerConfig, Located, MapRecord, Mapper, MapperConfig, OccupancyGrid};
use brant::world::position;
use strapdown::nalgebra::{Matrix2, Matrix3, SymmetricEigen, Vector3};
use strapdown::uom::si::angle::radian;
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length::meter;
use strapdown::{
    MeasurementKind, MeasurementReport, Micros, Outcome, PlanarPose, PlanarStart, SensorEvent, SensorSample, SourceId,
    TangentPlane,
};

use super::DriveError;

/// Which positions and headings are those of the lidar on its map, for the navigation of the robot. Whatever else finds it, such as the
/// tags that a camera sees, needs another number.
pub const MAP: SourceId = SourceId(10);

/// The errors of two scans one after the other are nearly the same, so the navigation gets only one of them in this time.
const BETWEEN_FIXES: Micros = Micros(1_000_000);
/// What is taken for the errors of the map that the robot makes, in metres and radians. A [`Mapper`] doesn't say.
const MAPPED_TO: (f64, f64) = (0.02, 0.01);
/// How well the robot knows where it is when it stops mapping, in metres and radians.
const KNOWN_TO: (f64, f64) = (0.05, 0.03);
/// If the robot may have drifted by more than this where no walls held it, in metres, GNSS knows better where it is. That is the
/// standard deviation of north and east together, 25 cm along each.
const ADRIFT: f64 = 0.25 * std::f64::consts::SQRT_2;
/// For so long after a fix, GNSS counts as there.
const GNSS_LASTS: Micros = Micros(3_000_000);
/// It doesn't any more once the navigation has used none of its positions for so long, although the map was kept away. The navigation believes
/// a source after five rejections in a row, so a receiver that sends a fix a second gets in by then.
const UNUSED_FOR: Micros = Micros(10_000_000);
/// After that, the map has to be within so many standard deviations of where GNSS has the robot, and this much more, in metres. Or else the robot
/// has taken one place for another that looks like it.
const AGREES: (f64, f64) = (3.0, 0.5);

/// The deviation of a position that says nothing new, in metres.
const NO_NEWS: f64 = 100.0;

/// With which settings it does that.
#[derive(Debug, Clone, Copy)]
pub(super) struct Tuning {
    pub(super) mapper: MapperConfig,
    pub(super) localizer: LocalizerConfig,
}

/// How the lidar knows where the robot is.
pub(super) enum Finder {
    /// It maps rooms that it doesn't know.
    Mapping {
        mapper: Box<Mapper>,
        /// How it finds itself once it keeps the map as it is.
        tuning: Tuning,
    },
    /// It has a map.
    OnAMap {
        map: Box<OccupancyGrid>,
        localizer: Box<Localizer>,
        /// What the map is made of, if the robot is to map on once it has been found.
        record: Option<Box<MapRecord>>,
        /// Whether it has been found.
        is_found: bool,
        tuning: Tuning,
    },
}

/// Decides when the navigation gets what the lidar has found.
#[derive(Debug)]
pub(super) struct Fixes {
    /// The floor, on which the navigation is.
    plane: TangentPlane,
    /// When the last scan was that it got.
    last: Option<Micros>,
    /// How often the map had been corrected by then.
    corrections: u32,
    /// When the last fix of the GNSS receiver was measured.
    gnss_at: Option<Micros>,
    /// When the last one was measured whose position the navigation used.
    used_at: Option<Micros>,
    /// Since when the robot goes by GNSS, or did last.
    preferred_at: Option<Micros>,
    /// Whether the robot goes by GNSS, because its map has drifted.
    prefers_gnss: bool,
}

impl Finder {
    /// Maps from `start` on.
    pub(super) fn mapping(start: &PlanarStart, tuning: Tuning) -> Result<Self, DriveError> {
        let mapper = Box::new(Mapper::new(&start.pose, tuning.mapper)?);
        Ok(Self::Mapping { mapper, tuning })
    }

    /// Looks for the robot on `map`, near `start` at first.
    pub(super) fn on_a_map(map: OccupancyGrid, start: &PlanarStart, tuning: Tuning) -> Result<Self, DriveError> {
        Self::with(map, None, start, tuning)
    }

    /// The same on the map of this `record`. After [`Self::notice_found`], it maps on.
    pub(super) fn on_a_record(record: MapRecord, start: &PlanarStart, tuning: Tuning) -> Result<Self, DriveError> {
        let map = record.map(tuning.mapper.grid)?;
        Self::with(map, Some(Box::new(record)), start, tuning)
    }

    fn with(
        map: OccupancyGrid,
        record: Option<Box<MapRecord>>,
        start: &PlanarStart,
        tuning: Tuning,
    ) -> Result<Self, DriveError> {
        let mut localizer = Localizer::new(&map, tuning.localizer)?;
        localizer.start_at(&start.pose, start.position_sigma, start.heading_sigma)?;
        Ok(Self::OnAMap {
            map: Box::new(map),
            localizer: Box::new(localizer),
            record,
            is_found: false,
            tuning,
        })
    }

    /// The robot has been found on its map. If it is to map on, it does so from the next scan.
    pub(super) const fn notice_found(&mut self) {
        if let Self::OnAMap { is_found, .. } = self {
            *is_found = true;
        }
    }

    /// Keeps the map as it is from now on, and finds the robot on it. A robot that works in one room for long would slowly turn the map
    /// that it makes.
    pub(super) fn keep_map(&mut self) -> Result<(), DriveError> {
        let Self::Mapping { mapper, tuning } = self else {
            return Ok(());
        };
        let (position, heading) = KNOWN_TO;
        let start = PlanarStart {
            time: Micros(0),
            pose: mapper.pose(),
            position_sigma: Length::new::<meter>(position),
            heading_sigma: Angle::new::<radian>(heading),
        };
        *self = Self::on_a_map(mapper.map()?.clone(), &start, *tuning)?;
        Ok(())
    }

    /// Takes a scan, and says where the robot was at its end. `None` while it doesn't know. `pose_at` is what else shows how the
    /// robot moves. **It must not know the map,** or that would count twice.
    pub(super) fn step(
        &mut self,
        scan: &LaserScan<'_>,
        pose_at: impl Fn(Micros) -> PlanarPose,
    ) -> Result<Option<Located>, DriveError> {
        match self {
            Self::Mapping { mapper, .. } => mapper.step(scan, pose_at)?,
            Self::OnAMap {
                localizer,
                record,
                is_found,
                tuning,
                ..
            } => {
                let located = localizer.step(scan, &pose_at)?.located();
                if *is_found
                    && let Some(located) = located
                    && let Some(record) = record.take()
                {
                    let mut mapper = Mapper::go_on(*record, &located, tuning.mapper)?;
                    mapper.step(scan, pose_at)?;
                    let (mapper, tuning) = (Box::new(mapper), *tuning);
                    *self = Self::Mapping { mapper, tuning };
                }
            }
        }
        Ok(self.located())
    }

    /// Where the robot was at the end of the last scan, if it knows.
    pub(super) fn located(&self) -> Option<Located> {
        match self {
            Self::Mapping { mapper, .. } => {
                let (position, heading) = MAPPED_TO;
                let deviations = Vector3::new(position, position, heading);
                Some(Located {
                    pose: mapper.pose(),
                    covariance: Matrix3::from_diagonal(&deviations.component_mul(&deviations)),
                })
            }
            Self::OnAMap { localizer, .. } => localizer.whereabouts().located(),
        }
    }

    /// What the last scan alone says of where the robot is on the map. `None` if it says nothing.
    ///
    /// Where the lidar sees too little, a [`Mapper`] goes on by the motion of the robot. The navigation has that motion already, and would take it
    /// for something new if it got it once more as a place on the map.
    pub(super) fn shown(&self) -> Option<Located> {
        let located = self.located()?;
        let unseen = match self {
            Self::Mapping { mapper, .. } => mapper.unseen()?,
            Self::OnAMap { .. } => Matrix3::zeros(),
        };
        Some(Located {
            covariance: located.covariance + unseen,
            ..located
        })
    }

    /// How far the robot may be from where its map has it, because it came over open ground where its lidar saw too little. That is the
    /// covariance of north, east and heading, in metres and radians.
    ///
    /// Without GNSS that makes no difference: then the map is all that says where things are, and the robot goes by it.
    pub(super) const fn adrift(&self) -> Matrix3<f64> {
        match self {
            Self::Mapping { mapper, .. } => mapper.adrift(),
            Self::OnAMap { .. } => Matrix3::new(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
        }
    }

    /// How often the map was corrected. When this changes, everything that was planned on it is out of date.
    pub(super) const fn corrections(&self) -> u32 {
        match self {
            Self::Mapping { mapper, .. } => mapper.corrections(),
            Self::OnAMap { .. } => 0,
        }
    }

    /// Whether its map changes.
    pub(super) const fn is_mapping(&self) -> bool {
        matches!(self, Self::Mapping { .. })
    }

    /// Everything that its map is made of, without what is double. Only while it maps, and once it has seen something.
    pub(super) fn record(&self) -> Option<MapRecord> {
        let Self::Mapping { mapper, .. } = self else {
            return None;
        };
        let mut record = mapper.record()?;
        record.thin();
        Some(record)
    }

    pub(super) fn map(&mut self) -> Result<&OccupancyGrid, DriveError> {
        Ok(match self {
            Self::Mapping { mapper, .. } => mapper.map()?,
            Self::OnAMap { map, .. } => map,
        })
    }
}

/// What `shown` says that a navigation which is `known_to` this covariance of north and east doesn't know yet, if the map itself is `adrift`.
///
/// Every fix has the same error of the map in it, and the navigation takes them for independent. So after ten of them, it would be three times as sure
/// as the map is. With this, it gets as sure as the map and no surer.
pub(super) fn news(shown: &Located, adrift: &Matrix3<f64>, known_to: &Matrix2<f64>) -> Located {
    if *adrift == Matrix3::zeros() {
        return *shown;
    }
    let mut covariance = shown.covariance + adrift;
    let on_map = covariance.fixed_view::<2, 2>(0, 0).into_owned();
    let [on_map, known] = [on_map, *known_to].map(|covariance| covariance.try_inverse().unwrap_or_default());
    let more = SymmetricEigen::new(on_map - known);
    let variances = more
        .eigenvalues
        .map(|information| 1.0 / information.max(1.0 / (NO_NEWS * NO_NEWS)));
    let position = more.eigenvectors * Matrix2::from_diagonal(&variances) * more.eigenvectors.transpose();
    covariance.fixed_view_mut::<2, 2>(0, 0).copy_from(&position);
    // The errors of position and heading belong together, but a fix has each of them for itself.
    Located { covariance, ..*shown }
}

impl Fixes {
    /// For a navigation on this `plane`.
    pub(super) const fn new(plane: TangentPlane) -> Self {
        Self {
            plane,
            prefers_gnss: false,
            last: None,
            corrections: 0,
            gnss_at: None,
            used_at: None,
            preferred_at: None,
        }
    }

    /// Notices the fixes of the GNSS receiver.
    pub(super) const fn notice(&mut self, event: &SensorEvent) {
        if matches!(event.sample, SensorSample::Gnss(_)) {
            self.gnss_at = Some(event.measured_at);
        }
    }

    /// Notices which positions of the receiver the navigation used.
    pub(super) const fn notice_use(&mut self, report: &MeasurementReport) {
        let is_used = matches!(report.outcome, Outcome::Accepted | Outcome::Forced);
        if is_used && matches!(report.kind, MeasurementKind::GnssPosition) {
            self.used_at = Some(report.measured_at);
        }
    }

    /// Whether GNSS says where the robot is, or may do so soon.
    ///
    /// As long as a drifted map holds the navigation, it can reject even good fixes. So GNSS has [`UNUSED_FOR`] without the map to get in.
    /// If the navigation still uses none of its positions then, they don't count.
    pub(super) fn has_gnss(&self, now: Micros) -> bool {
        let is_within =
            |time: Option<Micros>, limit| time.is_some_and(|time| now.since(time).is_none_or(|age| age <= limit));
        let has_had_its_chance = self.prefers_gnss && !is_within(self.used_at.max(self.preferred_at), UNUSED_FOR);
        is_within(self.gnss_at, GNSS_LASTS) && !has_had_its_chance
    }

    /// Whether the navigation should believe that the robot is where the map has it `now`, at `located`. Not if there is GNSS and the map has
    /// a large `drift`. When GNSS goes, or the navigation can't use it, the robot goes on by its motion for as long as it knows its place better by that.
    ///
    /// When the map has found back, it also has to agree with where the navigation has the robot by then: `here`, which is `known_to` this.
    pub(super) fn trusts(
        &mut self,
        now: Micros,
        located: &PlanarPose,
        drift: Length,
        here: &PlanarPose,
        known_to: Length,
    ) -> bool {
        if !self.has_gnss(now) {
            self.prefers_gnss &= known_to < drift;
        } else if drift.get::<meter>() > ADRIFT {
            if !self.prefers_gnss {
                self.preferred_at = Some(now);
            }
            self.prefers_gnss = true;
        } else if self.prefers_gnss {
            let (sigmas, more) = AGREES;
            let far = sigmas * known_to.get::<meter>() + more;
            self.prefers_gnss = (position(located) - position(here)).norm() > far;
        }
        !self.prefers_gnss
    }

    /// The position and the heading for the navigation, from a scan that ended at `time`. Nothing if the last ones are still new, but
    /// at once if the map was corrected.
    pub(super) fn next(&mut self, time: Micros, located: &Located, corrections: u32) -> Option<[SensorSample; 2]> {
        let is_new = |last: Micros| time.since(last).is_some_and(|since| since < BETWEEN_FIXES);
        if self.last.is_some_and(is_new) && corrections == self.corrections {
            return None;
        }
        self.last = Some(time);
        self.corrections = corrections;
        Some(located.samples(&self.plane, MAP))
    }
}

#[cfg(test)]
mod tests {
    use super::{Fixes, news};
    use brant::map::Located;
    use strapdown::nalgebra::{Matrix2, Matrix3, Vector3};
    use strapdown::uom::si::f64::Length;
    use strapdown::uom::si::length::meter;
    use strapdown::{MeasurementKind, MeasurementReport, Micros, Outcome, PlanarPose, TangentPlane};

    /// The robot at so many metres north.
    fn at(north: f64) -> PlanarPose {
        PlanarPose {
            north: Length::new::<meter>(north),
            ..PlanarPose::default()
        }
    }

    /// Otherwise, it would jump to where the drifted map has it as soon as somebody jams its receiver.
    #[test]
    fn when_gnss_goes_the_robot_goes_by_its_motion_until_the_map_knows_better() {
        let mut fixes = Fixes::new(TangentPlane::local());
        let mut trusts = |now: u64, known_to| {
            fixes.gnss_at = Some(Micros(10_000_000));
            let known_to = Length::new::<meter>(known_to);
            fixes.trusts(
                Micros(now * 1_000_000),
                &at(5.0),
                Length::new::<meter>(1.4),
                &at(0.0),
                known_to,
            )
        };
        assert!(!trusts(10, 0.3));
        assert!(!trusts(20, 0.3));
        assert!(!trusts(30, 1.3));
        assert!(trusts(40, 1.5));
        assert!(trusts(41, 0.9));
    }

    #[test]
    fn a_map_that_has_drifted_makes_room_for_gnss_until_it_fits_again() {
        let mut fixes = Fixes::new(TangentPlane::local());
        let known_to = Length::new::<meter>(0.3);
        let second = |second: u64| Micros(second * 1_000_000);
        let mut trusts = |now, map, is_adrift, gnss: Option<u64>| {
            let drift = Length::new::<meter>(if is_adrift { 1.0 } else { 0.0 });
            fixes.gnss_at = gnss.map(second);
            fixes.trusts(second(now), &at(map), drift, &at(0.0), known_to)
        };
        // Without GNSS, the map is all that there is.
        assert!(trusts(10, 5.0, true, None));
        assert!(trusts(10, 5.0, true, Some(6)));
        // A map that holds is better, whatever GNSS says.
        assert!(trusts(20, 5.0, false, Some(20)));
        assert!(!trusts(21, 0.0, true, Some(20)));
        // It holds again, but where the robot isn't.
        assert!(!trusts(22, 1.5, false, Some(22)));
        assert!(trusts(23, 1.3, false, Some(23)));
        assert!(trusts(24, 1.5, false, Some(24)));
    }

    /// A receiver can go on to send positions that the navigation can't use. If those counted for good, neither GNSS nor the map would hold
    /// the robot.
    #[test]
    fn gnss_that_the_navigation_rejects_does_not_keep_the_map_away() {
        let mut fixes = Fixes::new(TangentPlane::local());
        let mut trusts = |second: u64, outcome, known_to| {
            let now = Micros(second * 1_000_000);
            fixes.gnss_at = Some(now);
            for (kind, outcome) in [
                (MeasurementKind::GnssPosition, outcome),
                (MeasurementKind::GnssVelocity, Outcome::Accepted),
            ] {
                fixes.notice_use(&MeasurementReport {
                    measured_at: now,
                    kind,
                    nis: None,
                    degrees_of_freedom: 2,
                    outcome,
                });
            }
            let [drift, known_to] = [1.4, known_to].map(Length::new::<meter>);
            fixes.trusts(now, &at(5.0), drift, &at(0.0), known_to)
        };
        // The navigation, which the map has held so far, takes a while to use it.
        assert!((10..=15).all(|second| !trusts(second, Outcome::Rejected, 1.5)));
        assert!((16..=20).all(|second| !trusts(second, Outcome::Accepted, 1.5)));
        // Now it uses none for good.
        assert!((21..=30).all(|second| !trusts(second, Outcome::Rejected, 1.5)));
        assert!(!trusts(31, Outcome::Unused, 1.3), "its motion is better than the map");
        assert!(trusts(32, Outcome::Rejected, 1.5));
        // The map has helped, and GNSS gets another chance.
        assert!((33..=43).all(|second| !trusts(second, Outcome::Rejected, 1.5)));
        assert!(trusts(44, Outcome::Rejected, 1.5));
        assert!((45..=99).all(|second| !trusts(second, Outcome::Forced, 1.5)));
    }

    /// The map may be off by 2 cm beside its walls, and by 30 cm along north and 10 cm along east with them.
    #[test]
    fn many_fixes_of_a_drifted_map_make_nobody_surer_than_the_map_is() {
        let shown = Located {
            pose: at(1.0),
            covariance: Matrix3::from_diagonal(&Vector3::new(4e-4, 4e-4, 1e-4)),
        };
        let adrift = Matrix3::from_diagonal(&Vector3::new(0.09, 0.01, 0.0));
        let mut known_to = Matrix2::from_diagonal_element(4.0);
        for _ in 0..50 {
            let fix = news(&shown, &adrift, &known_to);
            assert_eq!(fix.pose, shown.pose);
            let measured = fix.covariance.fixed_view::<2, 2>(0, 0).try_inverse().unwrap();
            known_to = (known_to.try_inverse().unwrap() + measured).try_inverse().unwrap();
        }
        let expected = Matrix2::new(0.0904, 0.0, 0.0, 0.0104);
        assert!((known_to - expected).norm() < 1e-4, "{known_to}");
        assert_eq!(news(&shown, &Matrix3::zeros(), &known_to), shown);
    }

    #[test]
    fn the_navigation_gets_a_fix_every_second_and_after_each_correction() {
        let located = Located {
            pose: PlanarPose::default(),
            covariance: Matrix3::identity(),
        };
        let mut fixes = Fixes::new(TangentPlane::local());
        let scans = (0..25).map(|scan| (Micros(scan * 100_000), u32::from(scan >= 13)));
        let given: Vec<_> = scans
            .filter(|(time, corrections)| fixes.next(*time, &located, *corrections).is_some())
            .map(|(time, _)| time.0 / 100_000)
            .collect();
        assert_eq!(given, [0, 10, 13, 23]);
    }
}
