//! Finds the robot on a map that it has.

use std::num::NonZeroUsize;

use strapdown::nalgebra::{Matrix3, Vector2, Vector3};
use strapdown::uom::si::angle::{degree, radian};
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length::{centimeter, meter};
use strapdown::{
    Covariance, HeadingFix, Ltp, Micros, NavError, PlanarPose, Position, PositionFix, SensorSample, SourceId,
    TangentPlane, Vec3,
};

use crate::map::borders::walls_of;
use crate::map::drift::Drift;
use crate::map::error::check_positive;
use crate::map::matching::{FEWEST, Match, WallsFrom, covariance_of, match_points};
use crate::map::place::{Place, Uncertain, wrapped};
use crate::map::search::{Field, Region};
use crate::map::surfaces::Surfaces;
use crate::map::{LaserScan, OccupancyGrid, ScanOdometry, ScanOdometryConfig, ScanPoints};

/// The settings of a [`Localizer`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LocalizerConfig {
    /// How the motion from scan to scan is measured, and where the lidar is on the robot.
    pub odometry: ScanOdometryConfig,
    /// How far the other source of motion is off after a metre, as a standard deviation. After four metres it is twice that.
    pub drift: Length,
    /// How far its heading is off after a metre or a turn of one radian.
    pub heading_drift: Angle,
    /// How far the walls of the map may be off, as a standard deviation. No position is said to be better than this.
    pub map_error: Length,
    /// At least this part of what the lidar sees has to be on the walls of the map, from 0 to 1, for the robot to find itself or to
    /// correct its place. The more furniture isn't on the map, the lower this has to be. The lower it is, the more easily the robot takes
    /// a place for another.
    pub smallest_overlap: f64,
}

impl Default for LocalizerConfig {
    /// For wheels that slip a little, a map with cells of 5 cm, and up to half of what the lidar sees not on the map.
    fn default() -> Self {
        Self {
            // Who walks along can't drag the robot far, as the map corrects each scan.
            odometry: ScanOdometryConfig {
                compared_with: NonZeroUsize::MIN,
                ..ScanOdometryConfig::default()
            },
            drift: Length::new::<centimeter>(5.0),
            heading_drift: Angle::new::<degree>(1.5),
            map_error: Length::new::<centimeter>(2.0),
            smallest_overlap: 0.5,
        }
    }
}

impl LocalizerConfig {
    fn check(&self) -> Result<(), NavError> {
        check_positive(self.drift.get::<meter>(), "drift")?;
        check_positive(self.heading_drift.get::<radian>(), "heading drift")?;
        check_positive(self.map_error.get::<meter>(), "map error")?;
        check_positive(self.smallest_overlap, "smallest overlap")
    }

    fn drift(&self) -> Drift {
        Drift {
            position: self.drift.get::<meter>(),
            heading: self.heading_drift.get::<radian>(),
        }
    }

    /// What every place on the map is off by, however often it is measured.
    fn map_covariance(&self) -> Matrix3<f64> {
        let error = self.map_error.get::<meter>();
        let heading = error / FAR;
        Matrix3::from_diagonal(&Vector3::new(error * error, error * error, heading * heading))
    }
}

/// Where the robot is on the map, and how sure that is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Located {
    /// Where it was at the end of the last scan.
    pub pose: PlanarPose,
    /// The covariance of north, east and heading, in metres and radians.
    pub covariance: Matrix3<f64>,
}

impl Located {
    /// The same as a position and a heading for an autopilot or another estimator, from this source. `plane` is the frame of
    /// that estimator, with its origin and north where the map has them: [`TangentPlane::local`] in a room, or one on the Earth.
    ///
    /// The errors of two scans one after the other are nearly the same, but an estimator takes them for independent. So don't give it
    /// one of each scan, but one every second or so. A multirotor soon loses its place without them, so give it two per second. The map doesn't
    /// know the height. In a room, the position says so and [has none](PositionFix::has_height). An estimator on the Earth may refuse that, so there its deviation is 1 km.
    pub fn samples(&self, plane: &TangentPlane, source: SourceId) -> [SensorSample; 2] {
        let place = Place::new(&self.pose);
        let flat = Vec3::<Ltp, Position>::from_si(Vector3::new(place.position.x, place.position.y, 0.0));
        let mut covariance = Matrix3::zeros();
        covariance.m33 = if plane.is_local() {
            f64::INFINITY
        } else {
            HEIGHT * HEIGHT
        };
        let horizontal = self.covariance.fixed_view::<2, 2>(0, 0);
        covariance.fixed_view_mut::<2, 2>(0, 0).copy_from(&horizontal);
        [
            SensorSample::Position(PositionFix {
                source,
                position: plane.to_ecef(&flat),
                covariance: Covariance::from_si(covariance),
                lever_arm: Vec3::zeros(),
                is_reference: false,
            }),
            SensorSample::Heading(HeadingFix {
                source,
                heading: self.pose.heading,
                sigma: Angle::new::<radian>(libm::sqrt(self.covariance.m33)),
            }),
        ]
    }
}

/// What a robot knows of where it is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Whereabouts {
    /// It hasn't recognized anything yet, or not for a while.
    Lost,
    /// It may be at one of so many places, and has to see more to know which.
    Unsure(usize),
    /// It is here.
    Found(Located),
}

impl Whereabouts {
    /// Where the robot is, if it knows.
    pub const fn located(&self) -> Option<Located> {
        match self {
            Self::Found(located) => Some(*located),
            Self::Lost | Self::Unsure(_) => None,
        }
    }
}

/// The deviation of a height of which nothing is known, in metres, on the Earth.
const HEIGHT: f64 = 1000.0;
/// A wall this far away, in metres, is off by as much as the map if the heading is.
const FAR: f64 = 5.0;
/// A place is judged anew after this way in metres, or this turn in radians.
const NEXT_LOOK: (f64, f64) = (0.2, 0.3);
/// A place has to fit after so many looks before the robot believes that it is there.
const LOOKS: u32 = 4;
/// And be better than all others by this part of the points.
const CLEARLY: f64 = 0.1;
/// Without any place that fits, the robot looks for one everywhere after so many scans.
const SEARCH_EVERY: u32 = 5;
/// It looks at so many places at once at most.
const MOST_PLACES: usize = 12;
/// A scan has to fit this well to a place to try it, and this part as well as to the best one.
const LEAST_SCORE: f64 = 0.4;
const NEARLY: f64 = 0.8;
/// How much a new look counts against the ones before.
const NEW: f64 = 0.25;
/// If it fits so badly that many scans in a row, it isn't there.
const MOST_MISFITS: u32 = 10;
/// Fewer than that don't matter.
const BRIEF: u32 = 4;
/// If at least this part of the beams would have to go through walls, the robot isn't there.
const MOST_THROUGH: f64 = 0.1;
/// How far a match may be off, as the square of standard deviations. One in a thousand is off by more.
const TOO_FAR: f64 = 16.3;
/// The deviation in a direction of which the walls say nothing, in metres and radians.
const UNKNOWN: f64 = 10.0;
/// Two places nearer to each other than this, in metres and radians, are one.
const SAME: (f64, f64) = (0.3, 0.2);
/// The side of the cells in which the robot is looked for, in metres. If the map is too large for that, they are larger.
const CELL: f64 = 0.05;

/// A place where the robot may be.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Guess {
    at: Uncertain,
    /// Which part of the points were on walls, the later scans counting more.
    support: f64,
    looks: u32,
    /// So many scans in a row didn't fit.
    misfits: u32,
}

/// Finds the robot on a map of a building that was mapped before, and keeps track of it.
///
/// It lays each scan on the walls of the map, and goes on by a [`ScanOdometry`] and another source of motion in between. It
/// doesn't change the map.
///
/// Without a [start](Self::start_at) it looks everywhere. If several places fit, it keeps all of them until what it sees on its way leaves only one. So
/// it needs to move to be sure. If beams go through walls of the map, somebody has carried the robot away, and it begins anew. If people or boxes
/// hide the walls, it goes on by its motion alone until it sees enough of them again.
#[derive(Clone, Debug)]
pub struct Localizer {
    config: LocalizerConfig,
    walls: Surfaces,
    field: Field,
    everywhere: Region,
    odometry: ScanOdometry,
    guesses: Vec<Guess>,
    /// Where the other source of motion had the robot at the last scan.
    there: Option<Place>,
    /// How the robot moved since it was judged last where it is.
    since: Place,
    /// So many scans ago it looked everywhere.
    searched: u32,
}

impl Localizer {
    /// For a robot that may be anywhere on the map.
    ///
    /// # Errors
    ///
    /// Returns [`NavError::NonFinite`] or [`NavError::Invalid`] if a number of `config` can't be used, or if the map has no walls.
    pub fn new(map: &OccupancyGrid, config: LocalizerConfig) -> Result<Self, NavError> {
        config.check()?;
        let (points, walls) = walls_of(map);
        if points.is_empty() {
            return Err(NavError::Invalid {
                what: "map without walls",
            });
        }
        let (field, everywhere) = field_of(&points)?;
        Ok(Self {
            config,
            walls: Surfaces::new(&walls),
            field,
            everywhere,
            odometry: ScanOdometry::new(config.odometry)?,
            guesses: Vec::new(),
            there: None,
            since: Place::HERE,
            searched: SEARCH_EVERY,
        })
    }

    /// Tells it where the robot is about, with the standard deviation of that. If the scans don't fit there, it looks everywhere.
    ///
    /// # Errors
    ///
    /// Returns [`NavError::NonFinite`] or [`NavError::Invalid`] if a number can't be used. Nothing has changed then.
    pub fn start_at(&mut self, pose: &PlanarPose, position: Length, heading: Angle) -> Result<(), NavError> {
        let place = Place::new(pose);
        if !place.is_finite() {
            return Err(NavError::NonFinite { what: "robot pose" });
        }
        let (position, heading) = (position.get::<meter>(), heading.get::<radian>());
        check_positive(position, "deviation of the start")?;
        check_positive(heading, "deviation of the heading at the start")?;
        let squares = Vector3::new(position * position, position * position, heading * heading);
        self.guesses = vec![Guess {
            at: Uncertain {
                place,
                covariance: Matrix3::from_diagonal(&squares),
            },
            support: 1.0,
            looks: 0,
            misfits: 0,
        }];
        Ok(())
    }

    /// Takes the next scan. `pose_at` says where another source of motion has the robot at a time, as for
    /// [`ScanOdometry::step`]. **It must not be told where the robot is on the map**, or that would count twice.
    ///
    /// # Errors
    ///
    /// As for [`ScanOdometry::step`]. Nothing has changed then.
    pub fn step(
        &mut self,
        scan: &LaserScan<'_>,
        pose_at: impl Fn(Micros) -> PlanarPose,
    ) -> Result<Whereabouts, NavError> {
        let points = ScanPoints::straighten(scan, &self.config.odometry.mounting, &pose_at)?;
        let there = Place::new(&pose_at(points.taken_at()));
        let motion = self.odometry.follow(&points, there)?;
        let told = self.there.unwrap_or(there).to(&there);
        self.there = Some(there);
        let moved = self.config.drift().moved(motion.as_ref(), &told);
        self.since = self.since.then(&moved.place);
        let is_look = is_beyond(&self.since, NEXT_LOOK);
        if is_look {
            self.since = Place::HERE;
        }
        // A scan that sees nothing says nothing.
        let is_seeing = points.points().len() >= FEWEST;
        for guess in &mut self.guesses {
            guess.at = guess.at.then(&moved);
            if is_seeing {
                guess.look(&points, &self.walls, &self.field, is_look, &self.config);
            }
        }
        self.leave_out();
        self.searched = self.searched.saturating_add(1);
        if is_seeing && self.guesses.is_empty() && self.searched >= SEARCH_EVERY {
            self.search(&points);
        }
        Ok(self.whereabouts())
    }

    /// Drops the places that don't fit, and those that are the same as a better one.
    fn leave_out(&mut self) {
        let best = self.guesses.iter().map(|guess| guess.support).fold(0.0, f64::max);
        self.guesses.retain(|guess| {
            let is_worse = guess.looks >= LOOKS && guess.support < best - CLEARLY;
            guess.misfits < MOST_MISFITS && !is_worse
        });
        self.guesses.sort_by(|one, other| other.support.total_cmp(&one.support));
        let mut kept: Vec<Guess> = Vec::new();
        for guess in &self.guesses {
            if !kept.iter().any(|other| is_same(&guess.at.place, &other.at.place)) {
                kept.push(*guess);
            }
        }
        self.guesses = kept;
    }

    /// Looks everywhere.
    fn search(&mut self, points: &ScanPoints) {
        self.searched = 0;
        let fits = self
            .field
            .search(points.points(), &self.everywhere, LEAST_SCORE, NEARLY, MOST_PLACES);
        self.guesses = fits
            .iter()
            .filter_map(|fit| {
                let found = match_points(points.points(), &self.walls, WallsFrom::Cells, fit.place)?;
                (found.overlap >= self.config.smallest_overlap).then(|| Guess {
                    at: Uncertain {
                        place: found.place,
                        covariance: covariance_of(&found.information, UNKNOWN),
                    },
                    support: found.overlap,
                    looks: 0,
                    misfits: 0,
                })
            })
            .collect();
        self.since = Place::HERE;
        self.leave_out();
    }

    /// Where the robot is, as far as it knows.
    pub fn whereabouts(&self) -> Whereabouts {
        match self.guesses.as_slice() {
            [] => Whereabouts::Lost,
            [one] if one.looks >= LOOKS && one.misfits < BRIEF => Whereabouts::Found(self.located(one)),
            many => Whereabouts::Unsure(many.len()),
        }
    }

    /// Where it may be, the likeliest first.
    pub fn guesses(&self) -> impl Iterator<Item = Located> + '_ {
        self.guesses.iter().map(|guess| self.located(guess))
    }

    fn located(&self, guess: &Guess) -> Located {
        let mut place = guess.at.place;
        place.heading = wrapped(place.heading);
        Located {
            pose: place.pose(),
            covariance: guess.at.covariance + self.config.map_covariance(),
        }
    }

    /// Where something that is at `pose` on the map is in the axes of the other source of motion, if the robot knows where it is.
    /// An autopilot that steers by those gets its goals this way. Ask again after each scan.
    pub fn from_map(&self, pose: &PlanarPose) -> Option<PlanarPose> {
        let here = Place::new(&self.whereabouts().located()?.pose);
        Some(self.there?.then(&here.to(&Place::new(pose))).pose())
    }
}

impl Guess {
    /// Compares a scan with the walls around here, and corrects the place.
    fn look(&mut self, points: &ScanPoints, walls: &Surfaces, field: &Field, is_look: bool, config: &LocalizerConfig) {
        let found = match_points(points.points(), walls, WallsFrom::Cells, self.at.place);
        let overlap = found.map_or(0.0, |found| found.overlap);
        if is_look {
            self.support += NEW * (overlap - self.support);
        }
        let fit = match found.filter(|found| found.overlap >= config.smallest_overlap) {
            Some(found) => self.correct(&found, &config.map_covariance()),
            None => self.hidden(points, field),
        };
        match fit {
            Fit::Taken => {
                self.misfits = 0;
                if is_look {
                    self.looks = self.looks.saturating_add(1);
                }
            }
            Fit::Off | Fit::Hidden => {}
            Fit::Not => self.misfits = self.misfits.saturating_add(1),
        }
    }

    /// What it means that too few points are on walls: something is in front of them, or the beams go through walls.
    fn hidden(&self, points: &ScanPoints, field: &Field) -> Fit {
        let lidar = self.at.place.out_of(points.sensor());
        let through = points
            .points()
            .iter()
            .filter(|point| field.is_wall_between(lidar, self.at.place.out_of(**point)));
        let share = through.count() as f64 / points.points().len() as f64;
        if share < MOST_THROUGH { Fit::Hidden } else { Fit::Not }
    }

    /// Takes the match into account, unless it is too far off.
    fn correct(&mut self, found: &Match, map: &Matrix3<f64>) -> Fit {
        let off = found.place.position - self.at.place.position;
        let off = Vector3::new(off.x, off.y, wrapped(found.place.heading - self.at.place.heading));
        let measured = covariance_of(&found.information, UNKNOWN);
        let both = self.at.covariance + measured;
        let Some(inverse) = both.try_inverse() else {
            return Fit::Not;
        };
        if off.dot(&(inverse * off)) > TOO_FAR {
            let with_map = (both + map).try_inverse();
            let is_near = with_map.is_some_and(|inverse| off.dot(&(inverse * off)) <= TOO_FAR);
            return if is_near { Fit::Off } else { Fit::Not };
        }
        let gain = self.at.covariance * inverse;
        let step = gain * off;
        self.at.place.position += step.xy();
        self.at.place.heading += step.z;
        let left = Matrix3::identity() - gain;
        self.at.covariance = left * self.at.covariance * left.transpose() + gain * measured * gain.transpose();
        Fit::Taken
    }
}

/// How a match fits to a guess.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Fit {
    /// It has corrected the place.
    Taken,
    /// It is off by more than the two say that they can be, but not by more than the walls of the map can be. Scans that see the same wall, or
    /// the same box beside it, are all off by the same, so the guess is less sure than it says. It isn't taken, but the guess may
    /// still be right. If it goes on like that, the guess gets less sure from scan to scan, until a match is taken.
    Off,
    /// It says nothing, because something that isn't on the map hides the walls.
    Hidden,
    /// The robot isn't there.
    Not,
}

fn is_beyond(moved: &Place, (way, turn): (f64, f64)) -> bool {
    moved.position.norm() > way || moved.heading.abs() > turn
}

fn is_same(one: &Place, other: &Place) -> bool {
    !is_beyond(&one.to(other), SAME)
}

/// Where to look for the robot on the whole map.
fn field_of(points: &[Vector2<f64>]) -> Result<(Field, Region), NavError> {
    let low = points
        .iter()
        .copied()
        .reduce(|low, point| low.inf(&point))
        .unwrap_or_default();
    let high = points
        .iter()
        .copied()
        .reduce(|high, point| high.sup(&point))
        .unwrap_or_default();
    let everywhere = Region {
        middle: Place {
            position: low.lerp(&high, 0.5),
            heading: 0.0,
        },
        reach: (high - low) / 2.0,
        turn: std::f64::consts::PI,
    };
    let sides = [1.0, 2.0, 4.0, 8.0].map(|times| times * CELL);
    let field = sides.into_iter().find_map(|side| Field::new(points, side));
    let field = field.ok_or(NavError::Invalid {
        what: "map that is too large",
    })?;
    Ok((field, everywhere))
}

#[cfg(test)]
mod tests {
    use super::{CELL, Fit, Guess, LocalizerConfig};
    use crate::map::ScanPoints;
    use crate::map::matching::Match;
    use crate::map::place::{Place, Uncertain};
    use crate::map::search::Field;
    use strapdown::Micros;
    use strapdown::nalgebra::{Matrix3, Vector2};

    /// A robot that has matched many scans to the same walls, and so is sure to a few millimetres.
    fn sure() -> Guess {
        Guess {
            at: Uncertain {
                place: Place::HERE,
                covariance: Matrix3::from_diagonal_element(4e-6),
            },
            support: 0.8,
            looks: 10,
            misfits: 0,
        }
    }

    fn match_at(north: f64) -> Match {
        Match {
            place: Place {
                position: Vector2::new(north, 0.0),
                heading: 0.0,
            },
            information: Matrix3::from_diagonal_element(1.0 / 4e-6),
            overlap: 0.8,
        }
    }

    #[test]
    fn a_match_that_is_off_by_the_error_of_the_map_does_not_speak_against_the_place() {
        let map = LocalizerConfig::default().map_covariance();
        let fit = |north| sure().correct(&match_at(north), &map);
        assert_eq!([0.005, 0.04, 0.2].map(fit), [Fit::Taken, Fit::Off, Fit::Not]);
    }

    #[test]
    fn beams_begin_at_the_lidar_and_not_in_the_middle_of_the_robot() {
        // The front of the robot looks out of a door. A wall is to the right of the door, and a box farther to the right in the corridor.
        let wall: Vec<_> = (4..60).map(|east| Vector2::new(0.3, f64::from(east) * 0.05)).collect();
        let field = Field::new(&wall, CELL).unwrap();
        let on_box: Vec<_> = (0..30)
            .map(|north| Vector2::new(0.6 + f64::from(north) * 0.02, 1.5))
            .collect();
        let seen_from = |ahead| ScanPoints::from_parts(Micros(0), Vector2::new(ahead, 0.0), on_box.clone());
        assert_eq!(sure().hidden(&seen_from(0.5), &field), Fit::Hidden);
        assert_eq!(sure().hidden(&seen_from(0.0), &field), Fit::Not);
    }
}
