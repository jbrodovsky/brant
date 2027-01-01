//! All that is around a vehicle, in one description for every kind of vehicle.

use std::fmt;
use std::path::Path;

use serde::{Deserialize, Serialize};
use strapdown::PlanarPose;
use strapdown::nalgebra::{Rotation2, Vector2, Vector3};
use strapdown::uom::si::f64::Length;
use strapdown::uom::si::length::meter;

use crate::world::geometry::{Place, Wall, goes_through};
use crate::world::terrain::Terrain;
use crate::world::{FloorPlan, WorldError};

/// What is around a vehicle: walls, pillars, buildings, hills and the water.
///
/// A flight, a drive and a trip on the water all take the same description, and each vehicle meets what is in its way.
///
/// **Places are metres north and east of an origin, and heights are metres above it.** Whoever uses a description says where
/// its origin is: in a room, that is the origin of the floor plan or of the local frame, and on the Earth, the place where the
/// simulation starts. A `bottom_m` that is left out is below everything, and a `top_m` that is left out is above everything.
///
/// # Files
///
/// It is a TOML file, in which everything can be left out:
///
/// ```
/// use brant::world::Surroundings;
///
/// let yard = Surroundings::from_toml(
///     r#"
///     name = "a yard"
///
///     [[wall]]        # A line with any number of corners.
///     name = "fence"
///     corners_m = [[0, 0], [20, 0], [20, 30]]
///     top_m = 2
///
///     [[pillar]]      # Round.
///     north_m = 10
///     east_m = 5
///     radius_m = 0.3
///
///     [[block]]       # An area with straight sides, such as a building, a table or a quay.
///     corners_m = [[4, 10], [6, 10], [6, 14], [4, 14]]
///     bottom_m = 0.7
///     top_m = 0.75
///
///     [[hill]]        # Round, and as high as its top in the middle.
///     north_m = 500
///     east_m = 200
///     height_m = 80
///     width_m = 600
///
///     [water]
///     current = { to_north_m_s = 0.2, to_east_m_s = 0 }
///     waves = { height_m = 0.3, period_s = 3, towards_deg = 90 }
///     "#,
/// )?;
/// assert_eq!(yard.block.len(), 1);
/// assert_eq!(Surroundings::from_toml(&yard.to_toml()?)?, yard);
/// # Ok::<(), brant::world::WorldError>(())
/// ```
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Surroundings {
    /// What they are called.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub name: String,
    /// Walls that are too thin for a thickness.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub wall: Vec<Screen>,
    /// Round things that stand upright.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub pillar: Vec<Pillar>,
    /// Things with straight upright sides, and with a level bottom and top.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub block: Vec<Block>,
    /// Round hills on ground that is level.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub hill: Vec<Hill>,
    /// Real ground in place of the level one, for a flight on the Earth. `None` is level ground.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub terrain: Option<Terrain>,
    /// How the water moves. `None` is still water, or none.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub water: Option<MovingWater>,
}

/// A thin wall along a line with any number of corners.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Screen {
    /// What it is called.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub name: Option<String>,
    /// How far north and how far east each corner is.
    pub corners_m: Vec<[f64; 2]>,
    /// Where it begins.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bottom_m: Option<f64>,
    /// Where it ends.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub top_m: Option<f64>,
}

/// Something round that stands upright.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Pillar {
    /// What it is called.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub name: Option<String>,
    /// How far north its middle is.
    pub north_m: f64,
    /// How far east its middle is.
    pub east_m: f64,
    /// Its radius.
    pub radius_m: f64,
    /// Where it begins.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bottom_m: Option<f64>,
    /// Where it ends.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub top_m: Option<f64>,
}

/// What is above an area with straight sides.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Block {
    /// What it is called.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub name: Option<String>,
    /// How far north and how far east each corner is. The last one is joined to the first.
    pub corners_m: Vec<[f64; 2]>,
    /// Where it begins.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bottom_m: Option<f64>,
    /// Where it ends.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub top_m: Option<f64>,
}

/// A round hill. It gets lower from its top on, and ends level with the ground around it, which is at zero without a
/// [`Terrain`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Hill {
    /// What it is called.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub name: Option<String>,
    /// How far north its top is.
    pub north_m: f64,
    /// How far east its top is.
    pub east_m: f64,
    /// How high its top is.
    pub height_m: f64,
    /// From one side of its foot to the other.
    pub width_m: f64,
}

/// How the water moves.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MovingWater {
    /// How it flows.
    #[serde(default)]
    pub current: Current,
    /// Its waves, if it has any.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub waves: Option<WavesTowards>,
}

/// Water that flows everywhere alike.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Current {
    /// How fast it flows to the north, in m/s.
    pub to_north_m_s: f64,
    /// How fast it flows to the east, in m/s.
    pub to_east_m_s: f64,
}

/// Waves that all go the same way.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WavesTowards {
    /// The mean height of the highest third of them, from trough to crest, in metres.
    pub height_m: f64,
    /// The time from one crest to the next of the strongest ones, in seconds.
    pub period_s: f64,
    /// Where they go, in degrees clockwise from north.
    pub towards_deg: f64,
}

/// The room that a vehicle takes up.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Body {
    /// What it covers, seen from above.
    pub footprint: Footprint,
    /// How far it reaches below the point that its pose describes.
    pub below: Length,
    /// How far it reaches above it.
    pub above: Length,
}

/// What a vehicle covers, seen from above.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Footprint {
    /// A circle with this radius.
    Round(Length),
    /// A box.
    Box {
        /// How far it reaches ahead, and as far behind.
        ahead: Length,
        /// How far it reaches to each side.
        aside: Length,
    },
}

/// Something that a vehicle touches. It prints as what that is.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Touched {
    /// The section of the file that describes it.
    pub kind: &'static str,
    /// Which one it is of its kind, counted from 1.
    pub number: usize,
    /// What it is called.
    pub name: Option<String>,
}

impl fmt::Display for Touched {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} {}", self.kind, self.number)?;
        self.name.as_ref().map_or(Ok(()), |name| write!(f, " ({name})"))
    }
}

/// What is wrong with a part of [`Surroundings`].
#[derive(Clone, Debug, PartialEq, Eq, thiserror::Error)]
#[error("`{part}`: {problem}")]
pub struct SurroundingsError {
    /// The section, with its number if there can be several.
    pub part: String,
    /// What is wrong with it.
    pub problem: &'static str,
}

/// Something upright: where it stands, and between which heights.
pub(super) struct Upright<'a> {
    kind: &'static str,
    number: usize,
    name: &'a Option<String>,
    shape: Shape<'a>,
    /// Its bottom and its top.
    heights: [f64; 2],
}

enum Shape<'a> {
    /// Joined corners, and whether what is inside belongs to it.
    Corners(&'a [[f64; 2]], bool),
    Circle(Vector2<f64>, f64),
}

/// How many sides stand for a circle where only straight walls will do.
const SIDES_OF_A_CIRCLE: u32 = 32;

/// Whether something between these heights is also between two others.
fn is_between(heights: [f64; 2], [bottom, top]: [f64; 2]) -> bool {
    heights[0] <= top && heights[1] >= bottom
}

impl Upright<'_> {
    fn is_between(&self, reach: [f64; 2]) -> bool {
        is_between(self.heights, reach)
    }

    /// Whether `place` is inside it, seen from above.
    fn surrounds(&self, place: Vector2<f64>) -> bool {
        match self.shape {
            Shape::Corners(corners, is_filled) => is_filled && surrounds(corners, place),
            Shape::Circle(middle, radius) => (place - middle).norm() <= radius,
        }
    }

    fn is_touched_by(&self, body: &Body, place: &Place) -> bool {
        match self.shape {
            Shape::Corners(corners, is_filled) => {
                let mut sides = sides(corners, is_filled);
                sides.any(|side| body.footprint.reaches_wall(place, &side)) || self.surrounds(place.position)
            }
            Shape::Circle(middle, radius) => body.footprint.reaches(place, middle, radius),
        }
    }

    /// The same for many rays.
    pub(super) fn as_solid(&self) -> Solid {
        let lid = match self.shape {
            Shape::Corners(corners, true) => Some(Lid::Corners(corners.to_vec())),
            Shape::Corners(_, false) => None,
            Shape::Circle(middle, radius) => Some(Lid::Circle(middle, radius)),
        };
        Solid {
            walls: self.walls(),
            lid,
            heights: self.heights,
        }
    }

    /// Its sides as walls.
    fn walls(&self) -> Vec<Wall> {
        match self.shape {
            Shape::Corners(corners, is_filled) => sides(corners, is_filled).collect(),
            Shape::Circle(middle, radius) => round(middle, radius),
        }
    }

    fn touched(&self) -> Touched {
        Touched {
            kind: self.kind,
            number: self.number,
            name: self.name.clone(),
        }
    }
}

/// Something upright as its sides, its top and its bottom.
#[derive(Clone, Debug)]
pub(super) struct Solid {
    walls: Vec<Wall>,
    /// What its top and its bottom look like from above. `None` for a wall without a thickness.
    lid: Option<Lid>,
    heights: [f64; 2],
}

#[derive(Clone, Debug)]
enum Lid {
    Corners(Vec<[f64; 2]>),
    Circle(Vector2<f64>, f64),
}

impl Solid {
    /// How far a ray goes until it meets this, the direction that points out of it there, and where that is on its surface. All are in
    /// metres north, east and up, and `direction` is one metre long.
    pub(super) fn first_hit(
        &self,
        origin: Vector3<f64>,
        direction: Vector3<f64>,
    ) -> Option<(f64, Vector3<f64>, Vector2<f64>)> {
        let sides = self.walls.iter().zip(1_u32..).filter_map(|(wall, number)| {
            let level = direction.xy().norm();
            let distance = wall.distance_along(origin.xy(), direction.xy() / level)? / level;
            let place = origin + direction * distance;
            let [bottom, top] = self.heights;
            let along = wall.to - wall.from;
            let normal = Vector3::new(-along.y, along.x, 0.0).normalize();
            let on_surface = Vector2::new((place.xy() - wall.from).norm() + 100.0 * f64::from(number), place.z);
            // A ray can come from either side.
            let outwards = -normal * normal.dot(&direction).signum();
            (bottom..=top)
                .contains(&place.z)
                .then_some((distance, outwards, on_surface))
        });
        let lids = self.heights.iter().filter_map(|height| {
            let distance = (height - origin.z) / direction.z;
            let place = (origin + direction * distance).xy();
            let is_met = distance.is_finite() && distance >= 0.0 && self.lid.as_ref()?.covers(place);
            is_met.then(|| (distance, Vector3::z() * -direction.z.signum(), place))
        });
        sides.chain(lids).min_by(|one, other| one.0.total_cmp(&other.0))
    }
}

impl Lid {
    fn covers(&self, place: Vector2<f64>) -> bool {
        match self {
            Self::Corners(corners) => surrounds(corners, place),
            Self::Circle(middle, radius) => (place - middle).norm() <= *radius,
        }
    }
}

/// The lines from each corner to the next one, and from the last to the first if it `is_closed`.
fn sides(corners: &[[f64; 2]], is_closed: bool) -> impl Iterator<Item = Wall> + '_ {
    let closing = corners.last().zip(corners.first()).filter(|_| is_closed);
    corners
        .iter()
        .zip(corners.iter().skip(1))
        .chain(closing)
        .map(|(from, to)| Wall {
            from: Vector2::from(*from),
            to: Vector2::from(*to),
        })
}

/// A circle as short walls that touch it from outside.
fn round(middle: Vector2<f64>, radius: f64) -> Vec<Wall> {
    let angle = std::f64::consts::TAU / f64::from(SIDES_OF_A_CIRCLE);
    let outside = radius / libm::cos(angle / 2.0);
    let corner = |number: u32| middle + crate::world::geometry::towards(angle * f64::from(number)) * outside;
    (0..SIDES_OF_A_CIRCLE)
        .map(|number| Wall {
            from: corner(number),
            to: corner(number.saturating_add(1)),
        })
        .collect()
}

/// Whether `place` is inside these joined corners. The way from it straight to the east then crosses an odd number of sides.
fn surrounds(corners: &[[f64; 2]], place: Vector2<f64>) -> bool {
    let is_crossed = |side: &Wall| {
        let is_beside = (side.from.x > place.x) != (side.to.x > place.x);
        let part = (place.x - side.from.x) / (side.to.x - side.from.x);
        is_beside && part.mul_add(side.to.y - side.from.y, side.from.y) > place.y
    };
    sides(corners, true).filter(is_crossed).count() % 2 == 1
}

impl Footprint {
    fn reaches_wall(&self, place: &Place, wall: &Wall) -> bool {
        match self {
            Self::Round(radius) => (wall.nearest(place.position) - place.position).norm() <= radius.get::<meter>(),
            Self::Box { ahead, aside } => {
                let corner = Vector2::new(ahead.get::<meter>(), aside.get::<meter>());
                let turned = Rotation2::new(-place.heading);
                let seen = |point: Vector2<f64>| turned * (point - place.position);
                goes_through(seen(wall.from), seen(wall.to), -corner, corner)
            }
        }
    }

    /// Whether it reaches a circle.
    fn reaches(&self, place: &Place, middle: Vector2<f64>, radius: f64) -> bool {
        let seen = Rotation2::new(-place.heading) * (middle - place.position);
        let (nearest, reach) = match self {
            Self::Round(own) => (Vector2::zeros(), own.get::<meter>()),
            Self::Box { ahead, aside } => {
                let [ahead, aside] = [ahead, aside].map(Length::get::<meter>);
                let nearest = Vector2::new(seen.x.clamp(-ahead, ahead), seen.y.clamp(-aside, aside));
                (nearest, 0.0)
            }
        };
        (seen - nearest).norm() <= radius + reach
    }

    fn is_possible(&self) -> bool {
        let sizes = match self {
            Self::Round(radius) => [*radius; 2],
            Self::Box { ahead, aside } => [*ahead, *aside],
        };
        sizes.iter().all(|size| size.is_finite() && *size > Length::default())
    }
}

impl Body {
    /// Between which heights it is with the point of its pose at `height`. `None` if one of them isn't finite, or if it takes up no
    /// room.
    fn reach_at(&self, height: Length) -> Option<[f64; 2]> {
        let [bottom, top] = [height - self.below, height + self.above].map(|height| height.get::<meter>());
        let is_possible = self.footprint.is_possible() && bottom.is_finite() && top.is_finite() && bottom <= top;
        is_possible.then_some([bottom, top])
    }
}

impl Hill {
    /// How far it rises above the ground around it at a place, north and east in metres.
    pub fn height_at(&self, place: Vector2<f64>) -> f64 {
        let from_top = (place - Vector2::new(self.north_m, self.east_m)).norm();
        let part = from_top / (self.width_m / 2.0);
        let flatness = part.mul_add(-part, 1.0).max(0.0);
        self.height_m * flatness * flatness
    }
}

/// The heights between which something is.
fn heights(bottom: Option<f64>, top: Option<f64>) -> [f64; 2] {
    [bottom.unwrap_or(f64::NEG_INFINITY), top.unwrap_or(f64::INFINITY)]
}

impl Surroundings {
    /// Reads a description from the text of a TOML file. The files of a [`Terrain`] are then relative to the folder in which the
    /// program runs.
    ///
    /// # Errors
    ///
    /// Returns [`WorldError::Toml`] if the text isn't such a description, the errors of [`load`](Self::load) for the files of a
    /// [`Terrain`], and otherwise the error of [`check`](Self::check).
    pub fn from_toml(text: &str) -> Result<Self, WorldError> {
        Self::from_toml_in(text, Path::new(""))
    }

    /// The same with the files of a [`Terrain`] relative to `folder`.
    fn from_toml_in(text: &str, folder: &Path) -> Result<Self, WorldError> {
        let mut surroundings: Self = toml::from_str(text)?;
        surroundings.check()?;
        if let Some(terrain) = &mut surroundings.terrain {
            terrain.read(folder)?;
        }
        Ok(surroundings)
    }

    /// Reads a description from a TOML file.
    ///
    /// # Errors
    ///
    /// Returns [`WorldError::Read`] if the file or one that it names can't be read, [`WorldError::Picture`] if such a one isn't a
    /// picture, and otherwise the errors of [`from_toml`](Self::from_toml).
    pub fn load(path: impl AsRef<Path>) -> Result<Self, WorldError> {
        let path = path.as_ref();
        let folder = path.parent().unwrap_or(path);
        Self::from_toml_in(&crate::world::error::read(path)?, folder)
    }

    /// The text of a file from which the same description can be read, bit for bit.
    ///
    /// # Errors
    ///
    /// Returns [`WorldError::Write`] if TOML has no word for something in it.
    pub fn to_toml(&self) -> Result<String, WorldError> {
        Ok(toml::to_string(self)?)
    }

    /// Checks that every number can be used.
    ///
    /// # Errors
    ///
    /// Returns a [`SurroundingsError`] with the first part that can't be, and why.
    pub fn check(&self) -> Result<(), SurroundingsError> {
        for upright in self.solids() {
            upright.check().map_err(|problem| SurroundingsError {
                part: format!("[[{}]] number {}", upright.kind, upright.number),
                problem,
            })?;
        }
        for (number, hill) in (1..).zip(&self.hill) {
            hill.check().map_err(|problem| SurroundingsError {
                part: format!("[[hill]] number {number}"),
                problem,
            })?;
        }
        if let Some(terrain) = &self.terrain {
            terrain.check().map_err(|problem| SurroundingsError {
                part: "[terrain]".into(),
                problem,
            })?;
        }
        self.water
            .map_or(Ok(()), |water| water.check())
            .map_err(|problem| SurroundingsError {
                part: "[water]".into(),
                problem,
            })
    }

    /// The same with the walls of `plan`, which reach up to any height.
    #[must_use]
    pub fn with_walls_of(mut self, plan: &FloorPlan) -> Self {
        self.wall.extend(plan.walls().iter().map(|wall| Screen {
            name: None,
            corners_m: vec![wall.from.into(), wall.to.into()],
            bottom_m: None,
            top_m: None,
        }));
        self
    }

    /// The first thing that `body` touches at `pose`, with the point that the pose describes at `height`. `None` if there is
    /// nothing, and also if a number of the pose, the height or the body isn't finite.
    ///
    /// **It only looks at this moment.** So ask often enough that the vehicle can't jump through a wall, such as every 10 ms.
    /// It takes the vehicle to be level, and looks for a hill only below its middle. The ground itself, with its
    /// [`terrain`](Self::terrain), is no obstacle: a vehicle can stand on it.
    pub fn touched_by(&self, body: &Body, pose: &PlanarPose, height: Length) -> Option<Touched> {
        self.solid_touched_by(body, pose, height).or_else(|| {
            let [bottom, _] = body.reach_at(height)?;
            let place = Place::new(pose);
            place.is_finite().then(|| self.hill_below(place.position, bottom))?
        })
    }

    /// The same without the hills, for a vehicle on a level floor.
    pub fn solid_touched_by(&self, body: &Body, pose: &PlanarPose, height: Length) -> Option<Touched> {
        let place = Place::new(pose);
        let reach = body.reach_at(height).filter(|_| place.is_finite())?;
        self.solids()
            .find(|solid| solid.is_between(reach) && solid.is_touched_by(body, &place))
            .map(|solid| solid.touched())
    }

    /// What of the pillars and the blocks is anywhere between two heights. These have an inside, and a wall has none.
    pub(super) fn filled_between(&self, bottom: Length, top: Length) -> Self {
        let reach = [bottom, top].map(|height| height.get::<meter>());
        let is_there = |bottom, top| is_between(heights(bottom, top), reach);
        let pillars = self.pillar.iter();
        let blocks = self.block.iter();
        Self {
            pillar: pillars
                .filter(|pillar| is_there(pillar.bottom_m, pillar.top_m))
                .cloned()
                .collect(),
            block: blocks
                .filter(|block| is_there(block.bottom_m, block.top_m))
                .cloned()
                .collect(),
            ..Self::default()
        }
    }

    /// Whether a place is inside a pillar or a block, whatever their heights are.
    pub(super) fn surround(&self, place: Vector2<f64>) -> bool {
        self.solids().any(|solid| solid.surrounds(place))
    }

    /// The first hill that is higher at `place` than `height`. The ground around the hills is none of them.
    fn hill_below(&self, place: Vector2<f64>, height: f64) -> Option<Touched> {
        let level = self.terrain_at(place);
        let is_higher = |hill: &Hill| {
            let rise = hill.height_at(place);
            rise > 0.0 && level + rise >= height
        };
        let (number, hill) = (1..).zip(&self.hill).find(|(_, hill)| is_higher(hill))?;
        Some(Touched {
            kind: "hill",
            number,
            name: hill.name.clone(),
        })
    }

    /// How high the ground is at a place, north and east in metres: that of the terrain, or zero, and on it the highest hill
    /// there.
    pub fn ground_at(&self, place: Vector2<f64>) -> f64 {
        let hills = self.hill.iter().map(|hill| hill.height_at(place));
        self.terrain_at(place) + hills.fold(0.0, f64::max)
    }

    /// How much the ground rises over a metre at most, with its hills.
    pub(super) fn steepness(&self) -> f64 {
        // The steepest place of a hill is at 1/sqrt(3) of the way to its foot.
        let steepest = |hill: &Hill| 16.0 / (3.0 * 3.0f64.sqrt()) * hill.height_m / hill.width_m;
        let hills = self.hill.iter().map(steepest).fold(0.0, f64::max);
        self.terrain.as_ref().map_or(0.0, Terrain::steepness) + hills
    }

    /// How high the ground is there without the hills: that of the terrain, or zero.
    pub fn terrain_at(&self, place: Vector2<f64>) -> f64 {
        self.terrain.as_ref().map_or(0.0, |terrain| terrain.height_at(place))
    }

    /// What of the walls, pillars and blocks is anywhere between two heights, as walls seen from above. A robot in rooms meets
    /// these.
    pub fn walls_between(&self, bottom: Length, top: Length) -> Vec<Wall> {
        let reach = [bottom, top].map(|height| height.get::<meter>());
        self.solids()
            .filter(|solid| solid.is_between(reach))
            .flat_map(|solid| solid.walls())
            .collect()
    }

    /// Whatever stands there, but the hills.
    pub(super) fn solids(&self) -> impl Iterator<Item = Upright<'_>> {
        let walls = (1..).zip(&self.wall).map(|(number, wall)| Upright {
            kind: "wall",
            number,
            name: &wall.name,
            shape: Shape::Corners(&wall.corners_m, false),
            heights: heights(wall.bottom_m, wall.top_m),
        });
        let pillars = (1..).zip(&self.pillar).map(|(number, pillar)| Upright {
            kind: "pillar",
            number,
            name: &pillar.name,
            shape: Shape::Circle(Vector2::new(pillar.north_m, pillar.east_m), pillar.radius_m),
            heights: heights(pillar.bottom_m, pillar.top_m),
        });
        let blocks = (1..).zip(&self.block).map(|(number, block)| Upright {
            kind: "block",
            number,
            name: &block.name,
            shape: Shape::Corners(&block.corners_m, true),
            heights: heights(block.bottom_m, block.top_m),
        });
        walls.chain(pillars).chain(blocks)
    }
}

impl Upright<'_> {
    fn check(&self) -> Result<(), &'static str> {
        let [bottom, top] = self.heights;
        // An infinity stands for a height that was left out, and nobody means the other one.
        if bottom.is_nan() || top.is_nan() || bottom >= top {
            return Err("its bottom isn't below its top");
        }
        match self.shape {
            Shape::Corners(corners, is_filled) => {
                if corners.len() < if is_filled { 3 } else { 2 } {
                    return Err("it has too few corners");
                }
                let is_finite = corners.iter().flatten().all(|number| number.is_finite());
                is_finite.then_some(()).ok_or("a corner isn't at a finite place")
            }
            Shape::Circle(middle, radius) => {
                let is_possible = middle.iter().all(|number| number.is_finite()) && radius.is_finite() && radius > 0.0;
                is_possible
                    .then_some(())
                    .ok_or("it needs a finite place, and a radius of more than zero")
            }
        }
    }
}

impl Hill {
    fn check(&self) -> Result<(), &'static str> {
        let numbers = [self.north_m, self.east_m, self.height_m, self.width_m];
        let is_possible = numbers.iter().all(|number| number.is_finite()) && self.height_m >= 0.0 && self.width_m > 0.0;
        is_possible
            .then_some(())
            .ok_or("it needs a finite place, a height that isn't below zero, and a width of more than zero")
    }
}

impl MovingWater {
    fn check(&self) -> Result<(), &'static str> {
        let current = [self.current.to_north_m_s, self.current.to_east_m_s];
        if !current.iter().all(|number| number.is_finite()) {
            return Err("the current isn't a finite speed");
        }
        let is_possible = self.waves.is_none_or(|waves| {
            let is_finite = [waves.height_m, waves.period_s, waves.towards_deg]
                .iter()
                .all(|number| number.is_finite());
            is_finite && waves.height_m >= 0.0 && waves.period_s > 0.0
        });
        is_possible
            .then_some(())
            .ok_or("the waves need a height that isn't below zero, and a period of more than zero")
    }
}

#[cfg(test)]
mod tests {
    use super::{Block, Body, Footprint, Surroundings, Touched};
    use crate::world::{FloorPlan, WorldError};
    use strapdown::PlanarPose;
    use strapdown::nalgebra::Vector2;
    use strapdown::uom::si::angle::degree;
    use strapdown::uom::si::f64::{Angle, Length};
    use strapdown::uom::si::length::meter;

    fn metres(number: f64) -> Length {
        Length::new::<meter>(number)
    }

    fn at(north: f64, east: f64, heading: f64) -> PlanarPose {
        PlanarPose {
            north: metres(north),
            east: metres(east),
            heading: Angle::new::<degree>(heading),
        }
    }

    /// A round vehicle of 0.5 m that reaches 0.2 m down and 0.1 m up.
    fn copter() -> Body {
        Body {
            footprint: Footprint::Round(metres(0.5)),
            below: metres(0.2),
            above: metres(0.1),
        }
    }

    /// A box of 4 by 2 m.
    fn boat() -> Body {
        Body {
            footprint: Footprint::Box {
                ahead: metres(2.0),
                aside: metres(1.0),
            },
            below: metres(0.5),
            above: metres(1.0),
        }
    }

    fn yard() -> Surroundings {
        Surroundings::from_toml(
            r#"
            [[wall]]
            name = "north"
            corners_m = [[10, -10], [10, 10]]
            top_m = 2.5
            [[pillar]]
            north_m = 0
            east_m = 5
            radius_m = 1
            [[block]]
            name = "table"
            corners_m = [[-10, -4], [-2, -4], [-2, 4], [-10, 4]]
            bottom_m = 0.7
            top_m = 0.8
            [[hill]]
            north_m = 100
            east_m = 0
            height_m = 20
            width_m = 100
            "#,
        )
        .unwrap()
    }

    fn touched(body: &Body, pose: &PlanarPose, height: f64) -> Option<String> {
        let touched = yard().touched_by(body, pose, metres(height));
        touched.map(|touched| touched.to_string())
    }

    #[test]
    fn a_vehicle_touches_what_is_at_its_height() {
        for (north, east, height, expected) in [
            (0.0, 0.0, 1.0, None),
            (9.4, 0.0, 1.0, None),
            (9.6, 0.0, 1.0, Some("wall 1 (north)")),
            // Over the wall, but for its feet.
            (9.6, 0.0, 2.71, None),
            (9.6, 0.0, 2.69, Some("wall 1 (north)")),
            // Beside its end.
            (10.0, 10.6, 1.0, None),
            (0.0, 3.4, 1.0, None),
            (0.0, 3.6, 50.0, Some("pillar 1")),
            // Under the table, in it and over it, far from its sides.
            (-6.0, 0.0, 0.5, None),
            (-6.0, 0.0, 0.7, Some("block 1 (table)")),
            (-6.0, 0.0, 1.1, None),
            (100.0, 0.0, 20.1, Some("hill 1")),
            (100.0, 0.0, 20.3, None),
            // At its foot, and on the level ground.
            (149.0, 0.0, 0.0, Some("hill 1")),
            (151.0, 0.0, 0.0, None),
            (f64::NAN, 0.0, 1.0, None),
        ] {
            let found = touched(&copter(), &at(north, east, 0.0), height);
            assert_eq!(found.as_deref(), expected, "{north} {east} {height}");
        }
    }

    #[test]
    fn a_box_touches_with_its_corners_and_its_sides() {
        for (north, east, heading, expected) in [
            (7.9, 0.0, 0.0, None),
            (8.1, 0.0, 0.0, Some("wall 1 (north)")),
            (8.1, 0.0, 90.0, None),
            (8.1, 0.0, 45.0, Some("wall 1 (north)")),
            (0.0, 2.9, 0.0, None),
            (0.0, 3.1, 0.0, Some("pillar 1")),
            (0.0, 2.1, 90.0, Some("pillar 1")),
            // The corner of the box is beside the pillar.
            (-2.8, 3.1, 0.0, None),
        ] {
            let found = touched(&boat(), &at(north, east, heading), 1.5);
            assert_eq!(found.as_deref(), expected, "{north} {east} {heading}");
        }
    }

    #[test]
    fn what_is_nowhere_touches_nothing() {
        for body in [copter(), boat()] {
            for nowhere in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
                for (north, east, heading, height) in [
                    (nowhere, 0.0, 0.0, 1.0),
                    (10.0, nowhere, 0.0, 1.0),
                    (10.0, 0.0, nowhere, 1.0),
                    (10.0, 0.0, 0.0, nowhere),
                    (0.0, 5.0, 0.0, nowhere),
                ] {
                    let found = touched(&body, &at(north, east, heading), height);
                    assert_eq!(found, None, "{north} {east} {heading} {height}");
                }
            }
        }
        for (below, above) in [(f64::NAN, 0.1), (0.2, f64::INFINITY), (0.2, -0.3)] {
            let body = Body {
                below: metres(below),
                above: metres(above),
                ..copter()
            };
            assert_eq!(touched(&body, &at(10.0, 0.0, 0.0), 1.0), None);
        }
    }

    #[test]
    fn a_hill_is_nothing_solid() {
        let on_the_hill = at(100.0, 0.0, 0.0);
        let found = yard().solid_touched_by(&copter(), &on_the_hill, metres(0.0));
        assert_eq!(found, None);
        let at_the_wall = yard().solid_touched_by(&copter(), &at(10.0, 0.0, 0.0), metres(1.0));
        assert_eq!(at_the_wall.unwrap().number, 1);
    }

    #[test]
    fn a_robot_meets_the_walls_at_its_height() {
        let low = yard().walls_between(metres(0.0), metres(0.2));
        // The wall, and the pillar as a polygon that surrounds it.
        assert_eq!(low.len(), 33);
        for side in &low[1..] {
            let distance = (side.nearest(Vector2::new(0.0, 5.0)) - Vector2::new(0.0, 5.0)).norm();
            assert!((distance - 1.0).abs() < 1e-12, "{distance}");
        }
        assert_eq!(yard().walls_between(metres(0.75), metres(0.76)).len(), 37);
        assert_eq!(yard().walls_between(metres(3.0), metres(4.0)).len(), 32);
    }

    #[test]
    fn the_ground_is_as_high_as_the_highest_hill() {
        let mut two = yard();
        two.hill.push(super::Hill {
            name: None,
            north_m: 100.0,
            east_m: 0.0,
            height_m: 5.0,
            width_m: 1000.0,
        });
        assert!((two.ground_at(Vector2::new(100.0, 0.0)) - 20.0).abs() < 1e-12);
        // Halfway down, a hill is as high as (1 - 1/4) squared of its top.
        assert!((yard().ground_at(Vector2::new(100.0, 25.0)) - 20.0 * 0.5625).abs() < 1e-12);
        assert!(yard().ground_at(Vector2::new(0.0, 0.0)).abs() < 1e-12);
        assert!(two.ground_at(Vector2::new(100.0, 60.0)) > 4.0);
    }

    #[test]
    fn a_floor_plan_is_a_part_of_them() {
        let office = FloorPlan::office().unwrap();
        let both = yard().with_walls_of(&office);
        assert_eq!(both.wall.len(), 1 + office.walls().len());
        let start = office.start();
        assert_eq!(both.touched_by(&copter(), &start, metres(5.0)), None);
        both.check().unwrap();
    }

    #[test]
    fn what_cannot_be_is_named() {
        for (text, part) in [
            (
                "[[wall]]\ncorners_m = [[0, 0]]",
                "`[[wall]] number 1`: it has too few corners",
            ),
            (
                "[[block]]\ncorners_m = [[0, 0], [1, 1]]",
                "`[[block]] number 1`: it has too few corners",
            ),
            (
                "[[block]]\ncorners_m = [[0, 0], [1, 1], [nan, 0]]",
                "`[[block]] number 1`: a corner",
            ),
            (
                "[[pillar]]\nnorth_m = 0\neast_m = 0\nradius_m = 0",
                "`[[pillar]] number 1`: it needs",
            ),
            (
                "[[pillar]]\nnorth_m = 0\neast_m = 0\nradius_m = 1\nbottom_m = 2\ntop_m = 2",
                "`[[pillar]] number 1`: its bottom",
            ),
            (
                "[[hill]]\nnorth_m = 0\neast_m = 0\nheight_m = -1\nwidth_m = 1",
                "`[[hill]] number 1`: it needs",
            ),
            (
                "[water]\ncurrent = { to_north_m_s = inf, to_east_m_s = 0 }",
                "`[water]`: the current",
            ),
            (
                "[water]\nwaves = { height_m = 1, period_s = 0, towards_deg = 0 }",
                "`[water]`: the waves",
            ),
        ] {
            let error = Surroundings::from_toml(text).unwrap_err();
            assert!(matches!(error, WorldError::Surroundings(_)), "{error}");
            assert!(error.to_string().starts_with(part), "{error}");
        }
        let unknown = Surroundings::from_toml("[[tree]]\nnorth_m = 0").unwrap_err();
        assert!(unknown.to_string().contains("tree"), "{unknown}");
    }

    #[test]
    fn a_file_reads_back_bit_for_bit() {
        let mut odd = yard();
        odd.block = vec![Block {
            name: Some("a \"quoted\" name".into()),
            corners_m: vec![[0.1 + 0.2, 1e-20], [1.0 / 3.0, -7.0], [f64::MIN_POSITIVE, 1e300]],
            bottom_m: Some(-0.0),
            top_m: Some(3.0),
        }];
        assert_eq!(Surroundings::from_toml(&odd.to_toml().unwrap()).unwrap(), odd);
        assert_eq!(Surroundings::default().to_toml().unwrap(), "");
    }

    #[test]
    fn what_is_touched_prints_as_what_it_is() {
        let plain = Touched {
            kind: "hill",
            number: 3,
            name: None,
        };
        assert_eq!(plain.to_string(), "hill 3");
    }
}
