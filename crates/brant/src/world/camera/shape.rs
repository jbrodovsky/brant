//! What a ray of light meets.

use strapdown::nalgebra::{Vector2, Vector3};

use crate::world::surroundings::{Solid, Surroundings};

/// Nothing is seen farther than this, in metres.
const FARTHEST: f64 = 20_000.0;
/// How many steps a ray takes at most until it meets the ground.
const MOST_STEPS: usize = 600;
/// A step is at least this part of the way so far, which is less than a pixel at the ground.
const SHORTEST_STEP: f64 = 1.0e-3;
/// Steeper ground than this counts as so steep. A ray then goes too far at a cliff, and turns back to it.
const STEEPEST: f64 = 1.5;
/// A place on a ray is known to this part of the way, which is less than a tenth of a pixel in any camera of use.
const PRECISION: f64 = 2.0e-5;
/// How often the part of a ray in which it meets the ground is halved at most.
const HALVINGS: usize = 24;

/// From where a ray comes and where it goes, as north, east and up.
#[derive(Debug)]
pub(super) struct Ray {
    pub(super) origin: Vector3<f64>,
    /// One metre long.
    pub(super) direction: Vector3<f64>,
}

impl Ray {
    pub(super) const fn new(origin: Vector3<f64>, direction: Vector3<f64>) -> Self {
        Self { origin, direction }
    }

    pub(super) fn at(&self, distance: f64) -> Vector3<f64> {
        self.origin + self.direction * distance
    }
}

/// What a ray has met.
#[derive(Debug)]
pub(super) struct Hit {
    pub(super) distance: f64,
    /// Points out of the surface.
    pub(super) normal: Vector3<f64>,
    pub(super) surface: Surface,
    /// Where that is on the surface, in metres. Each surface has places of its own.
    pub(super) on_surface: Vector2<f64>,
}

#[derive(Clone, Copy, Debug)]
pub(super) enum Surface {
    Ground,
    Hill,
    Solid,
}

/// Surroundings, prepared for many rays.
#[derive(Clone, Debug)]
pub(super) struct Scenery {
    surroundings: Surroundings,
    solids: Vec<Solid>,
    /// How much the ground rises over a metre at most.
    steepness: f64,
}

impl Scenery {
    pub(super) fn new(surroundings: Surroundings) -> Self {
        Self {
            solids: surroundings.solids().map(|upright| upright.as_solid()).collect(),
            steepness: surroundings.steepness().min(STEEPEST),
            surroundings,
        }
    }

    /// The first thing that a ray meets, or `None` if it goes to the sky.
    pub(super) fn first_hit(&self, ray: &Ray) -> Option<Hit> {
        let solids = self.solids.iter().zip(1_u32..);
        let hits = solids.filter_map(|(solid, number)| {
            solid
                .first_hit(ray.origin, ray.direction)
                .map(|(distance, normal, on_surface)| Hit {
                    distance,
                    normal,
                    surface: Surface::Solid,
                    on_surface: on_surface.add_scalar(1.0e3 * f64::from(number)),
                })
        });
        let solid = hits.min_by(|one, other| one.distance.total_cmp(&other.distance));
        let farthest = solid.as_ref().map_or(FARTHEST, |hit| hit.distance);
        self.ground_before(ray, farthest).or(solid)
    }

    /// Where a ray meets the ground, if that is nearer than `farthest`.
    fn ground_before(&self, ray: &Ray, farthest: f64) -> Option<Hit> {
        // The gap below the ray can't close faster than this.
        let closing = self
            .steepness
            .mul_add(ray.direction.xy().norm(), -ray.direction.z)
            .max(1.0e-9);
        let (mut before, mut distance) = (0.0, 0.0);
        for _ in 0..MOST_STEPS {
            let gap = self.gap(ray, distance);
            if gap > 0.0 && gap < PRECISION * distance {
                return Some(self.ground_hit(ray, distance));
            }
            if gap <= 0.0 {
                return Some(self.ground_hit(ray, self.halve(ray, before, distance)));
            }
            if distance >= farthest {
                return None;
            }
            before = distance;
            distance = (distance + (gap / closing).max(SHORTEST_STEP * distance + 1.0e-6)).min(farthest);
        }
        None
    }

    /// How high the ray is above the ground.
    fn gap(&self, ray: &Ray, distance: f64) -> f64 {
        let place = ray.at(distance);
        place.z - self.surroundings.ground_at(place.xy())
    }

    /// The place where a ray goes into the ground, between one above it and one in it.
    fn halve(&self, ray: &Ray, mut above: f64, mut below: f64) -> f64 {
        for _ in 0..HALVINGS {
            if below - above < PRECISION * above {
                break;
            }
            let middle = f64::midpoint(above, below);
            if self.gap(ray, middle) > 0.0 {
                above = middle;
            } else {
                below = middle;
            }
        }
        above
    }

    fn ground_hit(&self, ray: &Ray, distance: f64) -> Hit {
        let place = ray.at(distance).xy();
        let slope =
            |step: Vector2<f64>| self.surroundings.ground_at(place + step) - self.surroundings.ground_at(place - step);
        let normal = Vector3::new(-slope(Vector2::x()), -slope(Vector2::y()), 2.0).normalize();
        let is_hill = self.surroundings.hill.iter().any(|hill| hill.height_at(place) > 0.0);
        Hit {
            distance,
            normal,
            surface: if is_hill { Surface::Hill } else { Surface::Ground },
            on_surface: place,
        }
    }
}
