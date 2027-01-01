//! Exercises with a small robot, and the score of three solutions. Copy this file and write a better one.

use std::f64::consts::PI;
use std::io::{Write, stdout};

use brant::map::{Mapper, MapperConfig};
use brant::route::Speeds;
use brant_examples::course::{Result, Steering, Task, View, score};
use strapdown::PlanarPose;
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::angle::radian;
use strapdown::uom::si::angular_velocity::radian_per_second;
use strapdown::uom::si::f64::{AngularVelocity, Velocity};
use strapdown::uom::si::length::meter;
use strapdown::uom::si::velocity::meter_per_second;

fn speeds(forward: f64, turn_rate: f64) -> Speeds {
    Speeds {
        forward: Velocity::new::<meter_per_second>(forward),
        turn_rate: AngularVelocity::new::<radian_per_second>(turn_rate),
    }
}

// --8<-- [start:straight]
/// Turns to the goal, and drives there. It doesn't look where it goes.
fn straight(view: &View<'_>) -> Speeds {
    let (distance, turn) = view.way_to_goal(&view.pose);
    let turn = turn.get::<radian>();
    let forward = if turn.abs() < 0.3 {
        distance.get::<meter>().min(0.4)
    } else {
        0.0
    };
    speeds(forward, (2.0 * turn).clamp(-1.0, 1.0))
}
// --8<-- [end:straight]

// --8<-- [start:careful]
/// The same, but it stops when something is right in front of it.
fn careful(view: &View<'_>) -> Speeds {
    let is_in_the_way = |point: &Vector2<f64>| (0.0..0.4).contains(&point.x) && point.y.abs() < 0.15;
    if view.points.iter().any(is_in_the_way) {
        return speeds(0.0, 0.0);
    }
    straight(view)
}
// --8<-- [end:careful]

// --8<-- [start:gaps]
/// Half of the width that the robot wants to have free, in metres. It is 12 cm wide to each side.
const HALF_WIDTH: f64 = 0.22;

/// How far the robot can go in a direction before something is in the way, in metres.
fn free_way(points: &[Vector2<f64>], direction: f64) -> f64 {
    let ahead = Vector2::new(direction.cos(), direction.sin());
    points
        .iter()
        .filter(|point| ahead.perp(point).abs() < HALF_WIDTH && point.dot(&ahead) > 0.0)
        .map(|point| point.dot(&ahead))
        .fold(f64::INFINITY, f64::min)
}

/// How bad a direction is: how far from the goal's, and a little for how far the robot has to turn.
fn cost(direction: f64, goal: f64) -> f64 {
    let off = direction - goal;
    off.sin().atan2(off.cos()).abs() + 0.3 * direction.abs()
}

/// Of all directions in which the way is free, it takes the one that is nearest to the goal's.
fn round_boxes(view: &View<'_>, pose: &PlanarPose) -> Speeds {
    let (distance, turn) = view.way_to_goal(pose);
    let (distance, turn) = (distance.get::<meter>(), turn.get::<radian>());
    let look_ahead = distance.min(1.0) + HALF_WIDTH;
    let best = (-36..36)
        .map(|step| turn + f64::from(step) * PI / 36.0)
        .filter(|direction| free_way(view.points, *direction) > look_ahead)
        .map(|direction| direction.sin().atan2(direction.cos()))
        // It rather goes on as it does now, or it could turn to and fro in front of a box.
        .min_by(|one, other| cost(*one, turn).total_cmp(&cost(*other, turn)));
    let Some(direction) = best else {
        return speeds(0.0, 0.5);
    };
    let forward = if direction.abs() < 0.5 { distance.min(0.4) } else { 0.0 };
    speeds(forward, (2.0 * direction).clamp(-1.0, 1.0))
}
// --8<-- [end:gaps]

// --8<-- [start:map]
/// The same, but it finds itself by what the lidar sees, on a map that it makes on the way.
#[derive(Default)]
struct WithAMap(Option<Mapper>);

impl Steering for WithAMap {
    fn steer(&mut self, view: &View<'_>) -> Result<Speeds> {
        let mapper = match &mut self.0 {
            Some(mapper) => mapper,
            // It has hardly moved yet, so its wheels are right.
            none => none.insert(Mapper::new(&view.pose, MapperConfig::default())?),
        };
        mapper.step(&view.scan, |time| view.history.at(time).unwrap_or(view.pose))?;
        Ok(round_boxes(view, &mapper.pose()))
    }
}
// --8<-- [end:map]

fn main() -> Result<()> {
    let mut out = stdout().lock();
    writeln!(
        out,
        "{:23}{:13}{:>6}{:>9}{:>9}{:>12}",
        "task", "solution", "points", "touched", "too late", "time"
    )?;
    for task in Task::all()? {
        let scores = [
            ("straight", score(&task, || Ok(straight))?),
            ("careful", score(&task, || Ok(careful))?),
            (
                "round boxes",
                score(&task, || Ok(|view: &View<'_>| round_boxes(view, &view.pose)))?,
            ),
            ("with a map", score(&task, || Ok(WithAMap::default()))?),
        ];
        for (solution, score) in scores {
            writeln!(out, "{:23}{solution:13}{score}", task.name)?;
        }
    }
    Ok(())
}
