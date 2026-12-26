//! A car plans how to park between two others, and drives there by a law of `orientate`.

use std::f64::consts::{PI, TAU};
use std::io::{Write, stdout};

use brant_examples::figure::{Color, Corner, Figure};
use brant_examples::{ExampleResult, wants_figure};
use brant_map::{Cell, GridConfig, OccupancyGrid, ScanPoints};
use brant_route::orientate::Guidance;
use brant_route::orientate::vehicle::VehicleState;
use brant_route::orientate::vehicle::path::{LineOfSight, PathState};
use brant_route::{CarConfig, CarPath, CarPlanner, Curve, RobotShape, RouteError};
use brant_world::{FloorPlan, LidarConfig, LidarRobot, Scene, Seen};
use strapdown::PlanarPose;
use strapdown::nalgebra::{Rotation2, Vector2};
use strapdown::uom::si::angle::{degree, radian};
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length::{centimeter, meter};
use strapdown_physics::Seed;

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

/// How far the car reaches ahead of its rear axle, behind it, and to each side, in centimetres.
const SIZE: [f64; 3] = [42.0, 9.0, 15.0];
/// In m/s and seconds.
const SPEED: f64 = 0.2;
const TIME_STEP: f64 = 0.01;
/// The tightest circle that the car can drive, in metres. It plans with 90 cm.
const TIGHTEST: f64 = 0.8;
/// Two cars at the side, with 1.1 m between them.
const STREET: &str = r#"
name = "street"
start = { north = 1.6, east = 0.5, heading_deg = 90.0 }
walls = [
    [[0.0, 0.0], [2.2, 0.0], [2.2, 6.0], [0.0, 6.0], [0.0, 0.0]],
    [[0.1, 1.6], [0.1, 2.2], [0.5, 2.2], [0.5, 1.6], [0.1, 1.6]],
    [[0.1, 3.3], [0.1, 3.9], [0.5, 3.9], [0.5, 3.3], [0.1, 3.3]],
]
way = [[1.6, 5.5], [0.8, 5.2], [0.8, 4.4], [1.2, 2.6], [0.8, 0.9]]
"#;

/// A map from a small robot that knows where it is.
fn map(street: &FloorPlan) -> Result<OccupancyGrid> {
    let mut robot = LidarRobot::new(street.clone(), LidarConfig::small(), Seed::single(1))?;
    let mut map = OccupancyGrid::new(GridConfig::default())?;
    for place in street.way() {
        for seen in robot.drive_to(*place)? {
            if let Seen::Scan(scan) = seen {
                let pose_at = |time| robot.pose_at(time);
                let points = ScanPoints::straighten(&scan.view(), &PlanarPose::default(), pose_at)?;
                map.add(&points, &robot.pose_at(points.taken_at()))?;
            }
        }
    }
    Ok(map)
}

fn pose(place: Vector2<f64>, heading: Angle) -> PlanarPose {
    PlanarPose {
        north: Length::new::<meter>(place.x),
        east: Length::new::<meter>(place.y),
        heading,
    }
}

// --8<-- [start:plan]
fn plan(map: &OccupancyGrid, from: &PlanarPose, to: &PlanarPose) -> std::result::Result<CarPath, RouteError> {
    let [front, rear, side] = SIZE.map(Length::new::<centimeter>);
    let turning_radius = Length::new::<centimeter>(90.0);
    let config = CarConfig::new(RobotShape::Box { front, rear, side }, turning_radius);
    CarPlanner::new(&config)?.plan(map, from, to)
}
// --8<-- [end:plan]

/// A car that rolls where its wheels point.
#[derive(Clone, Copy)]
struct Car {
    place: Vector2<f64>,
    heading: f64,
}

impl Car {
    /// Drives for a moment, with this turn rate in rad/s.
    fn go(&mut self, is_reverse: bool, turn_rate: f64) {
        let most = SPEED / TIGHTEST;
        self.place += self.velocity(is_reverse) * TIME_STEP;
        self.heading += turn_rate.clamp(-most, most) * TIME_STEP;
    }

    fn velocity(&self, is_reverse: bool) -> Vector2<f64> {
        let speed = if is_reverse { -SPEED } else { SPEED };
        Rotation2::new(self.heading) * Vector2::new(speed, 0.0)
    }
}

// --8<-- [start:follow]
/// The turn rate that keeps the car on a curve, in rad/s.
fn steer(law: &mut LineOfSight<f64>, curve: &Curve, car: &Car, is_reverse: bool) -> Result<f64> {
    let state = VehicleState::new(car.place, car.velocity(is_reverse));
    let wanted = law.update(&PathState::new(&state, curve)?, TIME_STEP)?;
    let course = if is_reverse { car.heading + PI } else { car.heading };
    let off = libm::remainder(wanted.course - course, TAU);
    Ok(4.0_f64.mul_add(off, wanted.course_rate))
}

/// Drives the whole path, and gives where the car was.
fn follow(path: &CarPath, mut car: Car) -> Result<Vec<Car>> {
    let mut law = LineOfSight::new(0.15)?;
    let mut been = vec![car];
    for leg in &path.legs {
        for curve in &leg.curves {
            while !curve.is_done_at(car.place) {
                let turn_rate = steer(&mut law, curve, &car, leg.is_reverse)?;
                car.go(leg.is_reverse, turn_rate);
                been.push(car);
            }
        }
    }
    Ok(been)
}
// --8<-- [end:follow]

fn main() -> ExampleResult {
    let mut out = stdout().lock();
    let street = FloorPlan::from_toml(STREET)?;
    let map = map(&street)?;
    let east = Angle::new::<degree>(90.0);
    let goal = Vector2::new(0.36, 2.55);
    let start = Vector2::new(1.2, 0.6);
    let path = plan(&map, &pose(start, east), &pose(goal, east))?;
    for leg in &path.legs {
        let way = if leg.is_reverse { "in reverse" } else { "forward" };
        writeln!(out, "{:.2} m {way}", leg.length().get::<meter>())?;
    }
    // It starts 2 cm off.
    let car = Car {
        place: start + Vector2::new(0.02, 0.0),
        heading: east.get::<radian>(),
    };
    let been = follow(&path, car)?;
    let scene = Scene::new(street);
    let [front, rear, side] = SIZE.map(Length::new::<centimeter>);
    let mut touched = false;
    for car in &been {
        let pose = pose(car.place, Angle::new::<radian>(car.heading));
        touched |= scene.is_touched_by_box(front, rear, side, &pose)?;
    }
    let off = been.last().map_or(f64::NAN, |car| (car.place - goal).norm());
    writeln!(
        out,
        "parked {:.0} mm off, touched {}",
        off * 1000.0,
        if touched { "something" } else { "nothing" }
    )?;
    if wants_figure() {
        writeln!(out, "wrote {}", figure(&map, &path, &been).save("parking")?.display())?;
    }
    Ok(())
}

/// The corners of the car, and the first one again.
fn outline(car: &Car) -> impl Iterator<Item = (f64, f64)> {
    let [front, rear, side] = SIZE.map(|size| size / 100.0);
    let corners = [
        [front, side],
        [front, -side],
        [-rear, -side],
        [-rear, side],
        [front, side],
    ];
    let (place, turned) = (car.place, Rotation2::new(car.heading));
    corners.into_iter().map(move |corner| {
        let corner = place + turned * Vector2::from(corner);
        (corner.y, corner.x)
    })
}

fn figure(map: &OccupancyGrid, path: &CarPath, been: &[Car]) -> Figure {
    let taken = map.cells().filter(|(_, cell)| *cell == Cell::Taken);
    let mut figure = Figure::new("east (m)", "north (m)")
        .equal_axes()
        .legend(Corner::UpperRight)
        .small_dots("its map", Color::Grey, taken.map(|(middle, _)| (middle.y, middle.x)));
    for (name, color, is_reverse) in [("forward", Color::Blue, false), ("in reverse", Color::Orange, true)] {
        let legs = path.legs.iter().filter(|leg| leg.is_reverse == is_reverse);
        for (number, leg) in legs.enumerate() {
            let legs = CarPath {
                legs: vec![leg.clone()],
            };
            let places: Vec<_> = legs
                .poses(Length::new::<centimeter>(2.0))
                .map(|pose| (pose.east.get::<meter>(), pose.north.get::<meter>()))
                .collect();
            figure = figure.line(if number == 0 { name } else { "" }, color, places);
        }
    }
    let ends = [been.first(), been.last()].into_iter().flatten();
    for (number, car) in ends.enumerate() {
        figure = figure.line(if number == 0 { "the car" } else { "" }, Color::Green, outline(car));
    }
    figure
}
