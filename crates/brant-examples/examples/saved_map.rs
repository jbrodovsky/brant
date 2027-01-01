//! A robot goes on with its map every day, while somebody keeps moving a shelf.

use std::io::{Write, stdout};
use std::path::Path;

use brant::map::{Cell, GridConfig, Located, MapRecord, Mapper, MapperConfig, PoseHistory};
use brant::world::{FloorPlan, LidarConfig, LidarRobot, Seen, Wall, navigator, position};
use brant_examples::figure::{Color, Corner, Figure, save_panels};
use brant_examples::{ExampleResult, wants_figure};
use strapdown::nalgebra::{Matrix3, Vector2, Vector3};
use strapdown::{Estimator, Micros, PlanarPose};
use strapdown_physics::Seed;

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

/// After the first day, the robot goes on with its map on so many more.
const DAYS: u32 = 10;
/// The south-west corner of the shelf on even days and on odd ones, in metres.
const SHELF: [Vector2<f64>; 2] = [Vector2::new(8.6, 6.3), Vector2::new(0.3, 2.6)];

/// The office with a shelf of 40 cm by 1 m.
fn office(day: u32) -> Result<FloorPlan> {
    let plan = FloorPlan::office()?;
    let [even, odd] = SHELF;
    let corner = if day.is_multiple_of(2) { even } else { odd };
    let corners = [[0.0, 0.0], [0.4, 0.0], [0.4, 1.0], [0.0, 1.0], [0.0, 0.0]].map(|at| corner + Vector2::from(at));
    let sides = corners.iter().zip(corners.iter().skip(1));
    let mut walls = plan.walls().to_vec();
    walls.extend(sides.map(|(from, to)| Wall { from: *from, to: *to }));
    Ok(FloorPlan::new("office", plan.start(), walls)?.with_way(plan.way().to_vec())?)
}

/// Drives through all rooms, and says how far off the robot was at worst, in centimetres.
fn drive(plan: &FloorPlan, day: u32, mapper: &mut Mapper) -> Result<f64> {
    let mut robot = LidarRobot::new(plan.clone(), LidarConfig::small(), Seed::single(u64::from(day)))?;
    let mut seen = robot.wait(20)?;
    for place in plan.way() {
        seen.extend(robot.drive_to(*place)?);
    }
    let mut wheels = navigator(PlanarPose::default())?;
    let mut history = PoseHistory::new(Micros(500_000));
    let mut worst = 0.0_f64;
    for seen in seen {
        match seen {
            Seen::Sensor(event) => {
                wheels.handle(&event, &mut |_| {})?;
                history.push(event.available_at, wheels.pose())?;
            }
            Seen::Scan(scan) => {
                mapper.step(&scan.view(), |time| history.at(time).unwrap_or_default())?;
                let end = scan.view().beams().last().ok_or("an empty scan")?.time;
                let off = position(&mapper.pose()) - position(&robot.pose_at(end));
                worst = worst.max(100.0 * off.norm());
            }
        }
    }
    Ok(worst)
}

/// Goes on with the map in a file, and replaces it by a newer one.
fn go_on(path: &Path, plan: &FloorPlan, day: u32) -> Result<f64> {
    // --8<-- [start:go-on]
    let record = MapRecord::load(path)?;
    // It begins at its charger, give or take 5 cm and 3 degrees. Elsewhere, a `Localizer` says where it is.
    let start = Located {
        pose: plan.start(),
        covariance: Matrix3::from_diagonal(&Vector3::new(0.0025, 0.0025, 0.0025)),
    };
    let mut mapper = Mapper::go_on(record, &start, MapperConfig::default())?;
    let worst = drive(plan, day, &mut mapper)?;

    let mut record = mapper.record().ok_or("nothing was mapped")?;
    record.thin();
    record.save(path)?;
    // --8<-- [end:go-on]
    Ok(worst)
}

/// The middle of each taken cell.
fn taken(record: &MapRecord) -> Result<Vec<Vector2<f64>>> {
    let map = record.map(GridConfig::default())?;
    let taken = map.cells().filter(|(_, cell)| *cell == Cell::Taken);
    Ok(taken.map(|(middle, _)| middle).collect())
}

/// Whether a cell is part of the shelf of that day.
fn is_shelf(cell: &Vector2<f64>, day: u32) -> bool {
    let [even, odd] = SHELF;
    let inside = cell - if day.is_multiple_of(2) { even } else { odd };
    (-0.05..0.45).contains(&inside.x) && (-0.05..1.05).contains(&inside.y)
}

/// How many cells of the shelf of that day are on the map.
fn shelf(cells: &[Vector2<f64>], day: u32) -> usize {
    cells.iter().filter(|cell| is_shelf(cell, day)).count()
}

fn main() -> ExampleResult {
    let mut out = stdout().lock();
    let folder = std::env::temp_dir().join(format!("brant-saved-map-{}", std::process::id()));
    std::fs::create_dir_all(&folder)?;
    let path = folder.join("office.record");
    let plan = office(0)?;
    let mut mapper = Mapper::new(&plan.start(), MapperConfig::default())?;
    let mut worst = drive(&plan, 0, &mut mapper)?;
    mapper.record().ok_or("nothing was mapped")?.save(&path)?;

    writeln!(out, "{:>22}{:>17}{:>20}", "", "", "cells of the shelf")?;
    writeln!(
        out,
        "{:>4}{:>8}{:>10}{:>17}{:>10}{:>10}",
        "day", "places", "file (MB)", "off by (cm)", "now", "before"
    )?;
    let mut maps = Vec::new();
    for day in 0..=DAYS {
        if day > 0 {
            worst = go_on(&path, &office(day)?, day)?;
        }
        let record = MapRecord::load(&path)?;
        let megabytes = std::fs::metadata(&path)?.len() as f64 / 1e6;
        let cells = taken(&record)?;
        writeln!(
            out,
            "{day:>4}{:>8}{megabytes:>10.1}{worst:>17.1}{:>10}{:>10}",
            record.places(),
            shelf(&cells, day),
            shelf(&cells, day.saturating_add(1)),
        )?;
        maps.push(cells);
    }
    std::fs::remove_dir_all(&folder)?;
    if wants_figure() {
        let days = (0..=DAYS).zip(&maps);
        let shown = days.filter(|(day, _)| [1, DAYS].contains(day));
        let panels: Vec<_> = shown.map(|(day, cells)| map_figure(cells, day)).collect();
        let figure = save_panels("saved_map", &panels)?;
        writeln!(out, "wrote {}", figure.display())?;
    }
    Ok(())
}

fn map_figure(cells: &[Vector2<f64>], day: u32) -> Figure {
    let drawn = |cell: &Vector2<f64>| (cell.y, cell.x);
    let shelf = cells.iter().filter(move |cell| is_shelf(cell, day));
    Figure::new("east (m)", "north (m)")
        .equal_axes()
        .legend(Corner::UpperLeft)
        .small_dots(&format!("map, day {day}"), Color::Blue, cells.iter().map(drawn))
        .small_dots("shelf", Color::Orange, shelf.map(drawn))
}
