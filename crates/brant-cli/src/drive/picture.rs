//! The plot of a drive: the map from above with north up, the ways of the robot on it, and its goals.

use std::fmt::Write as _;

use brant::map::{Cell, OccupancyGrid};
use brant::route::{Lane, Rule, Traffic, Zone};
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::length::meter;

use super::DriveConfig;

/// Pixels for each metre.
const SCALE: f64 = 50.0;
/// Around the map, in pixels. The numbers of the axes stand there.
const MARGIN: f64 = 40.0;
/// Around a place that isn't on the map, in metres.
const ROOM: f64 = 0.5;
/// Below the map for the legend, in pixels.
const LEGEND: f64 = 30.0;
/// The least width of the picture, in pixels, so that the legend fits below a narrow map.
const LEAST_WIDTH: f64 = 560.0;

/// Where things are in the picture.
struct Frame {
    south_west: Vector2<f64>,
    /// To the north and to the east, in metres.
    size: Vector2<f64>,
}

impl Frame {
    /// Around all of `map` that the robot has seen.
    fn around(map: &OccupancyGrid) -> Self {
        let seen = map.cells().filter(|(_, cell)| *cell != Cell::Unknown);
        let nothing = (Vector2::repeat(f64::INFINITY), Vector2::repeat(f64::NEG_INFINITY));
        let (least, most) = seen.fold(nothing, |(least, most), (middle, _)| {
            (least.inf(&middle), most.sup(&middle))
        });
        if least > most {
            // It has seen nothing.
            return Self {
                south_west: Vector2::zeros(),
                size: Vector2::zeros(),
            };
        }
        let half = Vector2::repeat(map.config().cell.get::<meter>() / 2.0);
        Self {
            south_west: least - half,
            size: most - least + 2.0 * half,
        }
    }

    /// Grows until it has these `places`, too, with a little room around them. On open ground, most of them aren't on the map.
    fn with(mut self, places: impl IntoIterator<Item = Vector2<f64>>) -> Self {
        let room = Vector2::repeat(ROOM);
        for place in places {
            let north_east = self.south_west + self.size;
            if place >= self.south_west && place <= north_east {
                continue;
            }
            self.south_west = self.south_west.inf(&(place - room));
            self.size = north_east.sup(&(place + room)) - self.south_west;
        }
        self
    }

    fn x(&self, east: f64) -> f64 {
        (east - self.south_west.y).mul_add(SCALE, MARGIN)
    }

    fn y(&self, north: f64) -> f64 {
        (self.south_west.x + self.size.x - north).mul_add(SCALE, MARGIN)
    }
}

/// Draws `map`, the way on which the robot mapped, that on which it drove by itself, what its tool
/// `left` out of the floor, and the zones, lanes and goals of `config`.
pub(super) fn svg(
    map: &OccupancyGrid,
    (mapping, driving): (&[Vector2<f64>], &[Vector2<f64>]),
    left: &[Vector2<f64>],
    config: &DriveConfig,
) -> String {
    let places = mapping.iter().chain(driving).chain(&config.goals);
    let frame = Frame::around(map).with(places.copied());
    let width = frame.size.y.mul_add(SCALE, 2.0 * MARGIN).max(LEAST_WIDTH);
    let height = frame.size.x.mul_add(SCALE, 2.0 * MARGIN) + LEGEND;
    let mut text = format!(
        "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 {width:.0} {height:.0}\" font-family=\"sans-serif\" \
         font-size=\"13\">\n<rect width=\"100%\" height=\"100%\" fill=\"#e4e6e9\"/>\n"
    );
    add_cells(&mut text, map, &frame);
    for lane in &config.lanes {
        add_lane(&mut text, &frame, lane);
    }
    for zone in &config.zones {
        add_zone(&mut text, &frame, zone);
    }
    add_axes(&mut text, &frame);
    add_line(&mut text, &frame, mapping, "#9aa0a6");
    add_line(&mut text, &frame, driving, "#1a73e8");
    for place in left {
        let (x, y) = (frame.x(place.y), frame.y(place.x));
        let _ = writeln!(text, "<circle cx=\"{x:.1}\" cy=\"{y:.1}\" r=\"1\" fill=\"#d93025\"/>");
    }
    for goal in &config.goals {
        let (x, y) = (frame.x(goal.y), frame.y(goal.x));
        // Writing to a string can't fail, here and below.
        let _ = writeln!(text, "<circle cx=\"{x:.1}\" cy=\"{y:.1}\" r=\"6\" fill=\"#e8710a\"/>");
    }
    add_legend(&mut text, height - LEGEND);
    text.push_str("</svg>\n");
    text
}

/// Draws `map` and the replayed `way` (with `truth` underneath if non-empty) from above.
pub(super) fn replay_svg(map: &OccupancyGrid, way: &[Vector2<f64>], truth: &[Vector2<f64>]) -> String {
    let frame = Frame::around(map).with(way.iter().chain(truth).copied());
    let width = frame.size.y.mul_add(SCALE, 2.0 * MARGIN).max(LEAST_WIDTH);
    let height = frame.size.x.mul_add(SCALE, 2.0 * MARGIN) + LEGEND;
    let mut text = format!(
        "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 {width:.0} {height:.0}\" font-family=\"sans-serif\" \
         font-size=\"13\">\n<rect width=\"100%\" height=\"100%\" fill=\"#e4e6e9\"/>\n"
    );
    add_cells(&mut text, map, &frame);
    add_axes(&mut text, &frame);
    if !truth.is_empty() {
        add_line(&mut text, &frame, truth, "#9aa0a6");
    }
    add_line(&mut text, &frame, way, "#1a73e8");
    add_replay_legend(&mut text, height - LEGEND, !truth.is_empty());
    text.push_str("</svg>\n");
    text
}

/// Draws the free cells white and the taken ones dark. Those side by side become one rectangle.
fn add_cells(text: &mut String, map: &OccupancyGrid, frame: &Frame) {
    let half = map.config().cell.get::<meter>() / 2.0;
    let cells: Vec<_> = map.cells().collect();
    for row in cells.chunks(map.width().max(1)) {
        for run in row.chunk_by(|(_, one), (_, next)| one == next) {
            let (Some((first, cell)), Some((last, _))) = (run.first(), run.last()) else {
                continue;
            };
            let color = match cell {
                Cell::Unknown => continue,
                Cell::Free => "#fff",
                Cell::Taken => "#202124",
            };
            let _ = writeln!(
                text,
                "<path d=\"M{:.1} {:.1}H{:.1}V{:.1}H{:.1}z\" fill=\"{color}\" shape-rendering=\"crispEdges\"/>",
                frame.x(first.y - half),
                frame.y(first.x + half),
                frame.x(last.y + half),
                frame.y(first.x - half),
                frame.x(first.y - half),
            );
        }
    }
}

/// Draws a lane as a green band, with an arrow in the middle of each piece if it is one-way.
fn add_lane(text: &mut String, frame: &Frame, lane: &Lane) {
    let width = lane.width().get::<meter>() * SCALE;
    let _ = write!(
        text,
        "<polyline fill=\"none\" stroke=\"#188038\" stroke-opacity=\"0.18\" stroke-width=\"{width:.1}\" points=\""
    );
    for place in lane.middle() {
        let _ = write!(text, "{:.1},{:.1} ", frame.x(place.y), frame.y(place.x));
    }
    text.push_str("\"/>\n");
    if lane.traffic() == Traffic::BothWays {
        return;
    }
    for (from, to) in lane.middle().iter().zip(lane.middle().iter().skip(1)) {
        let (middle, way) = ((from + to) / 2.0, to - from);
        let _ = writeln!(
            text,
            "<path d=\"M-5 -5L5 0L-5 5\" fill=\"none\" stroke=\"#188038\" stroke-width=\"2\" \
             transform=\"translate({:.1} {:.1}) rotate({:.1})\"/>",
            frame.x(middle.y),
            frame.y(middle.x),
            (-way.x).atan2(way.y).to_degrees()
        );
    }
}

/// Draws a zone red if it is closed, and yellow if the robot has to be slow there.
fn add_zone(text: &mut String, frame: &Frame, zone: &Zone) {
    let color = match zone.inside() {
        Rule::Closed => "#d93025",
        _ => "#f9ab00",
    };
    let _ = write!(text, "<polygon fill=\"{color}\" fill-opacity=\"0.25\" points=\"");
    for corner in zone.corners() {
        let _ = write!(text, "{:.1},{:.1} ", frame.x(corner.y), frame.y(corner.x));
    }
    text.push_str("\"/>\n");
}

/// The whole metres from `from` on, over `size` metres.
fn whole_metres(from: f64, size: f64) -> impl Iterator<Item = f64> {
    // Adding zero makes a minus zero an ordinary one.
    std::iter::successors(Some(from.ceil() + 0.0), |metre| Some(metre + 1.0))
        .take_while(move |metre| *metre <= from + size)
}

/// Draws a thin line for every metre, with its number.
fn add_axes(text: &mut String, frame: &Frame) {
    let (left, right) = (MARGIN, frame.size.y.mul_add(SCALE, MARGIN));
    let (top, bottom) = (MARGIN, frame.size.x.mul_add(SCALE, MARGIN));
    let _ = writeln!(text, "<g stroke=\"#5f6368\" stroke-opacity=\"0.2\">");
    for x in whole_metres(frame.south_west.y, frame.size.y).map(|east| frame.x(east)) {
        let _ = writeln!(text, "<path d=\"M{x:.1} {top:.1}V{bottom:.1}\"/>");
    }
    for y in whole_metres(frame.south_west.x, frame.size.x).map(|north| frame.y(north)) {
        let _ = writeln!(text, "<path d=\"M{left:.1} {y:.1}H{right:.1}\"/>");
    }
    text.push_str("</g>\n<g fill=\"#3c4043\" text-anchor=\"middle\">\n");
    for east in whole_metres(frame.south_west.y, frame.size.y) {
        let _ = writeln!(
            text,
            "<text x=\"{:.1}\" y=\"{:.1}\">{east}</text>",
            frame.x(east),
            bottom + 18.0
        );
    }
    for north in whole_metres(frame.south_west.x, frame.size.x) {
        let _ = writeln!(
            text,
            "<text x=\"{:.1}\" y=\"{:.1}\">{north}</text>",
            left - 18.0,
            frame.y(north) + 4.0
        );
    }
    text.push_str("</g>\n");
}

fn add_line(text: &mut String, frame: &Frame, way: &[Vector2<f64>], color: &str) {
    let _ = write!(
        text,
        "<polyline fill=\"none\" stroke=\"{color}\" stroke-width=\"2.5\" points=\""
    );
    for place in way {
        let _ = write!(text, "{:.1},{:.1} ", frame.x(place.y), frame.y(place.x));
    }
    text.push_str("\"/>\n");
}

fn add_legend(text: &mut String, y: f64) {
    let _ = writeln!(
        text,
        "<text x=\"{MARGIN}\" y=\"{y:.1}\" fill=\"#3c4043\">north and east in metres \
         <tspan dx=\"16\" fill=\"#5f6368\">\u{2501} steered, to map</tspan> \
         <tspan dx=\"16\" fill=\"#1a73e8\">\u{2501} on its own</tspan> \
         <tspan dx=\"16\" fill=\"#e8710a\">\u{25cf} goals</tspan></text>"
    );
}

fn add_replay_legend(text: &mut String, y: f64, has_truth: bool) {
    let truth = if has_truth {
        " <tspan dx=\"16\" fill=\"#5f6368\">\u{2501} truth</tspan>"
    } else {
        ""
    };
    let _ = writeln!(
        text,
        "<text x=\"{MARGIN}\" y=\"{y:.1}\" fill=\"#3c4043\">north and east in metres{truth} \
         <tspan dx=\"16\" fill=\"#1a73e8\">\u{2501} replayed</tspan></text>"
    );
}
