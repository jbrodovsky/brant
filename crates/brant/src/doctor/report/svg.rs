//! A chart as SVG, inside the HTML page. Its colours are in the style of the page.

use std::fmt::Write as _;

use super::html::escaped;
use crate::doctor::{Chart, Marks};

const WIDTH: f64 = 760.0;
const HEIGHT: f64 = 260.0;
const LEFT: f64 = 60.0;
const RIGHT: f64 = 16.0;
const TOP: f64 = 48.0;
const BOTTOM: f64 = 44.0;
/// The classes of the lines, in this order. No chart has more than three.
const COLOURS: [&str; 3] = ["one", "two", "three"];

/// What the axes reach over.
#[derive(Clone, Copy, Debug)]
struct Range {
    low: f64,
    high: f64,
}

impl Range {
    /// The range of all `numbers`, or `None` if there are none.
    fn of(numbers: impl Iterator<Item = f64>) -> Option<Self> {
        let range = numbers.fold(None, |range: Option<Self>, number| {
            let Self { low, high } = range.unwrap_or(Self {
                low: number,
                high: number,
            });
            Some(Self {
                low: low.min(number),
                high: high.max(number),
            })
        })?;
        let Self { low, high } = range;
        Some(if high > low {
            range
        } else {
            Self {
                low: low - 1.0,
                high: high + 1.0,
            }
        })
    }

    /// A little more on both sides.
    fn widened(self) -> Self {
        let more = 0.05 * (self.high - self.low);
        Self {
            low: self.low - more,
            high: self.high + more,
        }
    }

    /// Where `number` is, from 0 at the low end to 1 at the high end.
    fn share(self, number: f64) -> f64 {
        (number - self.low) / (self.high - self.low)
    }

    /// Round numbers in the range, about five of them, and how many decimals they need.
    fn ticks(self) -> (Vec<f64>, usize) {
        let rough = (self.high - self.low) / 5.0;
        let power = libm::floor(libm::log10(rough));
        let ten = libm::pow(10.0, power);
        let step = [1.0, 2.0, 5.0, 10.0]
            .into_iter()
            .map(|factor| factor * ten)
            .find(|step| *step >= rough)
            .unwrap_or(10.0 * ten);
        let first = libm::ceil(self.low / step);
        let ticks = (0..12)
            .map(|count| (first + f64::from(count)) * step)
            .take_while(|tick| *tick <= self.high)
            .collect();
        // A little less than the step, because 0.1 times 0.1 isn't quite 0.01.
        let decimals = (0..9_u8).find(|decimals| 1.001 * step >= libm::pow(10.0, -f64::from(*decimals)));
        (ticks, usize::from(decimals.unwrap_or(9)))
    }
}

/// The two ranges of a chart.
#[derive(Clone, Copy, Debug)]
struct Frame {
    x: Range,
    y: Range,
}

impl Frame {
    fn of(chart: &Chart) -> Option<Self> {
        let points: Vec<(f64, f64)> = match &chart.marks {
            Marks::Lines(lines) => lines.iter().flat_map(|(_, points)| points.iter().copied()).collect(),
            Marks::Points { points, .. } => points.clone(),
        };
        let limits = chart.limits.iter().map(|(height, _)| *height);
        Some(Self {
            x: Range::of(points.iter().map(|point| point.0))?,
            y: Range::of(points.iter().map(|point| point.1).chain(limits))?.widened(),
        })
    }

    fn x(self, number: f64) -> f64 {
        LEFT + self.x.share(number).clamp(0.0, 1.0) * (WIDTH - LEFT - RIGHT)
    }

    fn y(self, number: f64) -> f64 {
        HEIGHT - BOTTOM - self.y.share(number).clamp(0.0, 1.0) * (HEIGHT - TOP - BOTTOM)
    }
}

/// `chart` as an SVG element, or nothing if it has no points.
pub(super) fn svg(chart: &Chart) -> String {
    let Some(frame) = Frame::of(chart) else {
        return String::new();
    };
    let title = escaped(&chart.title);
    let mut svg = format!("<svg viewBox=\"0 0 {WIDTH} {HEIGHT}\" role=\"img\" aria-label=\"{title}\">\n");
    // Writing to a string never fails.
    let _ = write_all(&mut svg, chart, frame, &title);
    svg.push_str("</svg>\n");
    svg
}

fn write_all(svg: &mut String, chart: &Chart, frame: Frame, title: &str) -> std::fmt::Result {
    writeln!(svg, "<text class=\"title\" x=\"{LEFT}\" y=\"16\">{title}</text>")?;
    write_axes(svg, chart, frame)?;
    write_spans(svg, chart, frame)?;
    match &chart.marks {
        Marks::Lines(lines) => write_lines(svg, lines, frame)?,
        Marks::Points { points, line } => write_points(svg, points, *line, frame)?,
    }
    write_limits(svg, chart, frame)
}

fn write_axes(svg: &mut String, chart: &Chart, frame: Frame) -> std::fmt::Result {
    let (right, bottom) = (WIDTH - RIGHT, HEIGHT - BOTTOM);
    let (heights, decimals) = frame.y.ticks();
    for height in heights {
        let y = frame.y(height);
        writeln!(
            svg,
            "<line class=\"grid\" x1=\"{LEFT}\" x2=\"{right}\" y1=\"{y:.1}\" y2=\"{y:.1}\"/>\
             <text x=\"{:.1}\" y=\"{:.1}\" text-anchor=\"end\">{height:.decimals$}</text>",
            LEFT - 6.0,
            y + 4.0
        )?;
    }
    let (places, decimals) = frame.x.ticks();
    for place in places {
        let x = frame.x(place);
        let y = bottom + 16.0;
        writeln!(
            svg,
            "<text x=\"{x:.1}\" y=\"{y}\" text-anchor=\"middle\">{place:.decimals$}</text>"
        )?;
    }
    writeln!(
        svg,
        "<line class=\"axis\" x1=\"{LEFT}\" x2=\"{right}\" y1=\"{bottom}\" y2=\"{bottom}\"/>\n\
         <text x=\"{right}\" y=\"{}\" text-anchor=\"end\">{}</text>\n<text x=\"{LEFT}\" y=\"36\">{}</text>",
        HEIGHT - 8.0,
        escaped(&chart.x_label),
        escaped(&chart.y_label)
    )
}

fn write_spans(svg: &mut String, chart: &Chart, frame: Frame) -> std::fmt::Result {
    for span in &chart.spans {
        let (start, end) = (frame.x(span.start), frame.x(span.end));
        writeln!(
            svg,
            "<rect class=\"span\" x=\"{start:.1}\" y=\"{TOP}\" width=\"{:.1}\" height=\"{}\"/>",
            (end - start).max(2.0),
            HEIGHT - TOP - BOTTOM
        )?;
    }
    Ok(())
}

fn write_lines(svg: &mut String, lines: &[(String, Vec<(f64, f64)>)], frame: Frame) -> std::fmt::Result {
    let mut legend = WIDTH - RIGHT;
    for ((name, points), colour) in lines.iter().zip(COLOURS) {
        let name = escaped(name);
        write!(svg, "<polyline class=\"{colour}\" points=\"")?;
        for (x, y) in points {
            write!(svg, "{:.1},{:.1} ", frame.x(*x), frame.y(*y))?;
        }
        writeln!(svg, "\"><title>{name}</title></polyline>")?;
        if lines.len() > 1 {
            writeln!(svg, "<text x=\"{legend}\" y=\"36\" text-anchor=\"end\">{name}</text>")?;
            legend -= 7.0 * name.chars().count() as f64 + 6.0;
            writeln!(
                svg,
                "<line class=\"{colour}\" stroke-width=\"3\" x1=\"{:.1}\" x2=\"{legend:.1}\" y1=\"32\" y2=\"32\"/>",
                legend - 14.0
            )?;
            legend -= 28.0;
        }
    }
    Ok(())
}

fn write_points(svg: &mut String, points: &[(f64, f64)], line: (f64, f64), frame: Frame) -> std::fmt::Result {
    for (x, y) in points {
        writeln!(
            svg,
            "<circle cx=\"{:.1}\" cy=\"{:.1}\" r=\"3\"/>",
            frame.x(*x),
            frame.y(*y)
        )?;
    }
    let (slope, offset) = line;
    let Range { low, high } = frame.x;
    writeln!(
        svg,
        "<line class=\"fit\" x1=\"{:.1}\" y1=\"{:.1}\" x2=\"{:.1}\" y2=\"{:.1}\"/>",
        frame.x(low),
        frame.y(slope * low + offset),
        frame.x(high),
        frame.y(slope * high + offset)
    )
}

fn write_limits(svg: &mut String, chart: &Chart, frame: Frame) -> std::fmt::Result {
    let right = WIDTH - RIGHT;
    for (height, name) in &chart.limits {
        let y = frame.y(*height);
        writeln!(
            svg,
            "<line class=\"limit\" x1=\"{LEFT}\" x2=\"{right}\" y1=\"{y:.1}\" y2=\"{y:.1}\"/>\
             <text x=\"{right}\" y=\"{:.1}\" text-anchor=\"end\">{}</text>",
            y - 4.0,
            escaped(name)
        )?;
    }
    Ok(())
}
