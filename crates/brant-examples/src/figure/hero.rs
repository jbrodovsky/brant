//! A small CSS replay of a timed ground track. The unanimated SVG is the finished flight.

use std::fmt::Write as _;
use std::fs;
use std::io;
use std::ops::Range;
use std::path::PathBuf;

/// One true position, measured from the start, in the order it was flown.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FlightPoint {
    /// Seconds from the simulation's start, including alignment.
    pub seconds: f64,
    /// Metres north of the start.
    pub north_m: f64,
    /// Metres east of the start.
    pub east_m: f64,
}

/// The demo's truth track and summary, without a second implementation of its flight.
#[derive(Debug)]
pub struct HeroFlight<'a> {
    /// Timed positions. One per second suffices at the hero's size.
    pub track: &'a [FlightPoint],
    /// The half-open interval with GNSS withheld, in simulation seconds.
    pub outage_s: Range<f64>,
    /// Peak three-dimensional navigation error during the outage, from the flight summary.
    pub navigation_error_m: f64,
    /// Steady wind towards north and east, in metres per second.
    pub wind_north_east_m_s: (f64, f64),
}

impl HeroFlight<'_> {
    /// Writes light and dark `demo_hero` SVGs and their `-static` counterparts into `docs/figures`.
    ///
    /// CSS reveals the track once over five seconds, preserving the relative simulation time,
    /// including the hover. Embed the static variants through a `picture` reduced-motion source:
    /// an external SVG image does not always inherit the page's motion preference. The SVG
    /// also disables motion through its own media query. No scripts or SMIL run.
    ///
    /// # Errors
    ///
    /// Returns an error for invalid data or if a figure cannot be written.
    pub fn save(&self) -> io::Result<[PathBuf; 4]> {
        let paths = [
            super::figure_path("demo_hero-light")?,
            super::figure_path("demo_hero-dark")?,
            super::figure_path("demo_hero-light-static")?,
            super::figure_path("demo_hero-dark-static")?,
        ];
        for (path, (dark, motion)) in paths
            .iter()
            .zip([(false, true), (true, true), (false, false), (true, false)])
        {
            fs::write(path, self.svg(dark, motion)?)?;
        }
        Ok(paths)
    }

    /// A complete, standalone image; only the palette differs between variants.
    fn svg(&self, dark: bool, motion: bool) -> io::Result<String> {
        let invalid = || {
            io::Error::new(
                io::ErrorKind::InvalidInput,
                "hero needs a finite, timed flight and outage",
            )
        };
        let first = self.track.first().ok_or_else(invalid)?;
        let last = self.track.last().ok_or_else(invalid)?;
        if self.track.len() < 2
            || !self
                .track
                .iter()
                .all(|p| p.seconds.is_finite() && p.north_m.is_finite() && p.east_m.is_finite())
            || !self
                .track
                .windows(2)
                .all(|p| matches!(p, [a, b] if b.seconds > a.seconds))
            || self.outage_s.start < first.seconds
            || self.outage_s.end > last.seconds
            || self.outage_s.start >= self.outage_s.end
            || !self.outage_s.start.is_finite()
            || !self.outage_s.end.is_finite()
            || !self.navigation_error_m.is_finite()
            || self.navigation_error_m < 0.0
        {
            return Err(invalid());
        }
        let wind = self.wind_north_east_m_s;
        let speed = wind.0.hypot(wind.1);
        if !speed.is_finite() || speed <= 0.0 {
            return Err(invalid());
        }
        let (background, ink, muted, orange) = if dark {
            ("#0b1320", "#f4f7fa", "#8fa1b8", "#ff6a42")
        } else {
            ("#f4f7fa", "#0b1320", "#5a6a80", "#c93d17")
        };
        let (path, frames) = self.reveal(self.track);
        // Include the end boundary, so the final orange segment reaches the GNSS recovery position.
        let outage: Vec<_> = self
            .track
            .iter()
            .copied()
            .filter(|p| p.seconds >= self.outage_s.start && p.seconds <= self.outage_s.end)
            .collect();
        if outage.len() < 2 {
            return Err(invalid());
        }
        let (outage_path, outage_frames) = self.reveal(&outage);
        let animation = if motion {
            format!(
                "@media (prefers-reduced-motion:no-preference){{\n.track.reveal{{animation:flight 5s linear both}}.outage-mask{{animation:outage 5s linear both}}\n@keyframes flight{{{frames}}}\n@keyframes outage{{{outage_frames}}}\n}}"
            )
        } else {
            String::new()
        };
        let svg = format!(
            r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 800 500" role="img" aria-labelledby="title desc">
<title id="title">A simulated flight, there and back</title>
<desc id="desc">A quadrotor takes off, flies to a waypoint, hovers for 60 seconds, returns and lands. Wind is {speed:.2} metres per second. The orange dashed stretch marks GNSS withheld from {begin:.0} to {end:.0} seconds; peak navigation error is {error:.0} metres. Simulation only.</desc>
<style>
svg{{background:{background};color:{ink};font:16px Inter,system-ui,sans-serif}}
text{{fill:currentColor}}.muted{{fill:{muted}}}.track{{fill:none;stroke:{ink};stroke-width:3;stroke-linecap:round;stroke-linejoin:round}}
.outage{{stroke:{orange};stroke-width:5;stroke-dasharray:7 5}}.reveal{{stroke-dasharray:1;stroke-dashoffset:0}}
{animation}
</style>
<defs><mask id="outage-reveal" maskUnits="userSpaceOnUse" x="0" y="0" width="800" height="500"><path class="reveal outage-mask" d="{outage_path}" pathLength="1" fill="none" stroke="white" stroke-width="9"/></mask></defs>
<text x="32" y="36" font-weight="700">SIMULATION ONLY</text>
<text x="32" y="62" class="muted">True ground track · north ↑</text>
<path d="M390 442L521 94" fill="none" stroke="{muted}" stroke-dasharray="3 7"/>
<path class="track reveal" pathLength="1" d="{path}"/>
<path class="track outage" d="{outage_path}" mask="url(#outage-reveal)"/>
<circle cx="390" cy="442" r="5" fill="{ink}"/>
<circle cx="521" cy="94" r="5" fill="{ink}"/>
<text x="32" y="449">Take-off / land</text>
<text x="546" y="92">Waypoint</text>
<text x="546" y="116" class="muted">60 s hover</text>
<path d="M52 120l{wind_east:.1} {wind_south:.1}" stroke="{muted}" stroke-width="2"/>
<path d="M-8 -5L0 0L-8 5" fill="none" stroke="{muted}" stroke-width="2" transform="translate({wind_x:.1} {wind_y:.1}) rotate({wind_angle:.1})"/>
<text x="32" y="199" class="muted">Wind {speed:.2} m/s</text>
<path d="M32 260h45" class="track outage"/>
<text x="32" y="290">GNSS off {begin:.0}–{end:.0} s</text>
<text x="32" y="316" fill="{orange}" style="color:{orange}">≈ {error:.0} m peak</text>
<text x="32" y="340" class="muted">navigation error</text>
<path d="M630 442h87m-87 -4v8m87 -8v8" stroke="{muted}"/>
<text x="648" y="470" class="muted">200 m</text>
</svg>
"#,
            begin = self.outage_s.start,
            end = self.outage_s.end,
            error = self.navigation_error_m,
            wind_east = wind.1 / speed * 50.0,
            wind_south = -wind.0 / speed * 50.0,
            wind_x = 52.0 + wind.1 / speed * 50.0,
            wind_y = 120.0 - wind.0 / speed * 50.0,
            wind_angle = (-wind.0).atan2(wind.1).to_degrees(),
        );
        // No external fonts, resources, scripts or per-sample elements.
        Ok(svg)
    }

    /// Path geometry and reveal keyframes; distance sets dash offset, time sets keyframe percentage.
    fn reveal(&self, points: &[FlightPoint]) -> (String, String) {
        let mut path = String::new();
        let mut lengths = Vec::new();
        let mut distance = 0.0;
        let mut previous: Option<&FlightPoint> = None;
        for point in points {
            if let Some(previous) = previous {
                distance += (point.east_m - previous.east_m).hypot(point.north_m - previous.north_m);
            }
            lengths.push(distance);
            let command = if previous.is_none() { 'M' } else { 'L' };
            let _ = write!(
                path,
                "{command}{:.1} {:.1}",
                390.0 + point.east_m * 0.435,
                442.0 - point.north_m * 0.435
            );
            previous = Some(point);
        }
        let mut frames = String::from("0%{stroke-dashoffset:1}");
        if let (Some(first), Some(last)) = (self.track.first(), self.track.last()) {
            let duration = last.seconds - first.seconds;
            for (point, length) in points.iter().zip(lengths) {
                let progress = (point.seconds - first.seconds) / duration * 100.0;
                let offset = if distance > 0.0 { 1.0 - length / distance } else { 0.0 };
                let _ = write!(frames, "{progress:.3}%{{stroke-dashoffset:{offset:.5}}}");
            }
        }
        frames.push_str("100%{stroke-dashoffset:0}");
        (path, frames)
    }
}

#[cfg(test)]
mod tests {
    use super::{FlightPoint, HeroFlight};

    #[test]
    fn replay_preserves_hover_time_and_defaults_to_the_finished_flight() {
        let track = [
            FlightPoint {
                seconds: 0.0,
                north_m: 0.0,
                east_m: 0.0,
            },
            FlightPoint {
                seconds: 1.0,
                north_m: 100.0,
                east_m: 0.0,
            },
            FlightPoint {
                seconds: 3.0,
                north_m: 100.0,
                east_m: 0.0,
            },
            FlightPoint {
                seconds: 4.0,
                north_m: 0.0,
                east_m: 0.0,
            },
        ];
        let hero = HeroFlight {
            track: &track,
            outage_s: 1.0..3.0,
            navigation_error_m: 32.0,
            wind_north_east_m_s: (-5.0, 3.75),
        };
        let light = hero.svg(false, true).unwrap();
        assert!(light.contains("25.000%{stroke-dashoffset:0.50000}75.000%{stroke-dashoffset:0.50000}"));
        assert!(light.contains("stroke-dashoffset:0}"));
        // Every animation declaration is inside the opt-in media query; there is no SMIL to keep running.
        let (base, motion) = light
            .split_once("@media (prefers-reduced-motion:no-preference){")
            .unwrap();
        assert!(!base.contains("animation:"));
        assert_eq!(motion.matches("animation:").count(), 2);
        assert!(!light.contains("<animate") && !light.contains("<script") && !light.contains("infinite"));
        assert!(light.contains("aria-labelledby=\"title desc\""));
        assert!(hero.svg(true, true).unwrap().contains("background:#0b1320"));
        assert!(light.len() < 50_000);
        let still = hero.svg(false, false).unwrap();
        assert!(!still.contains("animation:") && !still.contains("@keyframes"));
        assert!(still.contains("stroke-dashoffset:0}"));
        let invalid = HeroFlight { track: &[], ..hero };
        assert!(invalid.svg(false, true).is_err());
    }
}
