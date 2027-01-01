//! A GNSS receiver whose positions go off ever further in a simulated flight.

use strapdown::uom::si::length;
use strapdown::{Ecef, Geodetic, Micros, Position, SensorEvent, SensorSample, Vec3};

use super::error::{FlightError, Section};
use crate::config::GnssDriftConfig;

/// The drift of one receiver.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct GnssDrift {
    receiver: u8,
    /// In m/s to the north, to the east and down.
    drift: [f64; 3],
    begin: Micros,
    end: Micros,
}

impl GnssDrift {
    /// That of `config`, for a vehicle with so many `receivers`.
    pub(super) fn new(config: &GnssDriftConfig, receivers: u8) -> Result<Self, FlightError> {
        let section = Section::new("`gnss_drift` in `[source]`");
        if config.receiver >= receivers {
            return Err(section.refuse(format!(
                "receiver: the vehicle has {receivers}, and the number of the first is 0, so there is no number {}",
                config.receiver
            )));
        }
        for speed in config.drift_ned_m_s {
            section.finite("drift_ned_m_s", speed)?;
        }
        let micros = |key: &str, seconds| {
            Micros::from_seconds(seconds)
                .ok_or_else(|| section.refuse(format!("{key}: it can't be counted in microseconds")))
        };
        let begin = section.zero_or_more("begin_s", config.begin_s)?;
        let end = match config.duration_s {
            None => Micros(u64::MAX),
            Some(duration) => micros("duration_s", begin + section.more_than_zero("duration_s", duration)?)?,
        };
        Ok(Self {
            receiver: config.receiver,
            drift: config.drift_ned_m_s,
            begin: micros("begin_s", begin)?,
            end,
        })
    }

    /// Moves the position in `event`, if it is from this receiver and of this time.
    pub(super) fn change(&self, event: &mut SensorEvent) {
        if !(self.begin..self.end).contains(&event.measured_at) {
            return;
        }
        let position = match &mut event.sample {
            SensorSample::Gnss(fix) if self.receiver == 0 => &mut fix.position,
            SensorSample::Position(fix) if self.receiver > 0 && fix.source.0 == self.receiver => &mut fix.position,
            _ => return,
        };
        let seconds = event.measured_at.since(self.begin).unwrap_or_default().as_seconds();
        if let Some(moved) = moved_by(position, self.drift.map(|speed| speed * seconds)) {
            *position = moved;
        }
    }
}

/// The `position` so many metres further to the north, to the east and down. There are no such directions at the centre of the
/// Earth.
fn moved_by(position: &Vec3<Ecef, Position>, [north, east, down]: [f64; 3]) -> Option<Vec3<Ecef, Position>> {
    let place = Geodetic::from_ecef(position).ok()?;
    Some(*position + place.ned_to_ecef() * Vec3::north_east_down::<length::meter>(north, east, down))
}
