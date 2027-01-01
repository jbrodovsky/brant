//! What only the log of a drive has: the scans of the lidar, and where they put the robot on its map.

use brant::map::LaserScan;
use serde::{Deserialize, Serialize, ser};
use serde_json::Value;
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::{angle, length};
use strapdown::{Micros, PlanarPose};

use strapdown_cli::log::LogItem;

/// The name of the records with a scan.
const SCAN: &str = "scan";

/// One turn of the lidar, and what the robot made of it, as the log of a drive has it.
///
/// Such a record is a [`LogItem::Extra`] on the channel `/extra/scan`. With the odometry of the wheels, which is in the log
/// too, the scans are all that the robot makes its map from.
#[derive(Clone, Debug, PartialEq)]
pub struct ScanRecord {
    /// When the robot got the scan.
    pub time: Micros,
    /// Where the robot was on its map at the end of the scan, as well as it knew then.
    pub on_the_map: PlanarPose,
    /// When the first beam was measured.
    pub started_at: Micros,
    /// The time from the first beam of this turn to the first of the next.
    pub duration: Micros,
    /// Where the first beam points, from the forward axis of the sensor towards the right.
    pub first_angle: Angle,
    /// The angle from one beam to the next.
    pub angle_step: Angle,
    /// Nothing nearer than this is seen.
    pub smallest_range: Length,
    /// Nothing farther than this is seen.
    pub largest_range: Length,
    /// How far each beam went, or `None` if nothing came back.
    pub ranges: Vec<Option<Length>>,
}

impl ScanRecord {
    /// The record of a `scan` that the robot got at `time`, and after which it was at a pose `on_the_map`.
    pub fn new(time: Micros, scan: &LaserScan<'_>, on_the_map: PlanarPose) -> Self {
        Self {
            time,
            on_the_map,
            started_at: scan.started_at,
            duration: scan.duration,
            first_angle: scan.first_angle,
            angle_step: scan.angle_step,
            smallest_range: scan.smallest_range,
            largest_range: scan.largest_range,
            ranges: scan.ranges.to_vec(),
        }
    }

    /// The scan, as a [`Mapper`](brant::map::Mapper) takes it.
    pub fn view(&self) -> LaserScan<'_> {
        LaserScan {
            started_at: self.started_at,
            duration: self.duration,
            first_angle: self.first_angle,
            angle_step: self.angle_step,
            smallest_range: self.smallest_range,
            largest_range: self.largest_range,
            ranges: &self.ranges,
        }
    }

    /// The record for a log.
    ///
    /// # Errors
    ///
    /// Returns an error if one of the numbers is not finite, since JSON has no such number.
    pub fn to_item(&self) -> Result<LogItem, serde_json::Error> {
        let fields = serde_json::from_value(serde_json::to_value(Fields::from(self))?)?;
        let (name, time) = (SCAN.to_owned(), self.time);
        let item = LogItem::Extra { name, time, fields };
        // `serde_json` writes `null` for a number that isn't finite, and that doesn't read back.
        if Self::from_item(&item)?.as_ref() == Some(self) {
            Ok(item)
        } else {
            Err(ser::Error::custom("a number is not finite"))
        }
    }

    /// The record that `item` is, or `None` if it is something else.
    ///
    /// # Errors
    ///
    /// Returns an error if the item has the name of this record, but not its fields.
    pub fn from_item(item: &LogItem) -> Result<Option<Self>, serde_json::Error> {
        match item {
            LogItem::Extra { name, time, fields } if name == SCAN => {
                let fields: Fields = serde_json::from_value(Value::Object(fields.clone()))?;
                Ok(Some(fields.at(*time)))
            }
            _ => Ok(None),
        }
    }
}

/// The fields of the JSON object.
#[derive(Serialize, Deserialize)]
struct Fields {
    north_m: f64,
    east_m: f64,
    heading_rad: f64,
    started_at_us: u64,
    duration_us: u64,
    first_angle_rad: f64,
    angle_step_rad: f64,
    smallest_range_m: f64,
    largest_range_m: f64,
    ranges_m: Vec<Option<f64>>,
}

impl From<&ScanRecord> for Fields {
    fn from(record: &ScanRecord) -> Self {
        let meters = |length: Length| length.get::<length::meter>();
        let radians = |angle: Angle| angle.get::<angle::radian>();
        Self {
            north_m: meters(record.on_the_map.north),
            east_m: meters(record.on_the_map.east),
            heading_rad: radians(record.on_the_map.heading),
            started_at_us: record.started_at.0,
            duration_us: record.duration.0,
            first_angle_rad: radians(record.first_angle),
            angle_step_rad: radians(record.angle_step),
            smallest_range_m: meters(record.smallest_range),
            largest_range_m: meters(record.largest_range),
            ranges_m: record.ranges.iter().map(|range| range.map(meters)).collect(),
        }
    }
}

impl Fields {
    fn at(self, time: Micros) -> ScanRecord {
        let meters = Length::new::<length::meter>;
        let radians = Angle::new::<angle::radian>;
        ScanRecord {
            time,
            on_the_map: PlanarPose {
                north: meters(self.north_m),
                east: meters(self.east_m),
                heading: radians(self.heading_rad),
            },
            started_at: Micros(self.started_at_us),
            duration: Micros(self.duration_us),
            first_angle: radians(self.first_angle_rad),
            angle_step: radians(self.angle_step_rad),
            smallest_range: meters(self.smallest_range_m),
            largest_range: meters(self.largest_range_m),
            ranges: self.ranges_m.into_iter().map(|range| range.map(meters)).collect(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn record() -> ScanRecord {
        let meters = Length::new::<length::meter>;
        let radians = Angle::new::<angle::radian>;
        ScanRecord {
            time: Micros(105_000),
            on_the_map: PlanarPose {
                north: meters(0.1),
                east: meters(-2.0 / 3.0),
                heading: radians(-3.0),
            },
            started_at: Micros(1_000),
            duration: Micros(100_000),
            first_angle: radians(-1.0),
            angle_step: radians(0.7),
            smallest_range: meters(0.15),
            largest_range: meters(12.0),
            ranges: vec![Some(meters(1.0 / 3.0)), None, Some(meters(11.9))],
        }
    }

    #[test]
    fn a_scan_comes_out_of_the_log_as_it_went_in() {
        let item = record().to_item().unwrap();
        assert_eq!(ScanRecord::from_item(&item).unwrap(), Some(record()));
        let scan = record();
        assert_eq!(ScanRecord::new(scan.time, &scan.view(), scan.on_the_map), scan);
    }

    #[test]
    fn a_pose_that_is_none_is_refused() {
        let mut record = record();
        record.on_the_map.north = Length::new::<length::meter>(f64::NAN);
        assert!(record.to_item().is_err());
        record.on_the_map.north = Length::default();
        record.ranges.push(Some(Length::new::<length::meter>(f64::INFINITY)));
        assert!(record.to_item().is_err());
    }

    #[test]
    fn other_items_are_no_scans() {
        let LogItem::Extra { time, fields, .. } = record().to_item().unwrap() else {
            panic!("a scan is an extra item");
        };
        let name = "path".to_owned();
        let other = LogItem::Extra { name, time, fields };
        assert_eq!(ScanRecord::from_item(&other).unwrap(), None);
    }
}
