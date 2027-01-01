//! What only the log of a flight has: the actuators, what the path asked for, what the vehicle was doing, and where it
//! had its position from.

use brant_flight::{FixedWingActuators, PathPoint, PathSetpoint, PropellerSpeeds};
use brant_msgs::message::{OutsideStatus, Status};
use serde::de::DeserializeOwned;
use serde::{Deserialize, Serialize, Serializer, ser};
use serde_json::{Map, Value};
use strapdown::Micros;
use strapdown::uom::si::f64::{Angle, AngularVelocity, Length, Velocity};
use strapdown::uom::si::{angle, angular_velocity, length, velocity};

use strapdown_cli::log::LogItem;

/// The name of the records with the actuators.
const ACTUATORS: &str = "actuators";
/// The name of the records with what the path asked for.
const PATH: &str = "path";
/// The name of the records with where the position comes from.
const SOURCES: &str = "sources";
/// The name of the records with what the vehicle is doing.
const STATUS: &str = "status";
/// The field that every record has already, beside its own.
const TIME: &str = "time_us";

/// What the actuators of a vehicle are set to.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ActuatorSettings {
    /// The speed of each rotor of a multirotor, in the order of [`brant_flight::multirotor`].
    Multirotor([AngularVelocity; 4]),
    /// The control surfaces and the throttle of a fixed-wing.
    FixedWing(FixedWingActuators),
    /// The speeds of the two propellers of a boat.
    PropellerBoat(PropellerSpeeds),
}

/// What the autopilot did at one time, as the log of a flight has it.
///
/// Such a record is a [`LogItem::Extra`], which a replay passes over.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum FlightRecord {
    /// What the autopilot set the actuators to, on the channel `/extra/actuators`.
    Actuators {
        /// From when on.
        time: Micros,
        /// The settings.
        settings: ActuatorSettings,
    },
    /// What the path asked for, on the channel `/extra/path`.
    Path {
        /// When.
        time: Micros,
        /// Which leg it was, counted from 1.
        leg: usize,
        /// The setpoint.
        setpoint: PathSetpoint,
    },
    /// Where the position came from, and how the sources outside of the autopilot were getting on, on the channel
    /// `/extra/sources`. It is the message that a vehicle sends over its serial line.
    Sources(OutsideStatus),
    /// What the vehicle was doing, on the channel `/extra/status`. It is the message that a vehicle sends over its serial
    /// line. Only a flight of a whole mission has it.
    Status(Status),
}

impl FlightRecord {
    /// The record for a log.
    ///
    /// # Errors
    ///
    /// Returns an error if one of the numbers is not finite, since JSON has no such number.
    pub fn to_item(&self) -> Result<LogItem, serde_json::Error> {
        match self {
            Self::Actuators { time, settings } => item(ACTUATORS, *time, &ActuatorsRecord::new(settings)),
            Self::Path { time, leg, setpoint } => item(PATH, *time, &PathRecord::new(*leg, setpoint)),
            Self::Sources(sources) => item(SOURCES, Micros(sources.time_us), sources),
            Self::Status(status) => {
                let item = item(STATUS, Micros(status.time_us), status)?;
                // `serde_json` writes `null` for a number that isn't finite, and that doesn't read back.
                Self::from_item(&item)?;
                Ok(item)
            }
        }
    }

    /// The record that `item` is, or `None` if it is something else.
    ///
    /// # Errors
    ///
    /// Returns an error if the item has the name of a flight's record, but not its fields.
    pub fn from_item(item: &LogItem) -> Result<Option<Self>, serde_json::Error> {
        let LogItem::Extra { name, time, fields } = item else {
            return Ok(None);
        };
        let time = *time;
        Ok(match name.as_str() {
            ACTUATORS => Some(Self::Actuators {
                time,
                settings: read::<ActuatorsRecord>(fields)?.into(),
            }),
            PATH => Some(read::<PathRecord>(fields)?.at(time)),
            SOURCES => Some(Self::Sources(read_message(time, fields)?)),
            STATUS => Some(Self::Status(read_message(time, fields)?)),
            _ => None,
        })
    }

    /// The name of its channel, for an error.
    pub(super) const fn channel(&self) -> &'static str {
        match self {
            Self::Actuators { .. } => "/extra/actuators",
            Self::Path { .. } => "/extra/path",
            Self::Sources(_) => "/extra/sources",
            Self::Status(_) => "/extra/status",
        }
    }
}

/// The item that has the fields of `record`, apart from its time.
fn item(name: &str, time: Micros, record: &impl Serialize) -> Result<LogItem, serde_json::Error> {
    let Value::Object(mut fields) = serde_json::to_value(record)? else {
        return Err(ser::Error::custom("the record is not an object"));
    };
    fields.remove(TIME);
    let name = name.to_owned();
    Ok(LogItem::Extra { name, time, fields })
}

fn read<R: DeserializeOwned>(fields: &Map<String, Value>) -> Result<R, serde_json::Error> {
    serde_json::from_value(Value::Object(fields.clone()))
}

/// The message with these `fields`, which has its time among them.
fn read_message<R: DeserializeOwned>(time: Micros, fields: &Map<String, Value>) -> Result<R, serde_json::Error> {
    let mut fields = fields.clone();
    fields.insert(TIME.to_owned(), time.0.into());
    serde_json::from_value(Value::Object(fields))
}

/// A number of a record. `serde_json` would write `null` for NaN and for infinity, so writing one is an error.
#[derive(Clone, Copy, Deserialize)]
#[serde(transparent)]
struct Number(f64);

impl Serialize for Number {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        if self.0.is_finite() {
            serializer.serialize_f64(self.0)
        } else {
            Err(ser::Error::custom("it holds a number that is not finite"))
        }
    }
}

/// The kinds have no field in common, so a reader tells them apart by their fields.
#[derive(Serialize, Deserialize)]
#[serde(untagged)]
enum ActuatorsRecord {
    Multirotor {
        rotor_speeds_rad_s: [Number; 4],
    },
    FixedWing {
        elevator_rad: Number,
        aileron_rad: Number,
        rudder_rad: Number,
        throttle: Number,
    },
    PropellerBoat {
        left_propeller_rad_s: Number,
        right_propeller_rad_s: Number,
    },
}

impl ActuatorsRecord {
    fn new(settings: &ActuatorSettings) -> Self {
        let radians = |angle: Angle| Number(angle.get::<angle::radian>());
        let turning = |speed: AngularVelocity| Number(speed.get::<angular_velocity::radian_per_second>());
        match settings {
            ActuatorSettings::Multirotor(speeds) => Self::Multirotor {
                rotor_speeds_rad_s: speeds.map(turning),
            },
            ActuatorSettings::PropellerBoat(speeds) => Self::PropellerBoat {
                left_propeller_rad_s: turning(speeds.left),
                right_propeller_rad_s: turning(speeds.right),
            },
            ActuatorSettings::FixedWing(settings) => Self::FixedWing {
                elevator_rad: radians(settings.elevator),
                aileron_rad: radians(settings.aileron),
                rudder_rad: radians(settings.rudder),
                throttle: Number(settings.throttle),
            },
        }
    }
}

impl From<ActuatorsRecord> for ActuatorSettings {
    fn from(record: ActuatorsRecord) -> Self {
        let radians = |number: Number| Angle::new::<angle::radian>(number.0);
        let turning = |number: Number| AngularVelocity::new::<angular_velocity::radian_per_second>(number.0);
        match record {
            ActuatorsRecord::Multirotor { rotor_speeds_rad_s } => Self::Multirotor(rotor_speeds_rad_s.map(turning)),
            ActuatorsRecord::PropellerBoat {
                left_propeller_rad_s,
                right_propeller_rad_s,
            } => Self::PropellerBoat(PropellerSpeeds {
                left: turning(left_propeller_rad_s),
                right: turning(right_propeller_rad_s),
            }),
            ActuatorsRecord::FixedWing {
                elevator_rad,
                aileron_rad,
                rudder_rad,
                throttle,
            } => {
                let settings = FixedWingActuators {
                    elevator: radians(elevator_rad),
                    aileron: radians(aileron_rad),
                    rudder: radians(rudder_rad),
                    throttle: throttle.0,
                };
                Self::FixedWing(settings)
            }
        }
    }
}

#[derive(Serialize, Deserialize)]
struct PathRecord {
    leg: usize,
    closest_north_m: Number,
    closest_east_m: Number,
    /// Above the ellipsoid.
    closest_height_m: Number,
    cross_track_m: Number,
    remaining_m: Option<Number>,
    leg_course_rad: Number,
    course_rad: Number,
    course_rate_rad_s: Number,
    speed_m_s: Number,
    climb_rate_m_s: Number,
}

impl PathRecord {
    fn new(leg: usize, setpoint: &PathSetpoint) -> Self {
        let meters = |length: Length| Number(length.get::<length::meter>());
        let radians = |angle: Angle| Number(angle.get::<angle::radian>());
        let meters_per_second = |speed: Velocity| Number(speed.get::<velocity::meter_per_second>());
        Self {
            leg,
            closest_north_m: meters(setpoint.closest.north),
            closest_east_m: meters(setpoint.closest.east),
            closest_height_m: meters(setpoint.closest.height),
            cross_track_m: meters(setpoint.cross_track),
            remaining_m: setpoint.remaining.map(meters),
            leg_course_rad: radians(setpoint.leg_course),
            course_rad: radians(setpoint.course),
            course_rate_rad_s: Number(setpoint.course_rate.get::<angular_velocity::radian_per_second>()),
            speed_m_s: meters_per_second(setpoint.speed),
            climb_rate_m_s: meters_per_second(setpoint.climb_rate),
        }
    }
}

impl PathRecord {
    fn at(self, time: Micros) -> FlightRecord {
        let record = self;
        let meters = |number: Number| Length::new::<length::meter>(number.0);
        let radians = |number: Number| Angle::new::<angle::radian>(number.0);
        let meters_per_second = |number: Number| Velocity::new::<velocity::meter_per_second>(number.0);
        FlightRecord::Path {
            time,
            leg: record.leg,
            setpoint: PathSetpoint {
                closest: PathPoint {
                    north: meters(record.closest_north_m),
                    east: meters(record.closest_east_m),
                    height: meters(record.closest_height_m),
                },
                cross_track: meters(record.cross_track_m),
                remaining: record.remaining_m.map(meters),
                leg_course: radians(record.leg_course_rad),
                course: radians(record.course_rad),
                course_rate: AngularVelocity::new::<angular_velocity::radian_per_second>(record.course_rate_rad_s.0),
                speed: meters_per_second(record.speed_m_s),
                climb_rate: meters_per_second(record.climb_rate_m_s),
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use brant_msgs::message::{
        Aid, Armed, CommanderStatus, Disarmed, Doubts, Failsafe, Failures, GnssUse, MOST_AIDS, MOST_OBSTACLES,
        Manoeuvre, Missing, Mode, NotReady, Obstacle, OutsideAid, OutsideTrouble, PositionSource, Stage,
    };

    use super::*;

    fn actuators(time: u64, settings: ActuatorSettings) -> FlightRecord {
        FlightRecord::Actuators {
            time: Micros(time),
            settings,
        }
    }

    /// What a path asked for at `time`, with so many metres left on its leg.
    fn path(time: u64, remaining: Option<f64>) -> FlightRecord {
        let meters = Length::new::<length::meter>;
        let setpoint = PathSetpoint {
            closest: PathPoint {
                north: meters(133.5),
                east: meters(134.5),
                height: meters(135.5),
            },
            cross_track: meters(136.5),
            remaining: remaining.map(meters),
            leg_course: Angle::new::<angle::radian>(138.5),
            course: Angle::new::<angle::radian>(139.5),
            course_rate: AngularVelocity::new::<angular_velocity::radian_per_second>(140.5),
            speed: Velocity::new::<velocity::meter_per_second>(141.5),
            climb_rate: Velocity::new::<velocity::meter_per_second>(142.5),
        };
        FlightRecord::Path {
            time: Micros(time),
            leg: 132,
            setpoint,
        }
    }

    /// No two numbers of a record are equal.
    #[test]
    fn each_record_has_its_fields_and_reads_back() {
        let rotors = [122.5, 123.5, 124.5, 125.5].map(AngularVelocity::new::<angular_velocity::radian_per_second>);
        let surfaces = FixedWingActuators {
            elevator: Angle::new::<angle::radian>(127.5),
            aileron: Angle::new::<angle::radian>(128.5),
            rudder: Angle::new::<angle::radian>(129.5),
            throttle: 130.5,
        };
        let turning = AngularVelocity::new::<angular_velocity::radian_per_second>;
        let propellers = PropellerSpeeds {
            left: turning(119.5),
            right: turning(120.5),
        };
        for (record, expected_name, json) in [
            (
                actuators(118, ActuatorSettings::PropellerBoat(propellers)),
                "actuators",
                r#"{"left_propeller_rad_s":119.5,"right_propeller_rad_s":120.5}"#,
            ),
            (
                actuators(121, ActuatorSettings::Multirotor(rotors)),
                "actuators",
                r#"{"rotor_speeds_rad_s":[122.5,123.5,124.5,125.5]}"#,
            ),
            (
                actuators(126, ActuatorSettings::FixedWing(surfaces)),
                "actuators",
                r#"{"elevator_rad":127.5,"aileron_rad":128.5,"rudder_rad":129.5,"throttle":130.5}"#,
            ),
            (
                path(131, Some(137.5)),
                "path",
                r#"{"leg":132,"closest_north_m":133.5,"closest_east_m":134.5,"closest_height_m":135.5,"cross_track_m":136.5,"remaining_m":137.5,"leg_course_rad":138.5,"course_rad":139.5,"course_rate_rad_s":140.5,"speed_m_s":141.5,"climb_rate_m_s":142.5}"#,
            ),
            // An orbit without a number of turns has no end.
            (
                path(143, None),
                "path",
                r#"{"leg":132,"closest_north_m":133.5,"closest_east_m":134.5,"closest_height_m":135.5,"cross_track_m":136.5,"remaining_m":null,"leg_course_rad":138.5,"course_rad":139.5,"course_rate_rad_s":140.5,"speed_m_s":141.5,"climb_rate_m_s":142.5}"#,
            ),
        ] {
            let item = record.to_item().unwrap();
            let LogItem::Extra { name, fields, .. } = &item else {
                panic!("{item:?}");
            };
            assert_eq!(name, expected_name);
            assert_eq!(record.channel(), format!("/extra/{name}"));
            assert_eq!(
                Value::Object(fields.clone()),
                serde_json::from_str::<Value>(json).unwrap()
            );
            assert_eq!(FlightRecord::from_item(&item).unwrap(), Some(record));
        }
    }

    #[test]
    fn a_status_with_a_number_that_is_not_finite_is_an_error() {
        let disarmed = |spread| {
            let mut obstacles = [None; MOST_OBSTACLES];
            obstacles[0] = Some(Obstacle::Alignment(Missing::Moving {
                accel_spread_m_s2: spread,
                accel_offset_m_s2: 0.0,
                gyro_spread_deg_s: 0.0,
                gyro_mean_deg_s: 0.0,
            }));
            FlightRecord::Status(Status {
                time_us: 1,
                commander: CommanderStatus::Disarmed(Disarmed {
                    ready: Err(NotReady(obstacles)),
                    starts_from: Some(PositionSource::Gnss),
                    noisy_imu: None,
                    gave_up: None,
                    failed: None,
                }),
            })
        };
        let item = disarmed(0.5).to_item().unwrap();
        assert_eq!(FlightRecord::from_item(&item).unwrap(), Some(disarmed(0.5)));
        disarmed(f32::NAN).to_item().unwrap_err();
        disarmed(f32::INFINITY).to_item().unwrap_err();
    }

    /// Version 15 of the messages didn't say which receivers are left out.
    #[test]
    fn a_log_of_an_older_brant_still_reads() {
        let sources = OutsideStatus::new(Micros(5), &brant_flight::Status::default());
        let mut item = FlightRecord::Sources(sources).to_item().unwrap();
        let LogItem::Extra { fields, .. } = &mut item else {
            panic!("{item:?}");
        };
        fields.remove("receivers_left_out_us").unwrap();
        assert_eq!(
            FlightRecord::from_item(&item).unwrap(),
            Some(FlightRecord::Sources(sources))
        );
    }

    /// These are the messages of the serial line, whose own tests cover all that can be in them.
    #[test]
    fn what_the_vehicle_says_reads_back() {
        let stage = Stage {
            mode: Mode::Return,
            item: 2,
            manoeuvre: Manoeuvre::Line,
        };
        let status = Status {
            time_us: 144,
            commander: CommanderStatus::Armed(Armed {
                stage,
                held: None,
                failsafe: Some(Failsafe::OutsideFence { fence: 1 }),
                is_on_the_ground: false,
                is_committed: true,
                doubts: Doubts::default(),
                refused_leg: None,
                failures: Failures::default(),
            }),
        };
        let mut aids = [None; MOST_AIDS];
        aids[0] = Some(OutsideAid {
            source: 7,
            aid: Aid::Position,
            is_in_reserve: true,
            used_at_us: Some(145),
            trouble: Some(OutsideTrouble::TooOld),
            since_us: 146,
        });
        let sources = OutsideStatus {
            time_us: 147,
            position_source: Some(PositionSource::Outside(7)),
            gnss: Some(GnssUse::Doubted),
            aids,
            receivers_left_out_us: [None, Some(148), None],
        };
        for (record, expected_name, expected_time, pointer, value) in [
            (
                FlightRecord::Status(status),
                "status",
                144,
                "/commander/Armed/failsafe/OutsideFence/fence",
                1,
            ),
            (
                FlightRecord::Sources(sources),
                "sources",
                147,
                "/position_source/Outside",
                7,
            ),
        ] {
            let item = record.to_item().unwrap();
            let LogItem::Extra { name, time, fields } = &item else {
                panic!("{item:?}");
            };
            assert_eq!((name.as_str(), time.0), (expected_name, expected_time));
            assert_eq!(record.channel(), format!("/extra/{name}"));
            // The log gives every record its time.
            assert!(!fields.contains_key("time_us"));
            let fields = Value::Object(fields.clone());
            assert_eq!(fields.pointer(pointer), Some(&value.into()), "{fields}");
            assert_eq!(FlightRecord::from_item(&item).unwrap(), Some(record));
        }
    }

    #[test]
    fn a_number_that_is_not_finite_is_refused() {
        let message = path(1, Some(f64::NAN)).to_item().unwrap_err().to_string();
        assert!(message.contains("not finite"), "{message}");
    }

    #[test]
    fn a_record_of_another_program_is_none_of_a_flight() {
        let other = |name: &str| LogItem::Extra {
            name: name.to_owned(),
            time: Micros(1),
            fields: Map::new(),
        };
        assert_eq!(FlightRecord::from_item(&other("battery")).unwrap(), None);
        assert!(FlightRecord::from_item(&other("path")).is_err());
    }
}
