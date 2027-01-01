//! The questions about a flight. Each answer goes into the template, which keeps every other option.

use std::io::{BufRead, Write};
use std::ops::RangeInclusive;
use std::path::PathBuf;

use strapdown_cli::config::EstimatorKind;
use toml::Value;

use super::console::{Choice, Console};
use super::mission::ask_mission;
use super::template::Template;
use super::{FileKind, SetupError, write_new};
use crate::config::VehicleKind;

const START: &str = "[source.start]";
const WIND: &str = "[source.wind]";
const LEG: &str = "[[leg]]";

/// The name of a vehicle in a config file.
pub(super) const fn name_of(vehicle: VehicleKind) -> &'static str {
    match vehicle {
        VehicleKind::Multirotor => "multirotor",
        VehicleKind::FixedWing => "fixed-wing",
    }
}

/// What the vehicle flies.
#[derive(Clone, Copy)]
enum Task {
    Legs,
    Mission,
    GroundStation,
}

/// What stands for a part in a config file: its `kind`, with a few words on it.
const fn part(kind: &'static str, about: &'static str) -> Choice<&'static str> {
    Choice {
        value: kind,
        name: kind,
        about,
    }
}

pub(super) const VEHICLES: [Choice<VehicleKind>; 2] = [
    Choice {
        value: VehicleKind::Multirotor,
        name: "multirotor",
        about: "PX4's x500, a quadrotor of 2 kg",
    },
    Choice {
        value: VehicleKind::FixedWing,
        name: "fixed-wing",
        about: "the Aerosonde, an aircraft with a wingspan of 2.9 m",
    },
];

const TASKS: [Choice<Task>; 3] = [
    Choice {
        value: Task::Legs,
        name: "legs",
        about: "a short round trip in the air, which you can change in the file",
    },
    Choice {
        value: Task::Mission,
        name: "mission",
        about: "a mission file, from the ground to the ground",
    },
    Choice {
        value: Task::GroundStation,
        name: "ground-station",
        about: "what QGroundControl, or another ground station, sends it",
    },
];

const WINDS: [Choice<&str>; 3] = [
    part("none", "still air"),
    part("steady", "the same wind everywhere"),
    part("gusts", "a wind with gusts"),
];

const OUTAGES: [Choice<bool>; 2] = [
    Choice {
        value: false,
        name: "no",
        about: "there are fixes all the time",
    },
    Choice {
        value: true,
        name: "yes",
        about: "there are none for a while",
    },
];

const ESTIMATORS: [Choice<&str>; 3] = [
    part(EstimatorKind::Ekf.name(), "an extended Kalman filter"),
    part(EstimatorKind::Ukf.name(), "an unscented Kalman filter"),
    part(
        EstimatorKind::FullStateEkf.name(),
        "an extended one with the attitude as roll, pitch and heading",
    ),
];

const PATH_LAWS: [Choice<&str>; 4] = [
    part("line-of-sight", "aims at a point of the leg ahead"),
    part("integral-line-of-sight", "the same, and takes a steady error out"),
    part("pure-pursuit", "flies an arc to a point of the leg"),
    part("vector-field", "crosses to the leg at an angle that gets smaller"),
];

const ATTITUDE_LAWS: [Choice<&str>; 2] = [
    part("geometric", "knows the inertia, and has no integral"),
    part("pid", "a PID for each axis"),
];

/// Where the legs begin, in metres above the ellipsoid and in degrees from north.
struct Start {
    height: f64,
    course: f64,
}

/// The round trip that suits a vehicle, in metres and m/s: a line ahead, one and a half circles, and a line back.
struct RoundTrip {
    length: f64,
    climb: f64,
    radius: f64,
    speed: f64,
}

impl RoundTrip {
    const fn of(vehicle: VehicleKind) -> Self {
        match vehicle {
            VehicleKind::Multirotor => Self {
                length: 150.0,
                climb: 10.0,
                radius: 25.0,
                speed: 5.0,
            },
            VehicleKind::FixedWing => Self {
                length: 1500.0,
                climb: 60.0,
                radius: 150.0,
                speed: 25.0,
            },
        }
    }

    /// Writes the three legs of a flight that starts like this. The first one goes on along the course, because an
    /// aircraft needs hundreds of metres to turn onto another one.
    fn write(&self, template: &mut Template, start: &Start) -> Result<(), SetupError> {
        let (sine, cosine) = libm::sincos(start.course.to_radians());
        let high = hundredths(start.height + self.climb);
        let legs = [
            [self.length, 0.0, high],
            [self.length, self.radius, high],
            [0.0, 2.0 * self.radius, start.height],
        ];
        for (number, [ahead, right, height]) in (0..).zip(legs) {
            let north = hundredths(ahead * cosine - right * sine);
            let east = hundredths(ahead * sine + right * cosine);
            for (key, value) in [
                ("north_m", north),
                ("east_m", east),
                ("height_m", height),
                ("speed_m_s", self.speed),
            ] {
                template.set(LEG, number, key, &value.into())?;
            }
        }
        template.set(LEG, 1, "radius_m", &self.radius.into())
    }
}

/// A flight whose questions are being asked.
struct Guide<R, W> {
    console: Console<R, W>,
    template: Template,
    /// The text of the mission file, if it is to be made too.
    mission: Option<String>,
}

/// What came of the questions.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct Guided {
    /// The config file.
    pub path: PathBuf,
    /// The mission file that it names, if it names one.
    pub mission: Option<PathBuf>,
}

/// Asks in `output` for the settings of a flight, reads the answers from `input`, and writes the config file.
///
/// An empty answer takes the default. One that can't be used is asked for again. The file has every other option too,
/// commented out. If it can't be written to `file`, or if that is `None`, its name is asked for. If the vehicle flies a
/// mission and there is no such file yet, it offers to make that too.
///
/// # Errors
///
/// Returns a [`SetupError`] if `file` is there already, if the answers end too early, or if a question can't be asked.
/// Then nothing was written. If only the mission file can't be written, the error says so, and the config is there.
///
/// # Examples
///
/// ```no_run
/// use std::io;
///
/// use brant_cli::setup::guide;
///
/// let made = guide(io::stdin().lock(), io::stdout().lock(), None)?;
/// assert!(made.path.exists());
/// # Ok::<(), brant_cli::setup::SetupError>(())
/// ```
pub fn guide(input: impl BufRead, output: impl Write, file: Option<PathBuf>) -> Result<Guided, SetupError> {
    SetupError::refuse_existing(file.as_deref())?;
    let mut guide = Guide {
        console: Console::new(input, output),
        template: Template::read(FileKind::Flight.template()),
        mission: None,
    };
    guide
        .console
        .say("This makes a config file for a flight in the simulator. Enter takes what is in [brackets].")?;
    let mission = guide.ask_everything()?;
    let text = guide.template.to_string();
    let path = guide
        .console
        .write_file(file, "The config file to write", "flight.toml", &text)?;
    if let Some((path, text)) = mission.as_deref().zip(guide.mission) {
        write_new(path, &text)?;
    }
    Ok(Guided { path, mission })
}

impl<R: BufRead, W: Write> Guide<R, W> {
    /// Asks for all settings. Returns the mission file, if the vehicle flies one.
    fn ask_everything(&mut self) -> Result<Option<PathBuf>, SetupError> {
        let vehicle = self.console.choose("Which vehicle?", &VEHICLES, "multirotor")?;
        self.set("[vehicle]", "kind", name_of(vehicle))?;
        let task = self.console.choose("What does it fly?", &TASKS, "legs")?;
        let mission = self.ask_mission(task)?;
        let start = self.ask_start(task)?;
        if matches!(task, Task::Legs) {
            RoundTrip::of(vehicle).write(&mut self.template, &start)?;
        }
        self.ask_wind(vehicle)?;
        self.ask_outage()?;
        self.ask_parts(vehicle)?;
        self.console.say("")?;
        let folder = self.console.text("The folder for the log and the plots", "flight")?;
        self.set("[output]", "folder", folder)?;
        Ok(mission)
    }

    fn set(&mut self, section: &'static str, key: &'static str, value: impl Into<Value>) -> Result<(), SetupError> {
        self.template.set(section, 0, key, &value.into())
    }

    /// Writes what the vehicle flies, but for the legs. Asks for the mission file if it flies one.
    fn ask_mission(&mut self, task: Task) -> Result<Option<PathBuf>, SetupError> {
        if matches!(task, Task::Legs) {
            return Ok(None);
        }
        (0..3).for_each(|number| self.template.leave_out(LEG, number));
        if matches!(task, Task::GroundStation) {
            // Where QGroundControl listens on the same computer.
            self.set("[mavlink]", "address", "127.0.0.1:14550")?;
            return Ok(None);
        }
        let file = self.console.text("The mission file", "mission.toml")?;
        self.set("[mission]", "file", file.as_str())?;
        let path = PathBuf::from(&file);
        if !path.exists()
            && self
                .console
                .confirm(&format!("There is no {file} yet. Make it now?"), true)?
        {
            self.mission = Some(ask_mission(&mut self.console)?);
        }
        Ok(Some(path))
    }

    /// Asks where the flight starts.
    fn ask_start(&mut self, task: Task) -> Result<Start, SetupError> {
        self.console.say("\nWhere does it start?")?;
        let (height, course) = match task {
            Task::Legs => ("Height above the ellipsoid, in metres", "Course, in degrees from north"),
            Task::Mission | Task::GroundStation => (
                "Height of the ground above the ellipsoid, in metres",
                "Where the nose or the launcher points, in degrees from north",
            ),
        };
        self.ask_number("Latitude, in degrees", "latitude_deg", 45.0, -90.0..=90.0)?;
        self.ask_number("Longitude, in degrees", "longitude_deg", 10.0, -180.0..=180.0)?;
        Ok(Start {
            height: self.ask_number(height, "height_m", 250.0, -900.0..=19_900.0)?,
            course: self.ask_number(course, "course_deg", 0.0, -360.0..=360.0)?,
        })
    }

    /// Asks for a number of the start, and sets its key.
    fn ask_number(
        &mut self,
        question: &str,
        key: &'static str,
        default: f64,
        range: RangeInclusive<f64>,
    ) -> Result<f64, SetupError> {
        let number = self.console.number(question, default, range)?;
        self.set(START, key, number)?;
        Ok(number)
    }

    fn ask_wind(&mut self, vehicle: VehicleKind) -> Result<(), SetupError> {
        let kind = self.console.choose("How is the wind?", &WINDS, "none")?;
        self.set(WIND, "kind", kind)?;
        if kind == "none" {
            return Ok(());
        }
        let speed = self.console.number("How fast, in m/s", 4.0, 0.0..=50.0)?;
        let question = "Where it comes from, in degrees from north";
        let from = self.console.number(question, 270.0, -360.0..=360.0)?.to_radians();
        self.set(WIND, "to_north_m_s", hundredths(-speed * libm::cos(from)))?;
        self.set(WIND, "to_east_m_s", hundredths(-speed * libm::sin(from)))?;
        if kind == "gusts" {
            let through_the_air = match vehicle {
                VehicleKind::Multirotor => libm::hypot(RoundTrip::of(vehicle).speed, speed),
                VehicleKind::FixedWing => RoundTrip::of(vehicle).speed,
            };
            self.set(WIND, "speed_at_20_feet_m_s", speed)?;
            self.set(WIND, "height_above_ground_m", 50.0)?;
            self.set(WIND, "airspeed_m_s", hundredths(through_the_air))?;
        }
        Ok(())
    }

    fn ask_outage(&mut self) -> Result<(), SetupError> {
        if !self.console.choose("Does it lose GNSS on the way?", &OUTAGES, "no")? {
            return Ok(());
        }
        let begin = self
            .console
            .number("When, in seconds from the start", 30.0, 0.0..=1e6)?;
        let duration = self.console.number("For how long, in seconds", 20.0, 0.001..=1e6)?;
        let outage = toml::Table::from_iter([
            ("begin_s".to_owned(), begin.into()),
            ("duration_s".to_owned(), duration.into()),
        ]);
        self.set("[source]", "gnss_outage", outage)
    }

    /// Asks for the parts of the autopilot.
    fn ask_parts(&mut self, vehicle: VehicleKind) -> Result<(), SetupError> {
        let (path_law, attitude_law) = match vehicle {
            VehicleKind::Multirotor => ("line-of-sight", "geometric"),
            VehicleKind::FixedWing => ("vector-field", "pid"),
        };
        let question = "Which filter works out where it is?";
        let estimator = self.console.choose(question, &ESTIMATORS, "ekf")?;
        self.set("[estimator]", "kind", estimator)?;
        let guidance = self
            .console
            .choose("Which law steers along the path?", &PATH_LAWS, path_law)?;
        self.set("[guidance]", "kind", guidance)?;
        let question = "Which law holds the attitude?";
        let controller = self.console.choose(question, &ATTITUDE_LAWS, attitude_law)?;
        self.set("[controller]", "kind", controller)
    }
}

/// The number with two decimals, and without a minus before a zero.
pub(super) fn hundredths(number: f64) -> f64 {
    libm::round(number * 100.0) / 100.0 + 0.0
}
