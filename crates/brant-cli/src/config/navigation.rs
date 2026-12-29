//! The section `[navigation]`, which is the same in the files of a flight, a trip and a drive: in which frame the vehicle navigates.

use serde::Deserialize;

use super::{LocalFrameConfig, LocalStartConfig, OutageConfig, PoseSensorConfig};

/// Whether a vehicle navigates on the Earth or in a frame of its own, and what it needs there.
///
/// `frame` chooses. Without it, a flight and a trip are on the Earth, and a drive is in a local frame. On the command line, `--planar`
/// and `--geodetic` win over it.
///
/// - In a **local frame**, positions are north, east and up of an origin that somebody has chosen, such as a corner of the room. There
///   is no GNSS, no magnetic field and no Earth rate. [`start`](Self::start), [`pose`](Self::pose) and the two outages are for it.
/// - On the **Earth**, a flight and a trip have their place in `[source.start]`, and a drive the one of its floor plan in
///   [`origin`](Self::origin).
///
/// What is only for a local frame is an error in a file that navigates on the Earth. If the flag has chosen that, it is left out, with
/// a warning. A place on the Earth isn't used in a local frame, with a warning too. So one file can be for both frames, unless it has
/// something that a local frame refuses: `[sensors.gnss]`, `[sensors.mag]`, `[sensors.airspeed]`, an outage of GNSS or the
/// magnetometer in `[source]`, or `most_imu_noise` in `[arming]`.
///
/// # Examples
///
/// ```
/// use brant_cli::config::{FrameKind, NavigationConfig, PoseConfig, PoseKind};
///
/// let section = r#"
///     frame = "local"
///     pose = { kind = "motion-capture" }
/// "#;
/// let config = NavigationConfig {
///     frame: Some(FrameKind::Local),
///     pose: Some(PoseConfig::new(PoseKind::MotionCapture)),
///     ..NavigationConfig::default()
/// };
/// assert_eq!(toml::from_str::<NavigationConfig>(section)?, config);
/// # Ok::<(), toml::de::Error>(())
/// ```
#[derive(Clone, Copy, Debug, Default, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct NavigationConfig {
    /// The frame. Without it, a flight and a trip are `geodetic`, and a drive is `local`.
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub frame: Option<FrameKind>,
    /// Only in a local frame: where the vehicle stands or floats at first. Without it, that is the origin, or the start of the floor
    /// plan for a drive.
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub start: Option<NavigationStartConfig>,
    /// Only for a drive on the Earth, which needs it: where the origin of the floor plan is.
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub origin: Option<OriginConfig>,
    /// Only for a flight or a trip in a local frame: what shows the vehicle where it is. A flight needs it. A robot has its lidar.
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub pose: Option<PoseConfig>,
    /// A time in which that shows nothing.
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub pose_outage: Option<OutageConfig>,
    /// The same for the barometer and the range finder together, in a local frame.
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub height_outage: Option<OutageConfig>,
}

/// The frames to choose from.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum FrameKind {
    /// A room or a harbour: north, east and up of an origin that somebody has chosen.
    Local,
    /// The Earth: latitudes, longitudes and heights above the ellipsoid.
    Geodetic,
}

/// Where a vehicle in a local frame is before it sets out, from the origin of the frame.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct NavigationStartConfig {
    /// How far to the north, in metres. The start is at most 100 km from the origin.
    /// Unit: metres. Default: required.
    pub north_m: f64,
    /// How far to the east, in metres.
    /// Unit: metres. Default: required.
    pub east_m: f64,
    /// Where the nose points, clockwise from north. From -360 to 360.
    /// Unit: degrees. Default: required.
    pub heading_deg: f64,
    /// How high the floor or the water is above the origin. A drive has its floor at 0.
    /// Unit: metres. Default: `0.0`.
    #[serde(default)]
    pub ground_m: f64,
    /// Whether the autopilot is told that it starts there. With `false`, the vehicle is there, but has to find that out with
    /// `[navigation.pose]`. A drive is always told.
    /// Unit: none (dimensionless or a table). Default: `true`.
    #[serde(default = "NavigationStartConfig::default_assigned")]
    pub assigned: bool,
}

impl NavigationStartConfig {
    /// The furthest that a start may be from the origin, in metres. The autopilot refuses one that is further away.
    pub const FURTHEST_M: f64 = 100_000.0;
    /// The largest heading, in degrees, clockwise and anticlockwise.
    pub const LARGEST_HEADING_DEG: f64 = 360.0;

    /// Somebody who writes a start down knows it.
    #[must_use]
    pub const fn default_assigned() -> bool {
        true
    }

    /// Checks that a place, which is this far north, east and up of the origin, is near enough for the autopilot.
    pub(crate) fn check_distance([north, east, up]: [f64; 3]) -> Result<(), String> {
        let furthest = Self::FURTHEST_M;
        if north.hypot(east).hypot(up) <= furthest {
            return Ok(());
        }
        let keys = if up == 0.0 {
            "north_m and east_m"
        } else {
            "north_m, east_m and ground_m"
        };
        Err(format!(
            "{keys}: together, they must not lead further than {furthest} m away from the origin"
        ))
    }
}

/// The place on the Earth of the origin of a floor plan. Its north is that of the Earth.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct OriginConfig {
    /// The latitude.
    /// Unit: degrees. Default: required.
    pub latitude_deg: f64,
    /// The longitude.
    /// Unit: degrees. Default: required.
    pub longitude_deg: f64,
    /// The height of the floor above the ellipsoid.
    /// Unit: metres. Default: required.
    pub height_m: f64,
}

/// What shows a vehicle in a local frame its position and its heading. Each number that is `None` is that of the [kind](Self::kind).
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PoseConfig {
    /// Which one it is.
    /// Unit: none (dimensionless or a table). Default: required.
    pub kind: PoseKind,
    /// The standard deviation of the position along each axis.
    #[serde(default)]
    /// Unit: metres. Default: omitted; see the description for its effect.
    pub position_m: Option<f64>,
    /// The standard deviation of the heading.
    #[serde(default)]
    /// Unit: degrees. Default: omitted; see the description for its effect.
    pub heading_deg: Option<f64>,
    /// Whether it shows the height too.
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub shows_height: Option<bool>,
    /// The time from one fix to the next.
    #[serde(default)]
    /// Unit: seconds. Default: omitted; see the description for its effect.
    pub interval_s: Option<f64>,
    /// How late a fix comes.
    #[serde(default)]
    /// Unit: seconds. Default: omitted; see the description for its effect.
    pub delay_s: Option<f64>,
}

/// The sources of a pose to choose from.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum PoseKind {
    /// Cameras on the walls: good to 2 mm and 0.3 degrees, every 0.04 s and 0.012 s late, with the height.
    MotionCapture,
    /// A camera on board that sees tags: good to 3 cm and 1 degree, every 0.1 s and 0.05 s late, with the height.
    Tags,
    /// A lidar that scans level, with a map: good to 3 cm and 1 degree, every 0.2 s and 0.105 s late, without a height.
    FlatLidar,
}

impl PoseConfig {
    /// One of this `kind`, with all its numbers.
    pub const fn new(kind: PoseKind) -> Self {
        Self {
            kind,
            position_m: None,
            heading_deg: None,
            shows_height: None,
            interval_s: None,
            delay_s: None,
        }
    }
}

impl From<PoseConfig> for PoseSensorConfig {
    fn from(config: PoseConfig) -> Self {
        let usual = match config.kind {
            PoseKind::MotionCapture => Self::motion_capture(),
            PoseKind::Tags => Self::tags(),
            PoseKind::FlatLidar => Self::flat_lidar(),
        };
        Self {
            position_m: config.position_m.unwrap_or(usual.position_m),
            heading_deg: config.heading_deg.unwrap_or(usual.heading_deg),
            shows_height: config.shows_height.unwrap_or(usual.shows_height),
            interval_s: config.interval_s.unwrap_or(usual.interval_s),
            delay_s: config.delay_s.unwrap_or(usual.delay_s),
        }
    }
}

impl NavigationConfig {
    /// Whether this is in a local frame, for a command that has the `usual` frame if nobody says which.
    pub(crate) fn is_local(&self, usual: FrameKind) -> bool {
        self.frame.unwrap_or(usual) == FrameKind::Local
    }

    /// Takes the frame that somebody `asked` for on the command line, and leaves out what is only for a local frame if that is the
    /// Earth. Returns what to say about that.
    pub(super) fn ask(&mut self, asked: Option<FrameKind>) -> Option<String> {
        self.frame = asked.or(self.frame);
        if asked != Some(FrameKind::Geodetic) {
            return None;
        }
        let unused = self.only_local();
        *self = Self {
            frame: self.frame,
            origin: self.origin,
            ..Self::default()
        };
        (!unused.is_empty()).then(|| format!("not used, because only a local frame has it: {}", unused.join(", ")))
    }

    /// The same for a drive. What only a flight or a trip has stays, because a drive refuses that in every frame.
    pub(super) fn ask_for_a_drive(&mut self, asked: Option<FrameKind>) -> Option<String> {
        let mut own = Self {
            pose: None,
            pose_outage: None,
            height_outage: None,
            ..*self
        };
        let left_out = own.ask(asked);
        (self.frame, self.start) = (own.frame, own.start);
        left_out
    }

    /// The settings in here that only mean something in a local frame, as a message has them.
    fn only_local(&self) -> Vec<&'static str> {
        let settings = [
            ("`[navigation.start]`", self.start.is_some()),
            ("`[navigation.pose]`", self.pose.is_some()),
            ("`pose_outage` in `[navigation]`", self.pose_outage.is_some()),
            ("`height_outage` in `[navigation]`", self.height_outage.is_some()),
        ];
        stated(&settings)
    }

    /// Refuses a setting that is only for a local frame, for a vehicle on the Earth.
    pub(crate) fn check_on_the_earth(&self) -> Result<(), String> {
        let unused = self.only_local();
        if unused.is_empty() {
            return Ok(());
        }
        Err(format!(
            "only a local frame has {}, and this navigates on the Earth. Write `frame = \"local\"` in `[navigation]` or use \
             `--planar`, or remove it",
            unused.join(", ")
        ))
    }

    /// The local frame of a flight or a trip, if it is in one, and what to say about the settings that then mean nothing. The others are
    /// `on_the_earth`, each with whether the file has it.
    pub(super) fn frame_of_a_mission(
        mut self,
        asked: Option<FrameKind>,
        on_the_earth: &[(&'static str, bool)],
    ) -> Result<(Option<LocalFrameConfig>, Option<String>), String> {
        if self.origin.is_some() {
            return Err(
                "`[navigation.origin]` is only for a drive. Here, the place on the Earth is `[source.start]`".into(),
            );
        }
        let left_out = self.ask(asked);
        if !self.is_local(FrameKind::Geodetic) {
            self.check_on_the_earth()?;
            return Ok((None, left_out));
        }
        Ok((Some(self.local_frame()), not_on_the_earth(on_the_earth)))
    }

    fn local_frame(&self) -> LocalFrameConfig {
        LocalFrameConfig {
            start: self.start.map_or_default(LocalStartConfig::from),
            is_assigned: self.start.is_some_and(|start| start.assigned),
            pose: self.pose.map(PoseSensorConfig::from),
            pose_outage: self.pose_outage,
            height_outage: self.height_outage,
        }
    }
}

impl From<NavigationStartConfig> for LocalStartConfig {
    fn from(start: NavigationStartConfig) -> Self {
        Self {
            north_m: start.north_m,
            east_m: start.east_m,
            ground_m: start.ground_m,
            heading_deg: start.heading_deg,
        }
    }
}

/// What to say about the `settings` of a place on the Earth that a file has for a vehicle in a local frame.
pub(super) fn not_on_the_earth(settings: &[(&'static str, bool)]) -> Option<String> {
    let unused = stated(settings);
    (!unused.is_empty()).then(|| {
        format!(
            "not used, because this navigates in a local frame, which is nowhere on the Earth: {}",
            unused.join(", ")
        )
    })
}

fn stated(settings: &[(&'static str, bool)]) -> Vec<&'static str> {
    let stated = settings.iter().filter(|(_, is_stated)| *is_stated);
    stated.map(|(name, _)| *name).collect()
}
