//! Where the rooms are, if they are on the Earth, and where in them the robot starts.

use brant_flight::strapdown::Aligner;
use brant_flight::{LocalAlignment, LocalAlignmentConfig, LocalPose};
use brant_world::{FloorPlan, LidarRobot, Surroundings};
use strapdown::uom::si::angle::degree;
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length::meter;
use strapdown::{
    ExcessNoise, Geodetic, ImuId, LatitudeLongitude, Micros, NavError, NavSolution, NotAligned, PlanarPose,
    PositionOrigin, SensorEvent, StartState, TangentPlane,
};

use super::DriveError;
use crate::config::{DriveFile, FrameKind, NavigationConfig, NavigationStartConfig, OriginConfig};

/// The heights at which there are floors, in metres above the ellipsoid.
const HEIGHTS: [f64; 2] = [-900.0, 9_000.0];

/// The place on the Earth of the origin of the floor plan. `None` if the robot navigates in a local frame.
pub(super) fn origin(file: &DriveFile) -> Result<Option<Geodetic>, DriveError> {
    let navigation = &file.navigation;
    if navigation.is_local(FrameKind::Local) {
        return Ok(None);
    }
    navigation
        .check_on_the_earth()
        .map_err(|problem| refuse("[navigation]", problem))?;
    let origin = navigation.origin.ok_or_else(|| {
        refuse(
            "[navigation.origin]",
            "it is missing. To drive on the Earth, the config file has to say where the origin of the floor plan is, with \
             `latitude_deg`, `longitude_deg` and `height_m`. In a local frame, which is the default and `--planar`, the robot \
             needs no such place",
        )
    })?;
    place(&origin).map(Some)
}

fn place(origin: &OriginConfig) -> Result<Geodetic, DriveError> {
    let refuse = |problem| refuse("[navigation.origin]", problem);
    let within = |key, number, range| within(key, number, range).map_err(refuse);
    let place = LatitudeLongitude {
        latitude: Angle::new::<degree>(within("latitude_deg", origin.latitude_deg, [-90.0, 90.0])?),
        longitude: Angle::new::<degree>(within("longitude_deg", origin.longitude_deg, [-180.0, 180.0])?),
    };
    let height = Length::new::<meter>(within("height_m", origin.height_m, HEIGHTS)?);
    Geodetic::new(place, height).map_err(|error| refuse(error.to_string()))
}

/// The `number` of this `key`, if it is in the range.
fn within(key: &str, number: f64, [least, most]: [f64; 2]) -> Result<f64, String> {
    if (least..=most).contains(&number) {
        Ok(number)
    } else {
        Err(format!("{key}: it must be from {least} to {most}"))
    }
}

/// Refuses a pose that is too far from the origin, or that turns more than once around. Its problem names the key of the config.
pub(super) fn check_pose(pose: &PlanarPose) -> Result<(), String> {
    let (furthest, largest) = (
        NavigationStartConfig::FURTHEST_M,
        NavigationStartConfig::LARGEST_HEADING_DEG,
    );
    // In degrees, 360 may come back from radians with an error in its last digit.
    let turned = (pose.heading.get::<degree>() * 1e9).round() / 1e9;
    within("north_m", pose.north.get::<meter>(), [-furthest, furthest])?;
    within("east_m", pose.east.get::<meter>(), [-furthest, furthest])?;
    NavigationStartConfig::check_distance([pose.north.get::<meter>(), pose.east.get::<meter>(), 0.0])?;
    within("heading_deg", turned, [-largest, largest]).map(drop)
}

/// Refuses what a robot has no use for in any frame.
pub(super) fn check(navigation: &NavigationConfig) -> Result<(), DriveError> {
    let has_no_use = [
        ("[navigation.pose]", "", navigation.pose.is_some()),
        ("[navigation]", "pose_outage: ", navigation.pose_outage.is_some()),
        ("[navigation]", "height_outage: ", navigation.height_outage.is_some()),
    ];
    let Some((section, key, _)) = has_no_use.iter().find(|(_, _, is_there)| *is_there) else {
        return Ok(());
    };
    let problem = format!("{key}a drive has no use for it, because the robot finds itself by its lidar. Remove it");
    Err(refuse(section, problem))
}

/// The floor `plan` with the robot where `[navigation.start]` of `file` says. Nothing of the `surroundings` may stand there.
pub(super) fn with_start(
    plan: FloorPlan,
    surroundings: &Surroundings,
    file: &DriveFile,
) -> Result<FloorPlan, DriveError> {
    let is_free = |plan: &FloorPlan| {
        let scene = LidarRobot::scene_among(plan.clone(), surroundings);
        scene
            .is_touched_by(LidarRobot::radius(), &plan.start())
            .map(|touches| !touches)
    };
    let Some(start) = &file.navigation.start else {
        if is_free(&plan)? {
            return Ok(plan);
        }
        let problem = "surroundings: the robot would touch something at the start of the floor plan. Move that, or give the robot \
                       another start in `[navigation.start]`";
        return Err(refuse("[source]", problem));
    };
    let section = "[navigation.start]";
    if file.map.is_some() {
        let problem = "with `[map]`, the pose in there is what the robot is told of its start, and it truly stands at the start of the \
                       floor plan. So remove one of the two sections";
        return Err(refuse(section, problem));
    }
    let start = pose(start).map_err(|problem| refuse(section, problem))?;
    let plan = plan.with_start(start)?;
    if !is_free(&plan)? {
        return Err(refuse(section, "the robot would touch a wall or something else there"));
    }
    Ok(plan)
}

fn pose(start: &NavigationStartConfig) -> Result<PlanarPose, String> {
    if !start.assigned {
        return Err("assigned: a robot is always told its start. Remove this".to_owned());
    }
    if start.ground_m != 0.0 {
        return Err("ground_m: a drive has its floor at 0. Remove this".to_owned());
    }
    let pose = PlanarPose {
        north: Length::new::<meter>(start.north_m),
        east: Length::new::<meter>(start.east_m),
        heading: Angle::new::<degree>(start.heading_deg),
    };
    check_pose(&pose).map(|()| pose)
}

fn refuse(section: &str, problem: impl Into<String>) -> DriveError {
    DriveError::Navigation {
        section: section.to_owned(),
        problem: problem.into(),
    }
}

/// The start that a robot is told of, on a floor that may be on the Earth.
///
/// A [`LocalAlignment`] knows the pose in the frame of the floor plan. This moves its start to the `plane` of the floor, and what the
/// navigation ends with back from there.
pub(super) struct FloorAlignment {
    plane: TangentPlane,
    on_the_plan: LocalAlignment,
}

impl FloorAlignment {
    pub(super) fn new(plane: TangentPlane, pose: LocalPose) -> Result<Self, NavError> {
        Ok(Self {
            plane,
            on_the_plan: LocalAlignment::new(LocalAlignmentConfig::planar(pose))?,
        })
    }
}

impl Aligner for FloorAlignment {
    type Start = StartState;

    fn handle(&mut self, event: &SensorEvent) -> Result<(), NavError> {
        self.on_the_plan.handle(event)
    }

    fn start(&self, now: Micros) -> Result<StartState, NotAligned> {
        let start = self.on_the_plan.start(now)?;
        if self.plane.is_local() {
            return Ok(start);
        }
        let plan = TangentPlane::local();
        Ok(StartState {
            position: self.plane.to_ecef(&plan.to_local(&start.position)),
            velocity: self.plane.axes() * (plan.axes().inverse() * start.velocity),
            attitude: self.plane.axes() * (plan.axes().inverse() * start.attitude),
            ..start
        })
    }

    fn start_over(&mut self) {
        self.on_the_plan.start_over();
    }

    fn start_over_after(&mut self, end: &NavSolution) {
        if self.plane.is_local() {
            return self.on_the_plan.start_over_after(end);
        }
        let plan = TangentPlane::local();
        self.on_the_plan.start_over_after(&NavSolution {
            position: plan.to_ecef(&self.plane.to_local(&end.position)),
            velocity: plan.axes() * (self.plane.axes().inverse() * end.velocity),
            attitude: plan.axes() * (self.plane.axes().inverse() * end.attitude),
            ..*end
        });
    }

    fn take_positions_from(&mut self, origin: PositionOrigin) {
        self.on_the_plan.take_positions_from(origin);
    }

    fn position_from(&self) -> PositionOrigin {
        self.on_the_plan.position_from()
    }

    fn excess_noise(&self) -> Option<(ImuId, ExcessNoise)> {
        self.on_the_plan.excess_noise()
    }
}
