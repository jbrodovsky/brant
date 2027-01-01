//! A camera, a vehicle and tags on the walls.

use brant::devices::{PrintedTag, TagCamera, TagCameraConfig};
use brant::tags::{
    Camera, DetectorConfig, Location, Locator, LocatorConfig, Mounting, NoLocation, Picture, SeenTag, Tag, find_tags,
};
use strapdown::nalgebra::{Vector2, Vector3};
use strapdown::uom::si::angle::{degree, radian};
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length::meter;
use strapdown::{Body, Geodetic, LatitudeLongitude, Ltp, Position, RollPitchHeading, Rot, SourceId, Vec3};
use strapdown_physics::Seed;

pub(crate) const LENS: TagCameraConfig = TagCameraConfig {
    size: [640, 480],
    focal_length: [560.0, 562.0],
    middle: [322.0, 236.0],
    distortion: [-0.28, 0.08, 0.001, -0.0005, 0.0],
    blur: 0.7,
    noise: 3.0,
};

/// The middle of its picture. A small picture is taken faster.
pub(crate) const SMALL: TagCameraConfig = TagCameraConfig {
    size: [160, 160],
    middle: [79.0, 81.0],
    ..LENS
};

pub(crate) fn degrees(angle: f64) -> Angle {
    Angle::new::<degree>(angle)
}

pub(crate) fn metres(length: f64) -> Length {
    Length::new::<meter>(length)
}

pub(crate) fn origin() -> Geodetic {
    Geodetic::new(
        LatitudeLongitude {
            latitude: degrees(47.0),
            longitude: degrees(8.0),
        },
        metres(400.0),
    )
    .unwrap()
}

pub(crate) fn turn(roll: f64, pitch: f64, heading: f64) -> RollPitchHeading {
    RollPitchHeading {
        roll: degrees(roll),
        pitch: degrees(pitch),
        heading: degrees(heading),
    }
}

/// The camera as its calibration would describe it.
const fn camera(lens: &TagCameraConfig) -> Camera {
    Camera {
        size: lens.size,
        focal_length: lens.focal_length,
        middle: lens.middle,
        distortion: lens.distortion,
    }
}

/// The camera is 12 cm ahead of the IMU and 3 cm above it.
pub(crate) fn ahead() -> Mounting {
    Mounting {
        place: Vec3::forward_right_down::<meter>(0.12, 0.0, -0.03),
        turn: turn(0.0, 0.0, 0.0),
    }
}

/// A tag on a wall that faces south, so that you look north to read it. Its place is north, east and down.
pub(crate) fn on_the_wall(number: u16, size: f64, [north, east, down]: [f64; 3]) -> (PrintedTag, Tag) {
    let middle = Vec3::north_east_down::<meter>(north, east, down);
    let printed = PrintedTag {
        number,
        size: metres(size),
        middle,
        right: [0.0, 1.0, 0.0],
        down: [0.0, 0.0, 1.0],
    };
    let known = Tag::on_wall(number, metres(size), middle, degrees(180.0)).unwrap();
    (printed, known)
}

/// A tag on the floor. Its upper edge points so many degrees from north towards east.
pub(crate) fn on_the_floor(number: u16, size: f64, [north, east, down]: [f64; 3], top: f64) -> (PrintedTag, Tag) {
    let middle = Vec3::north_east_down::<meter>(north, east, down);
    let (sin, cos) = top.to_radians().sin_cos();
    let printed = PrintedTag {
        number,
        size: metres(size),
        middle,
        right: [-sin, cos, 0.0],
        down: [-cos, -sin, 0.0],
    };
    let known = Tag::on_floor(number, metres(size), middle, degrees(top)).unwrap();
    (printed, known)
}

/// Where the vehicle really is.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Truth {
    pub(crate) place: Vec3<Ltp, Position>,
    pub(crate) attitude: Rot<Body, Ltp>,
}

impl Truth {
    pub(crate) fn new([north, east, down]: [f64; 3], turn: RollPitchHeading) -> Self {
        Self {
            place: Vec3::north_east_down::<meter>(north, east, down),
            attitude: Rot::from_roll_pitch_heading(turn),
        }
    }

    /// The lens is so far away from the origin, and so far to the right of the line that goes south from there. It looks at the origin, but for
    /// this turn.
    pub(crate) fn looking_north(away: f64, side: Angle, turn: RollPitchHeading) -> Self {
        let attitude = Rot::from_roll_pitch_heading(RollPitchHeading {
            heading: turn.heading - side,
            ..turn
        });
        let (sin, cos) = side.get::<radian>().sin_cos();
        let lens = Vec3::north_east_down::<meter>(-away * cos, away * sin, 0.0);
        Self {
            place: lens - attitude * ahead().place,
            attitude,
        }
    }
}

/// What the places of the tags count from.
#[derive(Clone, Copy, Debug)]
pub(crate) enum Frame {
    /// [`origin`].
    OnEarth,
    /// A point that is nowhere on the Earth.
    Local,
}

pub(crate) struct Scene {
    lens: TagCameraConfig,
    mounting: Mounting,
    camera: TagCamera,
    printed: Vec<PrintedTag>,
    locator: Locator,
}

impl Scene {
    pub(crate) fn new(lens: TagCameraConfig, mounting: Mounting, tags: &[(PrintedTag, Tag)], seed: u64) -> Self {
        Self::new_in(Frame::OnEarth, lens, mounting, tags, seed)
    }

    pub(crate) fn new_in(
        frame: Frame,
        lens: TagCameraConfig,
        mounting: Mounting,
        tags: &[(PrintedTag, Tag)],
        seed: u64,
    ) -> Self {
        let known = tags.iter().map(|(_, known)| *known);
        let mut config = LocatorConfig::new(SourceId(0));
        // The tags hang exactly where the map says.
        config.tag_sigma = metres(1e-4);
        config.turn_sigma = degrees(1e-2);
        // These pictures are sharp, and the lens is known exactly.
        config.corner_sigma = 0.1;
        let locator = match frame {
            Frame::OnEarth => Locator::new(camera(&lens), mounting, origin(), known, config),
            Frame::Local => Locator::local(camera(&lens), mounting, known, config),
        };
        Self {
            lens,
            mounting,
            camera: TagCamera::new(lens, Seed::single(seed)),
            printed: tags.iter().map(|(printed, _)| *printed).collect(),
            locator: locator.unwrap(),
        }
    }

    /// Takes a picture and looks for the tags in it.
    pub(crate) fn look(&mut self, truth: Truth) -> Vec<SeenTag> {
        let lens = truth.place + truth.attitude * self.mounting.place;
        let sight: Rot<Body, Ltp> = Rot::from_roll_pitch_heading(self.mounting.turn);
        let attitude = Rot::from_raw(*truth.attitude.raw() * sight.raw());
        let pixels = self.camera.take(lens, attitude, &self.printed);
        let [width, height] = self.lens.size.map(|side| usize::try_from(side).unwrap());
        find_tags(
            &Picture::new(&pixels, width, height).unwrap(),
            &DetectorConfig::default(),
        )
    }

    /// Where the corners of a tag really are in the picture of a camera that looks ahead.
    pub(crate) fn corners(&self, truth: Truth, tag: usize) -> [Vector2<f64>; 4] {
        let lens = truth.place + truth.attitude * self.mounting.place;
        let tag = self.printed[tag];
        let half = tag.size.get::<meter>() / 2.0;
        let (right, down) = (Vector3::from(tag.right) * half, Vector3::from(tag.down) * half);
        [-right - down, right - down, right + down, down - right].map(|corner| {
            let away = tag.middle.get::<meter>() + corner - lens.get::<meter>();
            let away = truth.attitude.raw().inverse() * away;
            camera(&self.lens).see(Vector3::new(away.y, away.z, away.x)).unwrap()
        })
    }

    pub(crate) fn locate(&self, seen: &[SeenTag]) -> Result<Location, NoLocation> {
        self.locator.locate(seen)
    }
}
