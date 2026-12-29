# brant-tags

Finds AprilTags in the pictures of a camera. If you say where the tags hang, it also finds the position and the heading of the vehicle
that carries the camera, and how uncertain they are.

This crate is part of [Brant](../../README.md), and works without the autopilot. It allocates, and is for a computer such as a Raspberry
Pi and not for a microcontroller. It has no C code in it.

```rust
use brant_tags::strapdown::uom::si::angle::degree;
use brant_tags::strapdown::uom::si::f64::{Angle, Length};
use brant_tags::strapdown::uom::si::length::meter;
use brant_tags::strapdown::{Geodetic, RollPitchHeading, SourceId, Vec3};
use brant_tags::{
    Camera, DetectorConfig, Location, Locator, LocatorConfig, Mounting, NoLocation, Picture, Tag, TagError, find_tags,
};

/// One tag of 20 cm that you see when you look north, 5 m from the origin. The camera is 10 cm ahead of the IMU.
fn locator(calibration: &str, origin: Geodetic) -> Result<Locator, TagError> {
    let camera = Camera::from_calibration(calibration)?;
    let mounting = Mounting {
        place: Vec3::forward_right_down::<meter>(0.1, 0.0, 0.0),
        turn: RollPitchHeading::default(),
    };
    let place = Vec3::north_east_down::<meter>(5.0, 0.0, -1.5);
    let south = Angle::new::<degree>(180.0);
    let tag = Tag::on_wall(7, Length::new::<meter>(0.2), place, south)?;
    Locator::new(camera, mounting, origin, [tag], LocatorConfig::new(SourceId(1)))
}

/// For each picture: 640 times 480 pixels, a byte for each.
fn locate(locator: &Locator, pixels: &[u8]) -> Result<Result<Location, NoLocation>, TagError> {
    let picture = Picture::new(pixels, 640, 480)?;
    Ok(locator.locate(&find_tags(&picture, &DetectorConfig::default())))
}
```

For a robot or a drone whose estimator works in a room, and not on the Earth, `Locator::local` leaves `origin` out. The places then are
north, east and down of the origin of the map.

[The guide](../../docs/guides/extending/tags.md) shows a flight by such tags, and says how to hang them. `brant tags` does the same with
picture files.

## What it doesn't do

- **Open a camera.** The pictures come from you.
- **Read other families** than tag36h11.
- **Know the lens of a fisheye.** Only the usual five numbers of `plumb_bob`.
- **Calibrate the camera.** It reads what the tools of ROS and OpenCV write.

No real picture has been tried yet, only those of a simulated camera that shares no code with this crate.

## License

MIT or Apache-2.0, at your option. The patterns of the tags are from the AprilTag library of the University of Michigan, whose license is in
[`LICENSE-APRILTAG`](LICENSE-APRILTAG).
