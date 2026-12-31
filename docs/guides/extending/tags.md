# A camera and AprilTags

An [AprilTag](https://april.eecs.umich.edu/software/apriltag) is a black square with a pattern that stands for a number. Print some, hang
them up, measure where they are, and a cheap camera finds the vehicle by them: indoors, without GNSS, and without the cameras on the walls
that [motion capture](drivers.md#motion-capture) needs.

!!! warning "Only simulated pictures so far"
    A simulated camera takes them, with a lens that bends lines, blur and noise. It shares no code with what reads them. But a real
    camera also smears a picture when it moves, and sees shadows, glare and creased paper.

## Before you start

Print tags from the `tag36h11` family and prepare a camera calibration tool (ROS `camera_calibration` or OpenCV).
Install [`brant`](../../learn/getting-started.md#install) to inspect pictures. To run the simulated flight example, use
a source checkout of Brant with Rust installed.

## Steps

### Hang them up

1. **Print tags of the family tag36h11.** Others aren't read. Keep the white margin: the black square has to be in front of something
   bright. [The makers of AprilTag](https://github.com/AprilRobotics/apriltag-imgs) have the pictures of all 587.
2. **Make them large enough.** From the furthest place, a tag has to be 16 pixels wide in the picture. That is about
   `size · focal length / distance`: a tag of 20 cm, seen with a focal length of 560 pixels, is read from up to 7 m. For a good
   position, halve that.
3. **Hang them so that the camera sees two at a time.** One alone [may not be enough](#when-one-tag-looks-the-same-from-two-places).
4. **Measure where the middle of each one is,** to a centimetre, and which way its wall faces.

### Calibrate the camera

Every lens is a little different. The usual tools find its numbers from pictures of a chessboard, such as
[`camera_calibration`](https://github.com/ros-perception/image_pipeline) of ROS or the calibration sample of
[OpenCV](https://docs.opencv.org/4.x/d4/d94/tutorial_camera_calibration.html). `Camera::from_calibration` reads the YAML file of either.
Calibrate at the size of picture that you will use. [The driver for USB cameras](drivers.md#a-usb-camera) gives the pictures, and fixes the exposure.

### Locate pictures from a vehicle config

Add `[sensors.tags]` to a flight, drive or sail config. Choose an origin for the tag map and measure each tag from it.
Enter the tag's black edge length and the direction its face points, clockwise from map north. For a tag on the
floor or ceiling, use the direction its top edge points.

```toml
[sensors.tags]
calibration = "camera.yaml"
pictures = ["pictures/first.png", "pictures/second.jpg"]

[sensors.tags.mounting]
forward_m = 0.1

[[sensors.tags.tags]]
number = 0
size_m = 0.2
north_m = 5.0
east_m = 0.0
height_m = 1.5
on = "wall"
direction_deg = 180.0
```

Run the matching vehicle command with that config. The command writes `tags.txt` in the output folder when
`pictures` contains at least one path and the vehicle command succeeds. Use PNG or JPEG images at the calibration
resolution from the camera with its original lens distortion. With `[sensors]` in the config, include the other
sensor sections the vehicle needs for its run.

### Fly by them

A simulated x500 flies round a square of 4 m in a hall, with neither GNSS nor a magnetometer. Three tags of 50 cm hang on each wall, up to
2 cm beside where the map says. The camera has 480 times 360 pixels and takes five pictures a second, and it takes 80 ms until the position
is known.

```bash
cargo run --release -p brant-examples --example tags
```

```text
122 pictures, 1 of them didn't say where the vehicle was
how far off the position was, in centimetres:   mean  worst
  by each picture alone                          1.8    5.4
  of the autopilot                               2.4    9.3
it landed 0 cm from the start
```

![How far off the position was over the time. Single pictures are up to 5 cm off, and the autopilot up to 9 cm, in a turn.](../../figures/tags.svg)

This puts the camera and the tags together:

```rust
--8<-- "crates/brant-examples/examples/tags.rs:tag"

--8<-- "crates/brant-examples/examples/tags.rs:locator"
```

If the vehicle [navigates in a local frame](../../concepts/frames-and-units.md), use `Locator::local`. It needs no place on the Earth, and
its positions count from the origin of the map. [Fly in a room](outside.md#fly-in-a-room) has an example.

And this makes events for the autopilot of a picture:

```rust
--8<-- "crates/brant-examples/examples/tags.rs:locate"
```

The autopilot believes no position to be better than 0.5 m unless you say so:

```rust
--8<-- "crates/brant-examples/examples/tags.rs:limits"
```

[Sources of positions](outside.md#without-a-magnetometer) says how it starts from them. The headings are only for that: in flight, the
gyroscopes hold the heading. A `LocalNavigator` uses them in flight, too. **Don't send more than a few pictures a second,** as the errors of a wrongly measured tag stay the same from one
to the next, and the estimator takes them for noise.

## Check the result

- Carry the vehicle around and compare the reported poses in `tags.txt` against a tape measure.
- The report gives one pose or a reason per picture:

  ```text
   north (m)   east (m)     up (m)  heading (°)  +- (m)  tags  picture
        2.80       0.40       1.30           25    0.03     2  seen.png
  away.png: no tag of the map is seen
  ```

- In the simulated `tags` example, 121 of 122 pictures locate the vehicle (mean 1.8 cm and worst 5.4 cm per picture; mean 2.4 cm and worst 9.3 cm for the autopilot) and the vehicle lands 0 cm from its start.

## Limits

Only simulated pictures have been tested so far; real cameras also experience motion blur, shadows, glare and creased paper.
Vehicle commands process saved pictures in batches. The [Rust flight example](#fly-by-them) uses observations as
estimator inputs.

One tag of 20 cm, seen from the side with a focal length of 560 pixels, and the lens and the place of the tag known exactly. The worst of 20
pictures:

| From | To the side | Off by at most |
|---|---|---|
| 1.5 m | 30° | 1 cm |
| 2 m | 45° | 1.5 cm |
| 3 m | 30° | 6 cm |
| 4 m | 40° | 10 cm |

`Location::position` has the uncertainty of each picture. It grows with about the square of the distance, and it is much larger for a tag
that is seen from straight ahead. It comes from three numbers in `LocatorConfig`: how exact the corners are in the picture, the places of the
tags, and the way that they and the camera are turned.

### When one tag looks the same from two places

A small square that is turned a little to the left looks just like one that is turned to the right. Seen from straight ahead or from far
away, a single tag then fits two places, which can be more than a metre apart. **`locate` never picks one of them.** It gives
`NoLocation::TwoPoses` with both. If the two are so close that the uncertainty can cover both, it does that instead.

What helps is a second tag, a larger one, a look more from the side, or a camera with more pixels.

### When the map is wrong

If the corners are much further off than they should be, it gives `NoLocation::DoesNotFit`: somebody has moved a tag, or the calibration is
for another camera. With only one tag in the picture, a wrong place of that tag can't be noticed.

## Next

- [Sources of positions](outside.md#without-a-magnetometer): start and fly without GNSS or a magnetometer.
- [Drivers](drivers.md#motion-capture): compare with OptiTrack motion capture.
