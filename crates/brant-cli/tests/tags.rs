//! Vehicle AprilTag localization on pictures of a simulated camera.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, Output};

use brant::devices::{PrintedTag, TagCamera, TagCameraConfig};
use strapdown::uom::si::angle::degree;
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length::meter;
use strapdown::{RollPitchHeading, Rot, Vec3};
use strapdown_physics::Seed;

const LENS: TagCameraConfig = TagCameraConfig {
    size: [640, 480],
    focal_length: [560.0, 562.0],
    middle: [322.0, 236.0],
    distortion: [-0.28, 0.08, 0.001, -0.0005, 0.0],
    blur: 0.7,
    noise: 3.0,
};

const CALIBRATION: &str = "\
image_width: 640
image_height: 480
camera_matrix:
  data: [560.0, 0.0, 322.0, 0.0, 562.0, 236.0, 0.0, 0.0, 1.0]
distortion_model: plumb_bob
distortion_coefficients:
  data: [-0.28, 0.08, 0.001, -0.0005, 0.0]
";

/// Two tags on a wall in the north, and the camera 10 cm ahead of the middle of the vehicle.
const CONFIG: &str = r#"
calibration = "camera.yaml"
[mounting]
forward_m = 0.1
[[tags]]
number = 3
size_m = 0.2
north_m = 5.0
east_m = 1.0
height_m = 1.5
on = "wall"
direction_deg = 180.0
[[tags]]
number = 4
size_m = 0.2
north_m = 5.0
east_m = 1.8
height_m = 1.5
on = "wall"
direction_deg = 180.0
"#;

fn printed(number: u16, east: f64) -> PrintedTag {
    PrintedTag {
        number,
        size: Length::new::<meter>(0.2),
        middle: Vec3::north_east_down::<meter>(5.0, east, -1.5),
        right: [0.0, 1.0, 0.0],
        down: [0.0, 0.0, 1.0],
    }
}

/// An empty folder with the calibration and the config.
fn folder(name: &str) -> PathBuf {
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join("tags").join(name);
    fs::remove_dir_all(&folder).ok();
    fs::create_dir_all(&folder).unwrap();
    fs::write(folder.join("camera.yaml"), CALIBRATION).unwrap();
    folder
}

/// A picture from 2.8 m north, 0.4 m east and 1.3 m up, with this heading in degrees.
fn take(path: &Path, heading: f64) {
    let attitude = Rot::from_roll_pitch_heading(RollPitchHeading {
        heading: Angle::new::<degree>(heading),
        ..RollPitchHeading::default()
    });
    let lens =
        Vec3::north_east_down::<meter>(2.8, 0.4, -1.3) + attitude * Vec3::forward_right_down::<meter>(0.1, 0.0, 0.0);
    let mut camera = TagCamera::new(LENS, Seed::single(1));
    let pixels = camera.take(lens, attitude, &[printed(3, 1.0), printed(4, 1.8)]);
    image::save_buffer(path, &pixels, 640, 480, image::ExtendedColorType::L8).unwrap();
}

fn brant(folder: &Path, config: &str, pictures: &[&str]) -> Output {
    let flight = brant_cli::setup::FileKind::Flight.template();
    let tags = config
        .replace("[mounting]", "[sensors.tags.mounting]")
        .replace("[[tags]]", "[[sensors.tags.tags]]");
    let config = format!("{flight}\n[sensors.tags]\npictures = {pictures:?}\n{tags}");
    fs::write(folder.join("flight.toml"), config).unwrap();
    Command::new(env!("CARGO_BIN_EXE_brant"))
        .current_dir(folder)
        .args(["fly", "flight.toml", "-o", "out"])
        .output()
        .unwrap()
}

#[test]
fn it_says_where_pictures_were_taken() {
    let folder = folder("pictures");
    take(&folder.join("seen.png"), 25.0);
    take(&folder.join("seen.jpg"), 25.0);
    take(&folder.join("away.png"), 200.0);
    let done = brant(&folder, CONFIG, &["seen.png", "seen.jpg", "away.png"]);
    assert!(done.status.success(), "{}", String::from_utf8_lossy(&done.stderr));
    let printed = fs::read_to_string(folder.join("out/tags.txt")).unwrap();
    let lines: Vec<_> = printed.lines().collect();
    for (line, name) in lines[1..3].iter().zip(["seen.png", "seen.jpg"]) {
        let words: Vec<_> = line.split_whitespace().collect();
        assert_eq!(words[5..], ["2", name], "{printed}");
        let numbers: Vec<f64> = words[..5].iter().map(|word| word.parse().unwrap()).collect();
        for (number, expected) in numbers.iter().zip([2.8, 0.4, 1.3]) {
            assert!((number - expected).abs() < 0.03, "{printed}");
        }
        assert!((numbers[3] - 25.0).abs() < 1.5, "{printed}");
    }
    assert_eq!(lines[3], "away.png: no tag of the map is seen");
}

#[test]
fn it_says_what_is_wrong() {
    let folder = folder("wrong");
    let error = |config: &str, picture: &str| {
        let done = brant(&folder, config, &[picture]);
        assert_eq!(done.status.code(), Some(1));
        assert_eq!(done.stdout, b"");
        String::from_utf8(done.stderr).unwrap()
    };
    fs::write(folder.join("words.png"), "no picture").unwrap();
    assert!(error(CONFIG, "words.png").starts_with("error: words.png: "));
    image::save_buffer(folder.join("small.png"), &[0; 12], 4, 3, image::ExtendedColorType::L8).unwrap();
    assert_eq!(
        error(CONFIG, "small.png"),
        "error: small.png: it has 4 times 3 pixels, and the calibration is for 640 times 480\n"
    );
    assert_eq!(
        error(&CONFIG.replace("number = 4", "number = 3"), "small.png"),
        "error: two tags have the number 3, so nobody can tell them apart\n"
    );
    fs::remove_file(folder.join("camera.yaml")).unwrap();
    assert!(error(CONFIG, "small.png").starts_with("error: camera.yaml: "));
}

#[test]
fn a_tag_report_cannot_replace_the_replayed_recording() {
    let folder = folder("recording-collision");
    take(&folder.join("seen.png"), 25.0);
    let done = brant(&folder, CONFIG, &["seen.png"]);
    assert!(done.status.success());
    let input = folder.join("out/tags.txt");
    fs::copy(folder.join("out/flight.mcap"), &input).unwrap();
    let original = fs::read(&input).unwrap();
    let done = Command::new(env!("CARGO_BIN_EXE_brant"))
        .current_dir(&folder)
        .args(["fly", "flight.toml", "--replay", "out/tags.txt", "-o", "out"])
        .output()
        .unwrap();
    assert!(!done.status.success());
    assert!(String::from_utf8_lossy(&done.stderr).contains("separate path"));
    assert_eq!(fs::read(input).unwrap(), original);
}
