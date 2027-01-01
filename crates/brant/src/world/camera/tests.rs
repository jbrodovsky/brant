use std::path::Path;

use image::{ImageBuffer, Luma, Rgb, RgbImage};
use strapdown::nalgebra::{UnitQuaternion, Vector2, Vector3};
use strapdown::uom::si::angle::degree;
use strapdown::uom::si::f64::Angle;
use strapdown_physics::Seed;

use super::shape::{Ray, Scenery};
use super::{Camera, CameraConfig, camera_to_body};
use crate::world::Surroundings;

fn degrees(number: f64) -> Angle {
    Angle::new::<degree>(number)
}

/// A camera that sees 45 degrees to each side, so that its focal length is half of its width.
fn camera(surroundings: Surroundings, noise: f64) -> Camera {
    let config = CameraConfig {
        width: 101,
        height: 81,
        field_of_view: degrees(90.0),
        noise,
    };
    Camera::new(surroundings, config, Seed::single(1)).unwrap()
}

/// How a camera is turned on a level vehicle with this heading.
fn turned(tilt: f64, heading: f64) -> UnitQuaternion<f64> {
    let body = UnitQuaternion::from_euler_angles(0.0, 0.0, heading.to_radians());
    body * camera_to_body(degrees(tilt))
}

/// Ground of 200 m that rises by a fifth of the way to the north. It is black but for a white square of 4 m, 20 m north and 10 m
/// east.
fn slope(folder: &Path) -> Surroundings {
    let heights = ImageBuffer::from_fn(20, 20, |_, south: u32| {
        Luma([u16::try_from(south.abs_diff(20)).unwrap().saturating_mul(200)])
    });
    heights.save(folder.join("heights.png")).unwrap();
    let mut picture = RgbImage::new(100, 100);
    for (south, east) in [(39, 54), (39, 55), (40, 54), (40, 55)] {
        picture.put_pixel(east, south, Rgb([255; 3]));
    }
    picture.save(folder.join("picture.png")).unwrap();
    let text = "[terrain]\nheights = \"heights.png\"\npicture = \"picture.png\"\nsouth_west_m = [-100, -100]\n\
                size_m = [200, 200]\nheight_step_m = 0.01\n";
    std::fs::write(folder.join("place.toml"), text).unwrap();
    Surroundings::load(folder.join("place.toml")).unwrap()
}

/// The brightest pixel, to the right and down.
fn brightest(picture: &RgbImage) -> (u32, u32) {
    let brightness = |pixel: &Rgb<u8>| pixel.0.iter().map(|part| u32::from(*part)).sum::<u32>();
    let brightest = picture.enumerate_pixels().max_by_key(|(_, _, pixel)| brightness(pixel));
    brightest.map(|(right, down, _)| (right, down)).unwrap()
}

#[test]
fn a_place_on_the_ground_is_at_the_pixel_that_the_intrinsics_say() {
    let folder = tempfile::tempdir().unwrap();
    let mut camera = camera(slope(folder.path()), 0.0);
    let intrinsics = camera.config().intrinsics();
    // The middle of the square, whose ground is 4 m higher than that at the origin.
    let square = Vector3::new(20.0, 10.0, 4.0);
    for (eye, tilt, heading) in [
        ([5.0, 0.0, 60.0], 90.0, 0.0),
        ([5.0, 0.0, 60.0], 90.0, 90.0),
        ([-30.0, 0.0, 30.0], 40.0, 10.0),
    ] {
        let (eye, turn) = (Vector3::from(eye), turned(tilt, heading));
        let picture = camera.take(eye, &turn);
        let away = square - eye;
        let seen = turn.inverse() * Vector3::new(away.x, away.y, -away.z);
        let expected = seen.xy() * (intrinsics.focal_px / seen.z) + Vector2::from(intrinsics.middle_px);
        let (right, down) = brightest(&picture);
        let found = Vector2::new(f64::from(right), f64::from(down));
        assert!((found - expected).norm() < 2.0, "{found} and {expected}");
    }
}

#[test]
fn the_top_of_a_picture_from_above_is_where_the_nose_points() {
    let folder = tempfile::tempdir().unwrap();
    let mut camera = camera(slope(folder.path()), 0.0);
    // The square is ahead and to the right of a vehicle that points north, and to the left of one that points east.
    let above = Vector3::new(0.0, 0.0, 60.0);
    let (right, down) = brightest(&camera.take(above, &turned(90.0, 0.0)));
    assert!(right > 50 && down < 40, "{right}, {down}");
    let (right, down) = brightest(&camera.take(above, &turned(90.0, 90.0)));
    assert!(right < 50 && down < 40, "{right}, {down}");
}

#[test]
fn a_ray_meets_what_is_nearest() {
    let folder = tempfile::tempdir().unwrap();
    let mut surroundings = slope(folder.path());
    let more = "[[block]]\ncorners_m = [[10, -5], [20, -5], [20, 5], [10, 5]]\ntop_m = 30\n\
                [[pillar]]\nnorth_m = 0\neast_m = 20\nradius_m = 2\ntop_m = 50\n";
    let solids = Surroundings::from_toml(more).unwrap();
    (surroundings.block, surroundings.pillar) = (solids.block, solids.pillar);
    let scenery = Scenery::new(surroundings);
    let distance = |origin: [f64; 3], direction: [f64; 3]| {
        let ray = Ray::new(Vector3::from(origin), Vector3::from(direction).normalize());
        scenery.first_hit(&ray).map(|hit| hit.distance)
    };
    for (origin, direction, expected) in [
        // Down to the ground, to the roof, against the block, against the pillar, and against the slope.
        ([50.0, 50.0, 40.0], [0.0, 0.0, -1.0], Some(30.0)),
        ([15.0, 0.0, 40.0], [0.0, 0.0, -1.0], Some(10.0)),
        ([0.0, 0.0, 10.0], [1.0, 0.0, 0.0], Some(10.0)),
        ([0.0, 0.0, 10.0], [0.0, 1.0, 0.0], Some(18.0)),
        ([0.0, 50.0, 10.0], [1.0, 0.0, 0.0], Some(50.0)),
        ([0.0, 0.0, 60.0], [1.0, 0.0, 0.5], None),
    ] {
        let found = distance(origin, direction);
        let is_right = match (found, expected) {
            (Some(found), Some(expected)) => f64::abs(found - expected) < 0.01,
            (None, None) => true,
            _ => false,
        };
        assert!(is_right, "{origin:?} towards {direction:?}: {found:?}");
    }
}

#[test]
fn the_same_seed_gives_the_same_pictures_with_the_noise_that_was_asked_for() {
    let pictures = |noise| {
        let mut camera = camera(Surroundings::default(), noise);
        let eye = Vector3::new(0.0, 0.0, 20.0);
        [(); 2].map(|()| camera.take(eye, &turned(90.0, 0.0)))
    };
    let (clean, noisy) = (pictures(0.0), pictures(4.0));
    assert_eq!(noisy, pictures(4.0));
    assert_eq!(clean[0], clean[1]);
    assert_ne!(noisy[0], noisy[1]);
    let squares = noisy[0].iter().zip(clean[0].iter()).map(|(noisy, clean)| {
        let error = f64::from(*noisy) - f64::from(*clean);
        error * error
    });
    let deviation = (squares.sum::<f64>() / noisy[0].len() as f64).sqrt();
    assert!((3.8..4.2).contains(&deviation), "{deviation}");
}

#[test]
fn level_ground_has_a_pattern_and_the_sky_has_none() {
    let mut camera = camera(Surroundings::default(), 0.0);
    let picture = camera.take(Vector3::new(0.0, 0.0, 20.0), &turned(0.0, 0.0));
    let row = |down: u32| {
        (0..101)
            .map(|right| picture.get_pixel(right, down).0[1])
            .collect::<Vec<_>>()
    };
    let spread = |row: &[u8]| row.iter().max().unwrap().abs_diff(*row.iter().min().unwrap());
    assert!(spread(&row(70)) > 30);
    // The sides of the picture look a little nearer to the horizon.
    assert!(spread(&row(5)) < 15);
}

#[test]
fn a_camera_that_cannot_be_is_refused() {
    let config = CameraConfig {
        width: 64,
        height: 48,
        field_of_view: degrees(90.0),
        noise: 0.0,
    };
    for broken in [
        CameraConfig { width: 0, ..config },
        CameraConfig { noise: -1.0, ..config },
        CameraConfig {
            field_of_view: degrees(180.0),
            ..config
        },
        CameraConfig {
            field_of_view: degrees(0.0),
            ..config
        },
    ] {
        assert!(Camera::new(Surroundings::default(), broken, Seed::single(1)).is_err());
    }
}
