//! Which tags are found, and where in the picture.

use crate::scene::{LENS, SMALL, Scene, Truth, ahead, degrees, on_the_wall, turn};
use brant::devices::{PRINTED_TAGS, TagCameraConfig};
use strapdown::nalgebra::Vector2;

#[test]
fn it_reads_every_number_and_no_others() {
    for first in (0..PRINTED_TAGS).step_by(8) {
        let tags: Vec<_> = (0..8_u16)
            .map(|place| {
                let (column, row) = (f64::from(place % 4), f64::from(place / 4));
                let number = first.saturating_add(place);
                on_the_wall(number, 0.3, [3.0, 0.6 * column - 0.9, 0.6 * row - 0.3])
            })
            .collect();
        let mut scene = Scene::new(LENS, ahead(), &tags, u64::from(first));
        let seen = scene.look(Truth::new([0.0; 3], turn(5.0, 0.0, 3.0)));
        let numbers: Vec<_> = seen.iter().map(|tag| tag.number).collect();
        assert_eq!(numbers, (first..first.saturating_add(8)).collect::<Vec<_>>());
    }
}

/// How far off the corners of all tags are in 300 pictures, along each axis: on average and at worst. From so near and from so far, all
/// of them are found.
fn corner_errors(from: f64, to: f64) -> (f64, f64) {
    let mut squares = 0.0;
    let mut worst = 0.0_f64;
    for step in 0..300_u32 {
        let along = f64::from(step);
        let side = degrees(50.0 * (along * 0.618_034).fract());
        let away = from + (to - from) * (along * 0.414_213).fract();
        let number = u16::try_from(step % 32).unwrap();
        let mut scene = Scene::new(SMALL, ahead(), &[on_the_wall(number, 0.2, [0.0; 3])], u64::from(step));
        let truth = Truth::looking_north(away, side, turn(9.0 * along, 0.0, along.cos()));
        let seen = scene.look(truth);
        let [tag] = seen[..] else {
            panic!("{} tags in picture {step}", seen.len());
        };
        assert_eq!((tag.number, tag.wrong_cells), (number, 0));
        let real = scene.corners(truth, 0);
        let error = tag
            .corners
            .iter()
            .zip(&real)
            .map(|(seen, real)| (seen - real).norm_squared())
            .sum::<f64>()
            / 8.0;
        squares += error;
        worst = worst.max(error.sqrt());
    }
    ((squares / 300.0).sqrt(), worst)
}

#[test]
fn the_corners_of_a_near_tag_are_good_to_a_twentieth_of_a_pixel() {
    let (usual, worst) = corner_errors(1.5, 3.0);
    assert!(usual < 0.05 && worst < 0.2, "{usual} {worst}");
}

/// Its cells are two to three pixels wide.
#[test]
fn the_corners_of_a_tag_far_away_are_good_to_a_tenth_of_a_pixel() {
    let (usual, worst) = corner_errors(3.0, 4.2);
    assert!(usual < 0.1 && worst < 0.3, "{usual} {worst}");
}

#[test]
fn it_sees_no_tag_where_there_is_none() {
    let noisy = TagCameraConfig { noise: 12.0, ..LENS };
    for seed in 0..12_u32 {
        let mut scene = Scene::new(noisy, ahead(), &[], u64::from(seed));
        let seen = scene.look(Truth::new([0.0; 3], turn(0.0, 0.0, 30.0 * f64::from(seed))));
        assert_eq!(seen, []);
    }
}

/// Without a white margin there is no tag, and with half of it out of the picture neither.
#[test]
fn a_tag_that_is_cut_off_is_left_out() {
    let mut scene = Scene::new(SMALL, ahead(), &[on_the_wall(5, 0.2, [0.0; 3])], 1);
    let middle = |tag: &brant::tags::SeenTag| tag.corners.iter().sum::<Vector2<f64>>() / 4.0;
    for step in 0..40_u32 {
        let truth = Truth::looking_north(2.0, degrees(0.0), turn(0.0, 0.0, 0.5 * f64::from(step)));
        for tag in scene.look(truth) {
            let real = scene.corners(truth, 0).iter().sum::<Vector2<f64>>() / 4.0;
            assert!((middle(&tag) - real).norm() < 0.3, "step {step}");
        }
    }
}
