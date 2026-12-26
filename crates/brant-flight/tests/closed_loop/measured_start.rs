//! What the estimator is told of a vehicle that stands on the grass with a noisy IMU.

use brant_flight::{MeasuredAlignment, MeasuredStart};
use strapdown::nalgebra::Vector3;
use strapdown::{
    Aligner, Alignment, AlignmentConfig, ImuIncrement, Micros, Missing, NotAligned, Plant, SensorSample, SensorSource,
    Vec3,
};

use crate::flight::SAMPLE;
use crate::on_the_ground::{biases, world};
use crate::sensing::{ins_config, sensor_errors};

/// More than it needs to align.
const LISTENING: Micros = Micros(20_000_000);

/// What the vehicle would start with after a while with an IMU that has `noise` times what is stated, of which up to 5
/// times are allowed. `change` may spoil each of its samples.
fn start_with(noise: f64, change: impl Fn(Micros, &mut ImuIncrement)) -> Result<MeasuredStart, NotAligned> {
    let mut errors = sensor_errors();
    errors.imu.accel_noise = errors.imu.accel_noise * noise;
    errors.imu.gyro_noise = errors.imu.gyro_noise * noise;
    let mut world = world(1, &errors);
    let ins = ins_config();
    let config = AlignmentConfig {
        most_noise: 5.0,
        ..AlignmentConfig::new(&ins.noise, biases())
    };
    let mut alignment = MeasuredAlignment::from(Alignment::new(ins, config).unwrap());
    while world.time() < LISTENING {
        while let Some(mut event) = world.next().unwrap() {
            if let SensorSample::Imu(increment) = &mut event.sample {
                change(event.measured_at, increment);
            }
            alignment.handle(&event).unwrap();
        }
        world.advance(Micros(world.time().0.saturating_add(SAMPLE.0))).unwrap();
    }
    alignment.start(world.time())
}

fn turn_by(increment: &mut ImuIncrement, rate: f64) {
    increment.angle = increment.angle + Vec3::from_si(Vector3::x() * (rate * SAMPLE.as_seconds()));
}

fn reasons(start: &Result<MeasuredStart, NotAligned>) -> Vec<Missing> {
    start.as_ref().unwrap_err().reasons().collect()
}

#[test]
fn the_estimator_is_told_the_noise_that_was_measured() {
    let stated = ins_config().noise;
    assert_eq!(start_with(1.0, |_, _| {}).unwrap().noise, stated);

    let told = start_with(4.0, |_, _| {}).unwrap().noise;
    for (told, stated) in [(told.gyro.si(), stated.gyro.si()), (told.accel.si(), stated.accel.si())] {
        assert!((told / stated - 4.0).abs() < 0.6, "{told} is not 4 times {stated}");
    }
    assert_eq!(told.gyro_bias, stated.gyro_bias);
}

#[test]
fn it_does_not_start_with_much_more_noise_or_a_broken_axis() {
    let reasons_with_noise = reasons(&start_with(8.0, |_, _| {}));
    assert!(
        matches!(reasons_with_noise[..], [Missing::TooNoisy(_)]),
        "{reasons_with_noise:?}"
    );

    // One axis jumps between two rates.
    let jump = |time: Micros, increment: &mut ImuIncrement| {
        let is_even = (time.0 / 700_000).is_multiple_of(2);
        turn_by(increment, if is_even { 0.5 } else { -0.5 });
    };
    let reasons_with_jumps = reasons(&start_with(1.0, jump));
    assert!(
        matches!(reasons_with_jumps[..], [Missing::Moving(_)]),
        "{reasons_with_jumps:?}"
    );
}

#[test]
fn it_does_not_start_while_the_vehicle_turns() {
    for noise in [1.0, 4.0] {
        let turning = |_, increment: &mut ImuIncrement| turn_by(increment, 3.0_f64.to_radians());
        let reasons = reasons(&start_with(noise, turning));
        assert!(matches!(reasons[..], [Missing::Moving(_)]), "{noise}: {reasons:?}");
    }
}
