# Handle timing and driver failures

Call `Autopilot::step` from a steady clock and report timing gaps accurately from your drivers so silent sensors are
detected instead of freezing actuator outputs.

## Before you start

Read [When a part fails](../../concepts/failures.md) for what `Autopilot::step` returns when a sensor or control stage
fails. If you are implementing a sensor driver, read [Drivers](../../extending/drivers.md) first.

## Steps

### Call `step` from a clock

Drive `Autopilot::step` (or `Commander::step`) from a steady timer rather than only when an IMU sample arrives.

A step that only comes with an IMU sample doesn't come when the IMU falls silent. Then nobody notices, and the actuators stay as
they are. With a clock, the vehicle isn't turned any more until the next sample, and the status says since when there has been none.

This is what a hole in the IMU data did to a simulated x500 that had just flown round a corner of 90°, when the motion changes
fastest:

| Lost | With a clock, the worst flight | Without a clock, the worst flight |
|---|---|---|
| 40 ms | 1.1 m off | 1.2 m off |
| 60 ms | 1.5 m off | 2.6 m off |
| 80 ms | 1.8 m off | 7.6 m off |
| 100 ms | 2.6 m off | all of 1000 turned over |

These are the worst of 300 flights in the first row, and of 1000 in the others. On a straight line, one lost sample
moved it by 0.024 m at most.

If you use an `Autopilot` without a `Commander`, inspect `Status::state` on every step so your program can act if the
outage persists.

### Report timing gaps in a driver

When writing a driver that emits IMU samples:

- **Let each sample begin just where the last one ended.** Every hole costs the filter two predictions, even one of a microsecond.
- **If a sample was lost, keep the usual interval,** so that the hole shows.

### Switch over when an IMU stops for good

A clock bridges short dropouts, not a permanent IMU failure. To survive an IMU that stops completely, put
[`RedundantIns`](https://github.com/jbrodovsky/strapdown-rs/tree/v2/docs/navigation/several-imus.md) in place of `Ins`
and test IMU failure in simulation with [`brant fly`](../../tool/fly.md#several-imus).

## Check the result

Inject a short IMU dropout in simulation or in a driver test and verify that:

- `step` continues to run on the clock tick during the gap,
- `Status` reports which part failed and since when, and
- actuator commands drop torque rather than holding the last turn command.

For a driver, confirm that contiguous samples have no microsecond gaps between end and start timestamps, and that a
dropped sample preserves the nominal sample interval so the gap is visible to the estimator.

## Limits

- **A clock is no help if the IMU stops for good.** Without a torque, a vehicle goes on turning as fast as it did. The
  first simulated x500 turned over 0.33 s after the last sample.
- The dropout table above comes from simulated x500 flights (300 runs in the first row, 1000 in the others), not real
  hardware flights.
- Running several IMUs with `RedundantIns` increases CPU and stack usage; see
  [Builds](../vehicle/builds.md#several-imus) for current microcontroller limits.

## Next

- [When a part fails](../../concepts/failures.md): the full table of what `Autopilot::step` holds when each part fails.
- [Drivers](../../extending/drivers.md): turn device bytes into measurements and test timing.
- [Missions and failsafes](../../flight/missions.md): how `Commander` responds to prolonged failures.
