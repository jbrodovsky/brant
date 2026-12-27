# When a part fails

An aircraft needs its actuators set whatever happens. So `Autopilot::step` never fails: it always returns settings, and its
`Status` says which part failed, why and since when.

## What goes on

| What fails | What goes on |
|---|---|
| One sensor event, while there is a state for the present time | everything |
| The path, or the vehicle with its command | the vehicle keeps the attitude and the thrust that it wanted last |
| The attitude law, or the mixing | the actuators stay as they were set last |
| There is no state for the present time | the last thrust, with no torque |
| The airspeed, for a vehicle that needs it | everything, with [some care](fixed-wing.md#flying-without-an-airspeed-sensor) |

**This bridges a short failure.** After a longer one, something else has to act. In a whole mission, that is the `Commander` with
its [failsafes](missions.md#failsafes). If you use an `Autopilot` alone, it is your program: look at `Status::state`.

## Call `step` from a clock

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

**A clock is no help if the IMU stops for good.** Without a torque, a vehicle goes on turning as fast as it did. The first x500
turned over 0.33 s after the last sample. What helps is a second IMU: see [below](#with-several-imus).

## If you write a driver

- **Let each sample begin just where the last one ended.** Every hole costs the filter two predictions, even one of a microsecond.
- **If a sample was lost, keep the usual interval,** so that the hole shows.

## With several IMUs

[`RedundantIns`](https://github.com/jbrodovsky/strapdown-rs/tree/v2/docs/navigation/several-imus.md) is an estimator that has one
for each IMU, and goes over to another one if an IMU stops or is wrong. The autopilot takes it in the place of an `Ins`. Such an
estimator goes by the clock: its state is that of the present, whichever sample came last. So the step comes when it always does,
also after the first IMU has failed. [`brant fly`](../guides/cli/multiple-imus.md) lets IMUs fail in simulation.

## Without an IMU

A robot with wheel encoders or motion capture may have no IMU. Then the clock alone drives control. If nothing has shown the motion
for a quarter of a second, there is no state, and [the robot stops](wheels.md#clock-driven-loop-and-sensor-silence).

## Next

- [Missions and failsafes](missions.md): what a whole flight does about it, and what nothing notices.
- [Sources of positions](../guides/extending/outside.md): how a flight goes on without GNSS.
