# brant::logs

Reads what flight logs say about the navigation, in one form for every autopilot: PX4's ULog, ArduPilot's DataFlash, and the
MCAP logs of Brant.

This module is behind the feature `logs` of [`brant`](../../README.md), and uses nothing of the autopilot.

```rust,no_run
let flight = brant::logs::read_flight("flight.ulg".as_ref())?;
for innovations in &flight.innovations {
    println!("{} {}: {} innovations", innovations.measurement, innovations.axis, innovations.normalized.len());
}
# Ok::<(), brant::logs::ReadError>(())
```

A `Flight` has the innovations, the refused measurements, resets and faults, vibration, biases, magnetic field, throttle,
fixes and the times of the sensors' data. Whatever a log lacks is empty or `None`.

- **PX4 changes names between releases.** Those from 1.6 to 1.18 are mapped to one, and so are the new names of GNSS after
  that.
- **Units and frames are the same for all:** SI units, seconds, and north, east and down. Only the vibration stays what the
  autopilot makes of it, because PX4 and ArduPilot measure different things.
- **A robot in a room is nowhere on the Earth.** Its log says so, and so does `Flight::is_local`. North and up are those of its frame
  then, and there is no GNSS.
- **A damaged file gives what can be read.** `Flight::damage` says how much couldn't. A log often ends in the middle of a
  message, because the power went off.
- **Any other message** can be read as a table of numbers, with `ulog::read` and `dataflash::read`.

`convert` writes what the sensors measured into a log for `strapdown replay`, so that other filters can run on it.

`read_events` reads the measurements in a [hardware recording](../../../../docs/guides/vehicle/hardware.md), including
samples recorded while no estimator was running.

`export` writes all numbers over time into one Parquet table, with the same names for every autopilot. The writer is our own, and
small, because the usual library brings in dozens of other crates.

Both readers are written from the descriptions of the formats. They use no code of PX4 or ArduPilot.
