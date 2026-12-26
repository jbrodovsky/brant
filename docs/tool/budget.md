# Budget

`budget` says which error of a sensor costs a flight the most, and so where a better sensor would help. It flies the config of
[`brant fly`](fly.md) many times: with all errors, with each source of errors alone, and with none.

```bash
brant budget flight.toml
```

This is `examples/multirotor.toml` with 30 s without GNSS, `gnss_outage = { begin_s = 60.0, duration_s = 30.0 }` in `[source]`:

```text
The largest error of the position without GNSS is 33.50 m, the RMS of the flights with seeds 1 to 20.

source               alone (m)  share (%)  all, with half of it (m)
gyroscope noise          25.01         56                     25.55
GNSS                     11.72         12                     31.93
barometer                10.86         11                     32.15
accelerometer bias        6.68          4                     33.00
accelerometer noise       5.52          3                     33.16
magnetometer              0.85          0                     33.49
start in the air          0.68          0                     33.49
gyroscope bias            0.59          0                     33.50
none of these             0.01          0                          
left over                              15                          
```

A gyroscope with half the noise would bring the error from 33.5 m to about 25.6 m. Half of its bias would bring nothing.

## How to read it

- **What is measured** is the largest error of the position in the outage, if the config has a `gnss_outage`. Otherwise, it is the
  RMS of the error over the flight.
- **`alone`** is the error with only this source. A bias is the one at the start together with how it wanders.
- **`share`** is its part of the square of the whole error. Errors that have nothing to do with each other add up in squares, so
  half of the largest one brings much more than half of the others.
- **`left over`** is what the shares don't explain, and tells how far to trust them. It is mostly chance, and shrinks with more
  flights: `--runs 80` halves it, and takes four times as long. If it stays large, the errors don't simply add up in this flight.
- **`none of these`** is the flight without any of these errors.

The estimator is the same in all flights. With half the noise, it could also be told so, and do a little better than the table says.

## What to look out for

- All flights have to come to their end. If one fails, the message has its seed and which errors it had. So it does if
  a flight is over before its `gnss_outage` begins.
- It needs legs or a mission file. With `[mavlink]`, somebody else flies, and no two flights are the same.
- It uses all cores, and writes no files. 20 runs are about 200 flights, which take a few minutes.
