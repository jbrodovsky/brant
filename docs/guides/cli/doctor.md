# Diagnose a flight log

Inspect a PX4 (`.ulg`), ArduPilot (`.bin`) or Brant (`.mcap`) flight log locally to find navigation problems, their
evidence and likely causes.

## Before you start

Install `brant` by following [Getting started](../../learn/getting-started.md#install) and have a flight log. If you do not
have a log on hand, a source checkout can generate a synthetic PX4 log with a 60 m GNSS jump for 10 s (see
[Examples](../../learn/examples.md)).

## Steps

### Run a diagnosis and write an HTML report

Generate the sample log (optional, from a source checkout) and run `brant doctor`:

```bash
cargo run --release -p brant-examples --example log_with_fault
brant doctor target/gnss-jump.ulg --html target/gnss-jump.html
```

`--html` writes a single self-contained HTML report with plots that needs no external files or network access. Nothing
leaves your computer.

### In a script

Write structured JSON and fail a pipeline on findings at or above a chosen severity (`note`, `warning` or `serious`):

```bash
brant doctor flight.ulg --json report.json --fail-on serious
```

| Exit code | Meaning |
|---|---|
| `0` | The log was read (without `--fail-on`, this says nothing about what was found) |
| `1` | The log could not be read or a report could not be written |
| `2` | Invalid arguments |
| `3` | At least one finding reached or exceeded `--fail-on` |

The JSON lists every rule's outcome (`found`, `clear` or `not_checked`) and sensor data regularity; its `format` field
increments when a field changes meaning. See the [command-line reference](../../reference/cli.md#brant-doctor) for all
options.

## Check the result

`brant doctor` prints a summary followed by each finding's evidence, likely causes and suggested actions:

```text
PX4 1.16.0 on MADE_UP1, 140 s of log. It was in the air for 120 s.
3 serious.

SERIOUS [rule 4] The estimator refused the GNSS position
  In the air, 5.8 % of it was too far from what the estimator expected, all at one time. The longest
  lasted 7.0 s and began at 1:00. At 1:07, this followed: The horizontal position jumped by 60.0 m.
```

![The page: a finding with its evidence, a plot of the innovations, likely causes and what to do](../../figures/doctor_report.png)

Rules check airborne time (excluding the first and last 3 s for most rules). Any rule lacking required signals is listed at
the end under what was not checked, and why (for example, ArduPilot logs only the magnitude of some innovations, so rules 2
and 3 cannot always run):

| Rule | What it checks | Thresholds |
|---|---|---|
| 1 | Innovation spread wider than expected | warning ≥ 1.5×, serious ≥ 2.5× |
| 2 | Mean innovation offset to one side | warning ≥ 0.5 σ, serious ≥ 1 σ |
| 3 | Autocorrelation of innovations | note ≥ 0.7 |
| 4 | Refused measurements and what followed | warning ≥ 1 s, serious ≥ 10 s or followed by a reset |
| 5 | Estimator resets, faults and failsafes | warning, or serious if large or failsafe acted |
| 6 | Vibration and clipped accelerometers | PX4 Flight Review limits (note ≥ 4.9 m/s², warning ≥ 9.8) and ArduPilot limits (warning ≥ 30, serious ≥ 60); serious ≥ 100 clipped samples |
| 7 | IMU biases still drifting late in flight or at limit | warning ≥ 0.3 °/s or 0.15 m/s² |
| 8 | Magnetic field correlated with current/throttle or differing between ground and air | warning ≥ 8 % (or 15 % ground vs. air), serious ≥ 30 % |
| 9 | Barometer correlated with current/throttle or wrong near ground | warning ≥ 1 m, serious ≥ 3 m |
| 10 | GNSS fix timing offset from configured delay | warning ≥ 60 ms, serious ≥ 120 ms |
| 11 | Backwards timestamps and missing IMU data | warning ≥ 20 ms, serious ≥ 0.5 s |
| 12 | Missing, jumping or receiver-flagged bad GNSS fixes | depends on duration and jump size |

An innovation is the difference between a measurement and what the estimator predicted; when well-tuned, innovations look
like zero-mean noise.

## Limits

- **Evidence is measured; causes are general guesses** ordered by overall likelihood, not specific to your airframe.
- **No finding does not prove the flight was healthy.** Always check the list of skipped rules at the end of the report.
- **A log in a [local frame](navigation-frame.md), as of [`drive`](drive.md), is nowhere on the Earth.** The report says so (`is_local` in the JSON), and the rules on GNSS are skipped.
- **Rule 10 underestimates delay error** because estimator velocity partly tracks GNSS.
- **Thresholds for rules 1–3 and 7–12 are Brant's own**, calibrated on 243 public real PX4 logs (releases 1.5–1.18,
  CC BY 4.0 from [Flight Review](https://logs.px4.io/browse); 242 readable). Expect slightly lower separation on unseen
  logs. Vibration alone separates trouble poorly, so it is never serious by itself for PX4.

  | Release | Pilot blamed a sensor or vibration | Pilot called the flight good |
  |---|---|---|
  | 1.13 and later | 27 of 43 flights | 9 of 27 |
  | before 1.13 | 7 of 17 | 3 of 33 |

- **PX4 field names vary by release.** Releases 1.6–1.18 and newer GNSS names are recognized. Before 1.12, PX4 logged
  vibration in another unit or omitted it, so `doctor` computes it from the accelerometer and says so. On 86 flights with
  both signals, computed and logged vibration agree:

  ![The vibration that doctor computes against PX4's own: all flights lie near the line where both are equal](../../figures/doctor_vibration.svg)

## Next

- Measure GNSS-loss drift on the same log with [`brant outage`](outage.md).
- Convert a PX4 or ArduPilot log for replay or table analysis with [`brant convert`](convert.md).
- Look up all `brant doctor` options in the [command-line reference](../../reference/cli.md#brant-doctor).
