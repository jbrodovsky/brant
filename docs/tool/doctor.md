# Doctor

`doctor` reads a flight log and says what is wrong with its navigation. It reads logs of PX4 (`.ulg`) and ArduPilot (`.bin`), so
you can use it without flying Brant. It also reads Brant's own logs (`.mcap`).

If you have no log at hand, make one up. That needs [the source](../learn/examples.md). This one has GNSS that is 60 m off for 10 s:

```bash
cargo run --release -p brant-examples --example log_with_fault
brant doctor target/gnss-jump.ulg --html target/gnss-jump.html
```

This is the start of what it prints:

```text
PX4 1.16.0 on MADE_UP1, 140 s of log. It was in the air for 120 s.
3 serious.

SERIOUS [rule 4] The estimator refused the GNSS position
  In the air, 5.8 % of it was too far from what the estimator expected, all at one time. The longest
  lasted 7.0 s and began at 1:00. At 1:07, this followed: The horizontal position jumped by 60.0 m.
```

Likely causes and what to do follow each finding. With `--html`, the same goes into one page with plots. The page needs no other
file and no network, so you can mail it.

![The page: a finding with its evidence, a plot of the innovations, likely causes and what to do](../figures/doctor_report.png)

Nothing leaves your computer.

## What it looks at

| Rule | It looks for | It is |
|---|---|---|
| 1 | Innovations that spread more than the estimator expects | a warning from 1.5 times on, serious from 2.5 |
| 2 | Innovations that are off to one side on average | a warning from 0.5 standard deviations on, serious from 1 |
| 3 | Innovations that depend on the last ones | a note from a correlation of 0.7 on |
| 4 | Refused measurements, and what followed | a warning from 1 s on, serious from 10 s on or if a reset followed |
| 5 | Resets, faults and failsafes of the estimator, in words | a warning, or serious if it is large or the failsafe acted |
| 6 | Vibration, and accelerometers at the end of their range | by the limits of PX4's Flight Review (a note from 4.9 m/s² on, a warning from 9.8) and of ArduPilot's guide (a warning from 30, serious from 60). Serious from 100 clipped samples on |
| 7 | Biases of the IMU that still move late in the flight, or are at their limit | a warning from 0.3 degrees/s or 0.15 m/s² on |
| 8 | A magnetic field whose strength follows the current or the throttle, or differs between ground and air | a warning from 8 % on, or 15 % between ground and air. Serious from 30 % |
| 9 | A barometer that follows the current or the throttle, or is wrong near the ground | a warning from 1 m on, serious from 3 m |
| 10 | GNSS fixes that come later or earlier than the delay that is set | a warning from 60 ms on, serious from 120 ms |
| 11 | Timestamps that go backwards, and IMU data that are missing | a warning from 20 ms on, serious from 0.5 s |
| 12 | Fixes that are missing, jump, or are bad by the receiver's own word | depends on how long and how far |

An innovation is how far a measurement was from what the estimator expected. If the estimator knows how good it is, innovations look
like noise around 0.

Only the time in the air counts, and for most rules not the first and last 3 s of it.

**A rule that lacks a signal says so.** The end of the report lists what wasn't checked, and why. ArduPilot logs only the size of
some innovations and no direction, for example, so rules 2 and 3 can't always be checked there.

## In a script

```bash
brant doctor flight.ulg --json report.json --fail-on serious
```

| Exit code | Meaning |
|---|---|
| 0 | The log was read. Without `--fail-on`, this says nothing on what was found |
| 1 | The log can't be read, or a report can't be written |
| 2 | The arguments are wrong |
| 3 | There is a finding that is as bad as `--fail-on` says, or worse: `note`, `warning` or `serious` |

The JSON has every rule with its outcome, `found`, `clear` or `not_checked`, and how regular each sensor's data are. Its `format`
counts up when a field changes its meaning.

## What to keep in mind

- **The evidence is measured, and the causes are guesses.** They are in the order that we find most likely in general, not for this log.
- **No finding doesn't mean that all is well.** The log may lack what would show it: read the list of what wasn't checked.
- **Rule 10 sees less than there is.** The estimator's velocity follows GNSS in part, so the real difference can be larger.
- **The limits of rules 1 to 3 and 7 to 12 are our own.** They were set on the logs below.
- **Names change between releases of PX4.** Those from 1.6 to 1.18 are known, and the new names of GNSS after that. Until 1.12, PX4
  logged vibration in another unit or not at all, so `doctor` computes it from the accelerometer there, and says so.

## How far to trust it

We ran `doctor` on 243 public logs of real PX4 vehicles, from releases 1.5 to 1.18. PX4's community shares them under CC BY 4.0 in
[Flight Review](https://logs.px4.io/browse). It read all but one, which has nothing on navigation in it. Some pilots rate their
flights or say what went wrong, so we compared that with what `doctor` found. A flight counts here if it has a serious finding:

| Release | The pilot blamed a sensor or vibration | The pilot called the flight good |
|---|---|---|
| 1.13 and later | 27 of 43 flights | 9 of 27 |
| before 1.13 | 7 of 17 | 3 of 33 |

So a serious finding is much more common in flights with trouble, but it doesn't mean that the pilot noticed any. A compass that the
estimator refused for half a minute is a fact, even if the flight went well. The limits were set with these logs in view, so expect a
bit less on yours. Vibration alone tells the two groups apart poorly, so it is never serious by itself for PX4.

Where PX4 doesn't log its vibration in m/s², `doctor` computes it. On 86 flights that have both, the two agree:

![The vibration that doctor computes against PX4's own: all flights lie near the line where both are equal](../figures/doctor_vibration.svg)
