# What a log says about the control loops

With `[signals]` in its config, a run of `brant fly`, `brant sail` or `brant drive` writes how its control loops are wired and what is
on their wires, for a program that shows them as a block diagram. The run is the same, to the last bit, with and without it.

```toml
[signals]
rate_hz = 10.0
```

The rate is that of the records. More than the vehicle takes steps is no use, which is 250 Hz for one that flies. At 10 Hz, a minute of
flight makes the log about 3 MB larger. As the [records about the world](world-records.md), these are JSON messages in the MCAP file,
and they are written as the run goes on.

## Channels

| Channel | What it has | When |
|---|---|---|
| `/extra/loops` | each control loop, and how it is wired | once, at the start |
| `/extra/signals` | what is on the wires | at the rate of the config |

Both have `time_us`, the time of the run in microseconds, and `version`, now 1. Refuse a newer one than you know. New fields that can be
passed over don't count it up.

## `/extra/loops`

`loops` is a list from the outermost loop to the actuators.

| Field | What it is |
|---|---|
| `name` | what the loop does. One inside of another begins with the name of that and of the block that it is: `motion.energy` is the block `energy` of `motion` |
| `diagram` | how it is wired, or `null` if it is still plain code and not a [diagram](diagrams.md) |

| Vehicle | Its loops |
|---|---|
| multirotor | `path`, `position`, `position.against_wind`, `attitude`, `allocation` |
| fixed-wing | `path`, `motion`, `motion.energy`, `attitude`, `allocation` |
| boat | `path`, `motion`, `steering`, `allocation` |
| robot on wheels | `path`, `motion`, `steering`, `allocation` |

Which of them are diagrams changes as Brant's loops move onto diagrams, and with the config: `attitude` is one with
`[controller] kind = "pid"`, and not with `"geometric"`. So go by `diagram` and not by the name.

A `diagram` has the names that [`brant diagram`](cli.md) gives:

| Field | What it is |
|---|---|
| `name` | what it is called in the code |
| `rates` | for each rate that is slower than that of the loop its `name`, and how many steps there are from one run to the next in `every` |
| `nodes` | for each node its `name`, its `kind` (`input`, `output`, `constant`, `parameter`, `block`, `state` or `function`), a `detail` (its type, the value of a constant or the function that is called) and the name of its `rate`, or `null` if it runs in every step |
| `wires` | for each wire the nodes `from` and `to`, the `part` of the signal that it takes, such as `position.x`, and the `port` that it goes to. Both are empty where there is nothing to tell. `transition` is `hold`, `sample` or `keep` if it crosses from one rate to another, or else `null` |

## `/extra/signals`

`loops` has the signals of each diagram by the name of the loop, and in it the value that comes out of each node by the name of the node:

```json
{"position": {"thrust": 24.1, "command": {"position": [0.3, 0.3, -10.0], "heading": 0.0}}}
```

- **No signal comes from** an output, a constant or a parameter. What reaches an output is the signal at the other end of its wire.
- **A loop is left out** until it has run, and one that isn't a diagram always.
- **The values are those of the last time that the loop ran.** The outer loops run less often than the inner ones, and no loop of motion
  runs while the vehicle is on the ground.
- **Numbers are in SI units**, angles in radians. A vector is a list and a quaternion is `[x, y, z, w]`. A type with fields is an
  object, `None` is `null`, and a variant without fields is its name.
- **What JSON can't have as a number** is a text: `NaN`, `inf` and `-inf`. So is a signal of a type that prints itself in an unusual way.

## Without a run

`brant diagram` shows the loops of a config before anything flies. With `--json`, it prints the record `/extra/loops`, but for its time:

```bash
brant diagram examples/fixed-wing.toml
brant diagram examples/fixed-wing.toml --json
```

It reads only the vehicle and its controller, so the rest of the config can be unfinished or wrong.

## In your own code

- `Commander::each_loop` of `brant-flight` goes through the same loops. `Diagram` of `brant-blocks`, which every `diagram!` implements,
  gives the wires as data.
- The signals are there only with the feature `signals` of `brant-flight`. Without it, a diagram keeps nothing, takes no memory for it
  and does no work. `brant` has it on, and a build for a microcontroller doesn't unless you ask for it.

## Limits

- **Only a simulated vehicle** has control loops in `brant`. A recording and hardware ignore the section, since nothing is steered.
- **No sensors and no navigation filter**: those aren't control loops, and the log has their measurements and solutions elsewhere.
