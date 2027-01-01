# Add to simulated flights

Let a program of your own take part in what `brant fly`, `brant drive` and `brant sail` simulate: change what the sensors measure, add a sensor that Brant doesn't
simulate, or watch the sensors and record what you make of them. The autopilot doesn't notice. It gets sensor events as always. An extension can also
tell it which source of positions to trust, as a program on the vehicle could.

## Before you start

You need a source checkout of Brant with Rust installed, and a [config file](../cli/fly.md) that flies. If you only want to send
a position to a vehicle, you don't need this: see [Sources of positions](outside.md).

## Steps

### Write the extension

An extension has a name, which is also that of its table in the config file. It can't be the name of a section that a config of Brant
has anyway, such as `mission` or `map`. For each flight, drive or trip of a boat, it makes a participant, which gets every
step before the autopilot does. This one takes the fixes away above some height:

```rust
--8<-- "crates/brant-examples/examples/fog.rs:extension"
```

A step has the true state of the vehicle. Use it to simulate something, and never to help the autopilot, which couldn't know it.

It also has `solution`: where the autopilot thought the vehicle was after the step before, and how sure it was. A sensor of yours
that needs a first guess, such as one that compares what it sees with a map, starts from that, as it would on a real vehicle:

```rust
--8<-- "crates/brant-cli/tests/fly/extensions.rs:solution"
```

The solution is in the frame of `RunStart::plane`: on the Earth, or in the local frame of a room or a field. A mission and a trip
have none until the vehicle is armed.

`RunStart::kind` says whether the vehicle flies, drives or sails. If your extension isn't made for one of them, return an error from
`begin`.

`RunStart::has_errors` is `false` in some runs of `brant doctor budget`, which finds out what each sensor costs. If you simulate a sensor, leave
its noise and its offsets out then, and state the same uncertainty as ever.

### Make it a program

`cli::run` is the whole command line of `brant`, so your program takes the same commands and options:

```rust
--8<-- "crates/brant-examples/examples/fog.rs:main"
```

In the source checkout, it is the example `fog` of `brant-examples`. A program in a repository of your own needs these in its
`Cargo.toml`, all of Brant and strapdown from one commit each, so that there is one copy of their types:

```toml
[dependencies]
brant-cli = { git = "https://github.com/jbrodovsky/brant", rev = "<commit>" }
# The same commit as in Brant's own Cargo.toml.
strapdown = { git = "https://github.com/jbrodovsky/strapdown-rs", rev = "<commit>" }
serde_json = "1"
toml = "1"
```

### Fly with it

Copy `examples/multirotor.toml`, add the table, and run your program in place of `brant`:

```toml
[fog]
begins_at_m = 9.5
```

```sh
cargo run --release -p brant-examples --example fog -- fly flight.toml
```

The table goes into the config of a drive or a trip in the same way, and `drive` and `sail` take the place of `fly`. Two things differ:

- A drive has 100 steps a second, and the others have 250. Its steps also have the scans of the lidar, which you can take away.
- The robot of a drive only has a GNSS receiver with `[sensors.gnss]`. Without it, this fog takes nothing from it.

## Check the result

What your extension says of the flight is at the end of the summary, and for a flight or a trip with `--json` in the file. Its records are in the log on channels
that begin with its name, here `/extra/fog/lost`. The changed sensor events are there as the autopilot got them, so `strapdown replay`
gives the same solutions without your program.

That ends once an extension sets `ranking` in a step, to say which sources of positions the autopilot is to trust. The log keeps the fixes that the
autopilot then passes over, and a replay uses them. Each such order is in the log on `/extra/<name>/ranking`, with the sources that it names, the best first,
and whether the others count.

A flight, a drive or a trip whose config doesn't have the table is the same as with plain `brant`, bit for bit. Plain `brant` refuses the table.

## Limits

- `brant fly`, `brant drive`, `brant sail` and the studies of `brant doctor` can be extended: `budget`, `consistency`, `sensitivity` and
  `observe`. The studies make many runs at the same time and call `begin` for each, so keep nothing in the extension that one run
  would change for another. `brant doctor states`, `settings` and `timing` pass over the table, and the other commands refuse it.
- A program has one extension.
- What your extension adds is its own. The outages of the config (`gnss_outage`, `mag_outage`) and the hidden height of a room are
  applied before it gets a step, so a fix that it adds during an outage reaches the autopilot, while the summary still names the outage.
- What it adds comes before the sample of the first IMU, with which the autopilot navigates. When that IMU has stopped, it comes after
  the samples of the others. The autopilot then goes by the clock, and takes it as well.
- A record can't have a field `vehicle` or `time_us`. The log adds those.
- An order of the sources of positions lasts until the next one, also into the flights after this one. From the first order on, a replay of the
  log no longer gives the same solutions. A record can't be called `ranking`: that is the name of the record of each order.
- What happens before the vehicle is armed for a mission or a trip isn't in the log. What you record after it is disarmed is.
- If your extension fails, a flight or a trip still leaves its log as that of one that ended badly. A drive leaves none.
- If the config has the table, an error about another key names it, but not its line.

## Next

- [States of your own](states.md): let the filter find out what is wrong with a sensor of yours.
- [Sources of positions](outside.md): measurements that you can add, and which source leads.
- [What a log says about the world](../../reference/world-records.md): the records that `brant-view` draws.
