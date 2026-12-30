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
--8<-- "crates/brant-cli/examples/fog.rs:extension"
```

A step has the true state of the vehicle. Use it to simulate something, and never to help the autopilot, which couldn't know it.

It also has `solution`: where the autopilot thought the vehicle was after the step before, and how sure it was. A sensor of yours
that needs a first guess, such as one that compares what it sees with a map, starts from that, as it would on a real vehicle:

```rust
--8<-- "crates/brant-cli/tests/fly/extensions.rs:solution"
```

The solution is in the frame of `RunStart::plane`: on the Earth, or in the local frame of a room or a field. A mission and a trip
have none until the vehicle is armed.

### Make it a program

`cli::run` is the whole command line of `brant`, so your program takes the same commands and options:

```rust
--8<-- "crates/brant-cli/examples/fog.rs:main"
```

### Fly with it

Copy `examples/multirotor.toml`, add the table, and run your program in place of `brant`:

```toml
[fog]
begins_at_m = 9.5
```

```sh
cargo run --release -p brant-cli --example fog -- fly flight.toml
```

The table goes into the config of a drive or a trip in the same way, and `drive` and `sail` take the place of `fly`. Two things differ:

- A drive has 100 steps a second, and the others have 250. Its steps also have the scans of the lidar, which you can take away.
- The robot of a drive has no GNSS receiver, so this fog takes nothing from it.

## Check the result

What your extension says of the flight is at the end of the summary, and for a flight or a trip with `--json` in the file. Its records are in the log on channels
that begin with its name, here `/extra/fog/lost`. The changed sensor events are there as the autopilot got them, so `strapdown replay`
gives the same solutions without your program.

That ends once an extension sets `ranking` in a step, to say which sources of positions the autopilot is to trust. The log keeps the fixes that the
autopilot then passes over, and a replay uses them. Each such order is in the log on `/extra/<name>/ranking`, with the sources that it names, the best first,
and whether the others count.

A flight, a drive or a trip whose config doesn't have the table is the same as with plain `brant`, bit for bit. Plain `brant` refuses the table.

## Limits

- Only `brant fly`, `brant drive` and `brant sail` can be extended. The other commands refuse the table.
- A program has one extension.
- What happens before the vehicle is armed for a mission or a trip isn't in the log. What you record after it is disarmed is.
- If your extension fails, a flight or a trip still leaves its log as that of one that ended badly. A drive leaves none.
- If the config has the table, an error about another key names it, but not its line.

## Next

- [Sources of positions](outside.md): measurements that you can add, and which source leads.
- [What a log says about the world](../../reference/world-records.md): the records that `brant-view` draws.
