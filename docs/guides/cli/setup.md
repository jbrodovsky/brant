# Set up a config file

Generate a working starter TOML file for `brant` commands, or answer prompts to fill in a flight, route or mission file.

## Before you start

Install `brant` by following [Getting started](../../learn/getting-started.md#install).

## Steps

### Print or write a starter file

Print a default flight config to standard output and run it with [`brant fly`](fly.md):

```bash
brant setup > flight.toml
brant fly flight.toml
```

Pass `-o` / `--output FILE.toml` to write directly to a new file. Pass a `KIND` argument (`flight`, `route`, `mission`,
`drive`, `sail`, `record` or `tags`) to generate a template for another command. See the
[command-line reference](../../reference/cli.md#brant-setup) for all kinds and options.

Every generated file works as printed. Optional keys are commented out with their defaults and descriptions:

```toml
# The time from one fix to the next.
#interval_s = 1.0
```

Remove the `#` in front of a key to enable it.

??? note "The whole file for a flight"

    ```toml
    --8<-- "crates/brant-cli/templates/flight.toml"
    ```

### Answer questions instead

Build a flight config interactively with `--guided`:

```bash
brant setup --guided
```

`setup` prompts for the vehicle, flight type, start location, wind, GNSS outage, filter and control laws:

```text
Which vehicle?
  1  multirotor  PX4's x500, a quadrotor of 2 kg
  2  fixed-wing  the Aerosonde, an aircraft with a wingspan of 2.9 m
A number or a name [multirotor]: 2

What does it fly?
  1  legs            a short round trip in the air, which you can change in the file
  2  mission         a mission file, from the ground to the ground
  3  ground-station  what QGroundControl, or another ground station, sends it
A number or a name [legs]:
```

Press Enter to accept the default in brackets. Invalid answers are asked again. The resulting file is the same starter
template with your answers filled in, so every other option remains visible. If you choose a mission and name a file that
does not exist yet, `setup` offers to create that file as well.

Guided mode also works for routes and missions:

- `brant setup route --guided` asks for the goal, clearance, expected wind, hills and fences for [`brant plan`](plan.md).
- `brant setup mission --guided` asks for the take-off, waypoints, hold times, ending and fences for a
  [mission](../../concepts/missions.md). Impossible items, such as a waypoint at the take-off point, are rejected immediately;
  if a path crosses a fence, you can move the waypoint or the fence.

## Check the result

Run the matching command on the generated file (for example `brant fly flight.toml`). If guided answers produce a flight
the vehicle cannot fly, such as excessive wind, `setup` reports it and names what to change before writing.

## Limits

- `brant setup` never overwrites an existing file when writing with `--output` or `--guided`.
- `brant setup drive`, `brant setup sail`, `brant setup record` and `brant setup tags` do not support `--guided` yet.

## Next

- [Fly a simulated aircraft](fly.md) with the generated config.
- Look up all `brant setup` arguments in the [command-line reference](../../reference/cli.md#brant-setup), and config keys
  in the [`fly`](../../reference/config-fly.md), [`plan`](../../reference/config-plan.md),
  [`drive`](../../reference/config-drive.md) and [`sail`](../../reference/config-sail.md) references.
