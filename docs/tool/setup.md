# Set up

```bash
brant setup > flight.toml
brant fly flight.toml
```

`setup` prints a config file to start from. It works as it is. What a flight needs is filled in, and every other option is
commented out, with its default and what it does:

```toml
# The time from one fix to the next.
#interval_s = 1.0
```

To use an option, remove the `#` in front of it.

| Command | What the file is for |
|---|---|
| `brant setup` | a [flight](fly.md) |
| `brant setup route` | a goal and what is in the way, for [`brant plan`](plan.md) |
| `brant setup mission` | a [mission](../concepts/missions.md), which a flight can name |
| `brant setup drive` | a robot in simulated rooms, for [`brant drive`](drive.md) |
| `brant setup sail` | a boat on simulated water, for [`brant sail`](sail.md) |
| `brant setup record` | the sensors of a Linux computer, for [`brant record`](record.md) |
| `brant setup tags` | a camera and where AprilTags hang, for [`brant tags`](tags.md) |

With `--output flight.toml`, or `-o`, it goes to a file. A file that is there already is never replaced.

??? note "The whole file for a flight"

    ```toml
    --8<-- "crates/brant-cli/templates/flight.toml"
    ```

## Answer questions instead

```bash
brant setup --guided
```

This asks for the settings of a flight one by one:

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

Enter takes what is in brackets. An answer that can't be right is asked for again. Then it asks where the flight starts,
how the wind is, whether GNSS fails on the way, and which filter and which control laws fly the vehicle.

The file is the one of `brant setup` with your answers in it, so all other options are still there to find. If the
flight can't be flown like that, for example in too much wind, it says so and names what to change.

If you choose a mission and name a file that isn't there, `setup` offers to make that one too.

The same works for the other two files of a flight:

- `brant setup route --guided` asks for the goal, how much room to leave, how much wind to expect, and for the hills and
  fences on the way.
- `brant setup mission --guided` asks for the take-off, for one place after the other, how long to stay at each, how the
  mission ends, and for fences. What the vehicle couldn't fly, such as a waypoint right at the take-off, it refuses at
  once. If the mission leads across a fence, you can move the waypoint or the fences.

`brant setup drive`, `brant setup sail`, `brant setup record` and `brant setup tags` have no questions yet.
