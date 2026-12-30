# Going on with a saved map

A building changes: somebody moves a shelf, or opens a wing that the robot hasn't seen yet. In this exercise a robot drives through an
office on eleven days, goes on with the same map each time, and somebody moves a shelf to another room every night. You see whether the
map follows, whether it stays small, and whether it stays true.

## Before you start

Use a source checkout of Brant with Rust and Cargo installed. Complete [Finding itself on a saved map](localize.md) first.

## Steps

### Save the record, and not only the picture

`map.save("office.yaml")` writes a picture, which is all that a `Localizer` or another program needs. To go on with a map, save its
record, too: `mapper.record()` has every place where the robot was, and what it saw there. A file of it is as exact as the memory, so a
mapper that goes on with it does the same, bit for bit.

### Go on

```rust
--8<-- "crates/brant-examples/examples/saved_map.rs:go-on"
```

`Mapper::go_on` has to know where the robot is at its first scan, and how sure that is. Here the robot starts at its charger. If it
may be anywhere, make a picture with `record.map(GridConfig::default())` and let a [`Localizer`](localize.md) find it. Once that says
`Found`, give its answer to `Mapper::go_on`, and then the same scan to the new mapper.

[`brant drive`](../../guides/cli/drive.md#map-on) does all this with the `map.record` of an earlier drive.

### Take out what is double

Each drive adds all its scans. `record.thin()` takes out what is double where the robot has been again. The later view replaces the
earlier one only where something has moved, and both stay if the later one saw more. See [Mapping and loop closure](../../concepts/mapping.md#going-on-with-a-map-on-another-day) for why.

### Join two maps

Two robots can map one wing each. `older.join(&newer, &origin, &config)` lays the newer map on the older one. `origin` is about where the
origin of the newer map is on the older, and how sure that is. A few metres and degrees off will do. The two must have some metres of way in
common. If the walls there don't fit, it says so, and changes nothing.

### Run the example

Run the `saved_map` example from the repository root:

```bash
cargo run --release -p brant-examples --example saved_map
```

## Check the result

The example prints a line for each day: the size of the record, how far off the robot was at worst, and how many cells of the shelf are
on the map where it is now, and where it was the day before:

```text
                                         cells of the shelf
 day  places file (MB)      off by (cm)       now    before
   0     142       3.5              3.0        44         0
   1     114       2.8              2.2        30         0
   2     113       2.9              2.5        37         0
   3     112       2.8              1.6        37         0
   4     112       2.8              1.6        30         0
   5     112       2.8              1.6        42         0
   6     113       2.9              1.6        33         0
   7     114       2.9              1.7        38         0
   8     114       2.9              1.5        29         0
   9     115       3.0              1.5        38         0
  10     113       2.9              1.6        28         0
```

The map has the shelf where it is, and nothing where it was. The file doesn't grow, and the robot is no farther off on the last
day than on the first.

![The map after the first day on which the robot went on with it, and after the tenth. The shelf is in another room.](../../figures/saved_map.svg)

## Limits

- **It has only been tried in simulation**, with one shelf that moves in one office.
- **It believes the start.** If `Mapper::go_on` is told that the robot is in another room, the new walls end up in the wrong place. Keep
  the old file until you have looked at the new map.
- **What the robot doesn't see again stays.** A shelf that is gone fades only once the robot has looked through where it was.
- **Joining needs you to say about how the maps lie.** In a building that looks the same from two sides, a wrong guess may fit, too.

## Next

- [Driving to a goal](driving.md): plan routes and drive around unmapped obstacles on the map.
- [Mapping and loop closure](../../concepts/mapping.md): what a record is, and which places it keeps.
