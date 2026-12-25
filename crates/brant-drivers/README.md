# brant-drivers

Turns the bytes of a device into plain measurements, each with the time when it was measured. It works without the rest of Brant.

| Device | Module | Tried on a real one |
|---|---|---|
| LD19 and LD06, 2D lidars | `ld19` | **no**, only on a [simulated one](../brant-devices/README.md) and on the example in its manual |

A driver doesn't open ports, wait or allocate. You give it bytes and the time when they came, and it gives back what they say. So the
same code runs on a microcontroller, on a computer and on a recording.

On a computer, the feature `serial` has a serial port that goes on after its cable was pulled:

```rust,no_run
use brant_drivers::ld19::{BAUD_RATE, Ld19};
use brant_drivers::serial::{Clock, SerialLine};

let clock = Clock::start();
let mut line = SerialLine::new("/dev/ttyUSB0", BAUD_RATE);
let mut lidar = Ld19::new();
let mut buffer = [0; 256];
loop {
    let bytes = line.read(&mut buffer);
    let now = clock.now();
    for packet in bytes.iter().filter_map(|byte| lidar.receive(*byte, now)) {
        println!("{:?}", packet.points[0]);
    }
    // Waiting, working, silent or garbled, and since when.
    println!("{:?} {:?}", lidar.state(now), line.problem());
}
```

[The guide](../../docs/extending/drivers.md) shows how to make a map with it, and how to write another driver.

## License

MIT or Apache-2.0, at your option.
