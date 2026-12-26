# brant-drivers

Turns the bytes of a device into plain measurements, each with the time when it was measured, and speeds into the bytes for a robot base. It works without the rest of Brant.

| Device | Module | Tried on a real one |
|---|---|---|
| LD19 and LD06, 2D lidars | `ld19` | **no**, only on a [simulated one](../brant-devices/README.md) and on the example in its manual |
| RPLIDAR C1 and S1, 2D lidars | `rplidar` | **no**, only on a simulated C1 |
| u-blox M9, M10 and F9, GNSS receivers | `u_blox`, with the feature `u-blox` | **no**, only on a simulated one |
| ICM-42688-P, IMU chip on SPI | `icm42688` | **no**, only on a simulated one |
| iRobot Create 2, and Roomba 500 and 600, robot bases | `create2` | **no**, only on a simulated one |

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

An RPLIDAR stands still until it is told to measure. `set_up` gives the bytes for that, and starts it again after it lost its power:

```rust,no_run
use brant_drivers::rplidar::{C1_BAUD_RATE, Rplidar};
use brant_drivers::serial::{Clock, SerialLine};

let clock = Clock::start();
let mut line = SerialLine::new("/dev/ttyUSB0", C1_BAUD_RATE);
let mut lidar = Rplidar::new(C1_BAUD_RATE);
let mut buffer = [0; 256];
loop {
    let mut requests = Vec::new();
    lidar.set_up(clock.now(), &mut requests);
    line.write(&requests);
    let bytes = line.read(&mut buffer);
    let now = clock.now();
    for points in bytes.iter().filter_map(|byte| lidar.receive(*byte, now)) {
        println!("{:?}", points[0]);
    }
}
```

A u-blox receiver has to be told what to send:

```rust,no_run
use brant_drivers::serial::{Clock, SerialLine};
use brant_drivers::u_blox::{Config, Port, UBlox};
use strapdown::Micros;

let clock = Clock::start();
let mut line = SerialLine::new("/dev/serial/by-id/usb-u-blox-if00", 38_400);
let mut receiver = UBlox::new(Config {
    port: Port::Usb,
    interval: Micros(200_000),
    latency: Micros(50_000),
});
let mut buffer = [0; 256];
loop {
    if receiver.needs_set_up(clock.now()) {
        let mut settings = Vec::new();
        receiver.set_up(clock.now(), &mut settings);
        line.write(&settings);
    }
    let bytes = line.read(&mut buffer);
    let now = clock.now();
    for event in bytes.iter().filter_map(|byte| receiver.receive(*byte, now)?.event()) {
        // For the next step of the autopilot.
        println!("{event:?}");
    }
}
```

A robot base also gets bytes, for the speed that it should drive at. It stops if nobody asks for one in half a second:

```rust,no_run
use brant_drivers::create2::{BAUD_RATE, Create2, wheel_radius};
use brant_drivers::serial::{Clock, SerialLine};
use strapdown::uom::si::f64::{AngularVelocity, Length, Velocity};
use strapdown::uom::si::{angular_velocity::radian_per_second, length::millimeter, velocity::meter_per_second};
use strapdown::DifferentialDrive;

let clock = Clock::start();
let mut line = SerialLine::new("/dev/ttyUSB0", BAUD_RATE);
// How far apart your wheels are is what a test drive finds out: see `wheels::TestDrive`.
let mut base = Create2::new(DifferentialDrive::new(wheel_radius(), Length::new::<millimeter>(235.0))?);
let mut buffer = [0; 256];
loop {
    let mut requests = Vec::new();
    base.keep_up(clock.now(), &mut requests);
    // A slow curve to the right.
    let (forward, turn_rate) = (Velocity::new::<meter_per_second>(0.1), AngularVelocity::new::<radian_per_second>(0.2));
    base.drive(forward, turn_rate, clock.now(), &mut requests);
    line.write(&requests);
    let bytes = line.read(&mut buffer);
    let now = clock.now();
    for report in bytes.iter().filter_map(|byte| base.receive(*byte, now)) {
        println!("{:?} {:?}", report.ticks, report.bump);
    }
}
# #[expect(unreachable_code)]
# Ok::<(), strapdown::NavError>(())
```

An IMU chip is on an SPI bus of [`embedded-hal`](https://docs.rs/embedded-hal), which nearly every microcontroller has, and Linux with
`linux-embedded-hal`:

```rust
use brant_drivers::icm42688::{Direction, Error, Icm42688, SampleRate, mounting};
use embedded_hal::{delay::DelayNs, spi::SpiDevice};
use strapdown::Micros;

fn run<Spi: SpiDevice>(spi: Spi, mut delay: impl DelayNs, now: impl Fn() -> Micros) -> Result<(), Error<Spi::Error>> {
    // With the print on top, and the x-axis to the front.
    let axes = mounting(Direction::Forward, Direction::Left).unwrap();
    let mut imu = Icm42688::new(spi, axes, SampleRate::Hz1000);
    imu.set_up(&mut delay)?;
    loop {
        for event in imu.read(now())?.events() {
            // For the next step of the autopilot.
        }
        delay.delay_ms(4);
    }
}
```

[The guide](../../docs/extending/drivers.md) shows how to make a map with it, and how to write another driver.

## License

MIT or Apache-2.0, at your option.
