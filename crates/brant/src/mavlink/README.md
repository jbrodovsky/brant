# brant::mavlink

Lets a ground station that speaks [MAVLink](https://mavlink.io), such as QGroundControl, watch a vehicle that Brant
flies, plan for it and command it. A companion computer or a motion capture system can send positions with `ODOMETRY`.

It stands between two lines. On one side are the messages of `brant-msgs`, which go to the microcontroller, and on the
other MAVLink 2. So **MAVLink can do nothing that the line to the vehicle can't**: the vehicle decides, and this module
only translates. Nothing of it runs on the microcontroller, and a simulated vehicle looks the same to it as a real one.
It has no sockets, no clock and no heap, so whoever uses it brings the bytes and the time.

```rust
use brant::mavlink::{Adapter, Output, Reader, Settings, VehicleKind};
use brant_msgs::message::{CommanderStatus, Disarmed, NotReady, Obstacle, PositionSource, Status};
use brant_msgs::{FromVehicle, ToVehicle};
use strapdown::Micros;

let mut adapter = Adapter::new(Settings::new(VehicleKind::Multirotor))?;
let (mut to_vehicle, mut to_ground) = (Vec::new(), Vec::new());
let mut send = |output| match output {
    // `brant_msgs::write` turns it into bytes for the serial line.
    Output::Vehicle(message) => to_vehicle.push(message),
    // This goes into a UDP packet, for example.
    Output::Ground(frame) => to_ground.extend_from_slice(frame.as_bytes()),
    // A ground station wants to set a parameter. It comes only after `set_parameters`.
    Output::Parameter(_) => {}
};

// The vehicle says that it has no mission yet.
let status = Status {
    time_us: 5_000_000,
    commander: CommanderStatus::Disarmed(Disarmed {
        ready: Err(NotReady([Some(Obstacle::NoMission), None, None, None, None])),
        starts_from: Some(PositionSource::Gnss),
        noisy_imu: None,
        gave_up: None,
        failed: None,
    }),
};
let now = Micros(1_000);
adapter.hear_vehicle(now, &FromVehicle::Status(status), &mut send);
adapter.step(now, &mut send);
assert_eq!(to_vehicle, [ToVehicle::Heartbeat]);

// A ground station now finds a heartbeat of the vehicle, and more. Its own messages go the same way.
let mut reader = Reader::new();
let heard: Vec<_> = to_ground.iter().filter_map(|byte| reader.push(*byte)).collect();
assert!(heard.len() > 3 && heard.iter().all(|heard| heard.from.system == 1));
for heard in &heard {
    adapter.hear_ground(now, heard, &mut |_| {});
}
# Ok::<(), brant::mavlink::SettingsError>(())
```

## What it takes

| From the ground station | What becomes of it |
|---|---|
| A mission of take-offs, waypoints, loiters with a time, returns and landings, with heights above the start, or in the vehicle's local frame | The vehicle gets it, and the ground station hears whether it has it |
| Arm, disarm, return, land here, pause and continue, start of the mission, a change to Mission, Hold, Return or Land | The vehicle is asked, and its answer goes back |
| `REQUEST_MESSAGE` for what the adapter sends | It is sent |
| `TIMESYNC` | It gets the time of the vehicle's clock |
| `MANUAL_CONTROL`, the joystick of a ground station, while the vehicle is in Hold | The vehicle moves as it says, at `Settings::full_stick` with the stick all the way over |
| `SET_POSITION_TARGET_LOCAL_NED` with a velocity, alone or with a yaw rate, while the vehicle is in Hold | The vehicle moves like that |
| `ODOMETRY`, if `Settings::odometry` is set | The position, the velocity and the heading go to the vehicle, with their uncertainty |

**What isn't supported is refused, and never ignored.** A command gets `UNSUPPORTED`, a mission an answer with the item
that is wrong, a parameter `PARAM_ERROR`, and any other wish a text that a ground station shows. Each refusal that needs
an explanation comes with such a text.

Some things are left out on purpose:

- **Which source of positions leads can't be changed**, and no text or command says otherwise. Whoever has the link could
  switch GNSS off with that.
- Arming and disarming can't be forced, and there is no way to stop the motors in the air.
- There are no single targets to fly to.
- The adapter has no parameters of its own but `MAV_SYS_ID`, which can only be read, because ground stations wait for a
  list. A program gives it the settings that a ground station may see with `Adapter::set_parameters`. One that may be
  set comes out as an `Output::Parameter` while the vehicle is disarmed, and the program answers with
  `accept_parameter` or `refuse_parameter`. The adapter goes by what it heard last, so the program has to look again whether
  the vehicle is still disarmed. Nothing is asked for while the vehicle is armed or isn't heard.
- Heights above the sea or above the ground are refused in a mission, because Brant knows its height above the ellipsoid.

## What to know

- **MAVLink has no passwords.** Whoever can send to the adapter can command the vehicle. It doesn't check signatures.
- The vehicle appears as a generic autopilot (`MAV_AUTOPILOT_GENERIC`). A ground station then leaves out the buttons that
  it has for certain autopilots only.
- Heights above the sea are those above the ellipsoid, unless `Settings::geoid_height_m` says how far the two are apart.
- MAVLink says where a waypoint is on the Earth or in the local frame, and Brant wants to know how far that is from its start. The adapter works
  that out with the place where the vehicle stands, and again if it is moved. So a vehicle takes no mission before it
  knows where it is.
- **A vehicle in a local frame, such as in a room, takes missions only in `MAV_FRAME_LOCAL_NED`:** in metres from the origin of its frame,
  with `z` down. A ground station that plans on a map of the Earth, such as QGroundControl, can't write these, but it can still steer the
  vehicle. The vehicle appears with `LOCAL_POSITION_NED`, without a home, and without a height above the sea in `VFR_HUD`.
- **By hand, the vehicle still flies itself.** A stick is a speed over the ground, and not a thrust or a tilt. It holds its height and its
  place while the stick is in the middle, and its failsafes go on. It has to be in Hold first.
- **A joystick has to be heard all the time.** The vehicle holds its place half a second after the last message, so a program has to send
  one at least twice a second, and better ten times.
- In `MANUAL_CONTROL`, `z` is in the middle at 500, as QGroundControl sends it. A boat and a robot leave it out. An aircraft climbs with
  `x` pulled back, and turns with `y` or `r`. A multirotor climbs and sinks only once `z` has been in the middle, because a joystick that sends
  -1000 to 1000 rests at zero. An axis with MAVLink's 32767 isn't there.
- **A velocity in `LOCAL_NED` with a yaw rate goes round with the vehicle.** Each message is turned to where the nose points when it comes, and
  the vehicle keeps it along its nose until the next. So send such a velocity often, or in `BODY_FRD`.
- `ODOMETRY` counts from an origin that only the settings give: a place on the Earth, or `OdometryOrigin::Local` for the origin of a
  vehicle's own local frame. Its times have to be on the vehicle's clock, and the
  number of the source is the sender's component id.
- **A program that counts from where it was started sends `LOCAL_FLU`, or `LOCAL_FRD` if its z axis points down.** The adapter lines its
  frame up with `OdometrySettings::start`. Without one, or in flight, it takes where the vehicle believes to be. It does so again when
  `reset_counter` changes, and tells it in a text. Only the heading and the place are lined up, so the program has
  to know which way is down. If it doesn't, as without an IMU, set `OdometrySettings::is_level` to `false`: roll and pitch are lined up then, too. At most four such programs can be connected at a time.
- **The poses may be those of a sensor.** `OdometrySettings::sensor` says where it sits and how it is turned.
- **Many programs state no uncertainty, and hardly any says how far it has drifted.** `OdometrySettings::errors` says both. The drift grows with
  the way, and begins anew when the frame is lined up.
- A source that knows no height, such as a lidar that scans level, says so with an infinite variance along down, and still sends some number as `z`. That works only from
  the origin of a local frame. The vehicle then needs another sensor for its height, or it doesn't take off.

The message definitions are those of the [`mavlink`](https://crates.io/crates/mavlink) crate, which is under MIT or
Apache-2.0. MAVLink itself lets everybody use what is generated from its definitions under the MIT license.
