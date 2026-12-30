# Scoreboard

How well does Brant know where it is, compared with PX4 and [ArduPilot](#rovers-and-boats-with-ardupilot-too)? Brant's and PX4's
navigation filters run on the same public flight logs, with the same
sensors: Brant's, which is [strapdown](https://github.com/jbrodovsky/strapdown-rs/tree/v2)'s EKF, and EKF2 from PX4 1.18.0.

## Entries

### Who does better

Each number counts flights: **Brant better : EKF2 better : a tie**, which is a difference of under 2%. The percentage is how much
smaller or larger Brant's error typically is.

<!-- Summary begins: `just scoreboard` writes it -->

|  | 19 flights | Brant's error against EKF2's | all 26 |
| --- | ---: | ---: | ---: |
| all sensors, every fix | 12 : 4 : 3 | -5% | 19 : 4 : 3 |
| all sensors, 60 s without GNSS | 14 : 5 : 0 | -19% | 21 : 5 : 0 |
| no magnetometer, every fix | 12 : 4 : 3 | -5% | 19 : 4 : 3 |
| no magnetometer, 60 s without GNSS | 14 : 4 : 1 | -22% | 21 : 4 : 1 |
| noisy IMU, every fix | 12 : 4 : 3 | -5% | 18 : 4 : 4 |
| noisy IMU, 60 s without GNSS | 13 : 6 : 0 | -28% | 20 : 6 : 0 |
| late GNSS, every fix | 18 : 0 : 1 | -13% | 25 : 0 : 1 |
| late GNSS, 60 s without GNSS | 14 : 5 : 0 | -34% | 21 : 5 : 0 |

<!-- Summary ends -->

- **Every fix:** both filters get everything, and each says where the next fix will be before it gets it. The score is the RMS of the
  horizontal distance.
- **60 s without GNSS:** the fixes are withheld for 60 s of every 180 s. The score is the median distance from them.
- **No magnetometer:** its data are left out.
- **Noisy IMU:** it gets ten times the noise of a typical consumer IMU, and a constant bias, on top of its own errors. Neither filter is told.
- **Late GNSS:** each fix arrives 0.3 s after it was measured. Both filters are told so.

**The first column is the fairer one.** The logs of the other flights have holes in the IMU data, which EKF2 copes badly with here.
In the vehicle it didn't have those holes.

### Against a track of its own

On most logs, the only reference is the receiver that the filters listen to. Two flights of a fixed-wing drone, published by EPFL,
have a track that is good to centimetres. The filters get fixes that are calculated from the raw GPS data, and no other sensor
but the IMU. The errors are in metres, and those without GNSS are from 60 s of every 180 s.

<!-- Track begins: `just scoreboard` writes it -->

|  | With fixes: Brant | EKF2 | Without, median: Brant | EKF2 | Without, RMS: Brant | EKF2 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| [flight 6](https://zenodo.org/records/4705381) | 1.44 | 1.47 | 8.18 | **7.86** | **25.67** | 73.29 |
| [flight 8](https://zenodo.org/records/4476489) | 1.24 | 1.24 | **8.60** | 10.57 | **28.86** | 65.77 |

<!-- Track ends -->

With fixes, both are as good as the fixes themselves, which are off by over a metre for minutes at a time.

### Each flight

The errors are in metres, with every sensor. The better one is in bold.

<!-- Flights begins: `just scoreboard` writes it -->

| Log | Vehicle | PX4 | Every fix: Brant | EKF2 | Without GNSS: Brant | EKF2 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `234e1278-42c5-41dc-9437-842bcce0882a` | Fixed Wing | v1.17.0 | 0.47 | 0.47 | **14.73** | 17.44 |
| `58fb93d1-3cda-4e11-b171-26be2705ba7a` | Fixed Wing | v1.14.4 | 0.22 | **0.17** | **13.41** | 16.65 |
| `a3171008-e747-4e7e-b97e-30564849729b` (2 holes) | Fixed Wing | v1.16.0 | **0.34** | 4.43 | **10.59** | 23.49 |
| `a97a6b28-c724-444d-812b-db3cd9755bd6` | Fixed Wing | v1.14.3 | **0.79** | 0.88 | **5.73** | 14.84 |
| `e4717cd2-2c99-4675-8710-118050a56a87` (4 holes) | Fixed Wing | v1.14.3 | **0.35** | 25.62 | **18.60** | 390.25 |
| `f19045fe-a459-44c7-b81b-586b33053289` | Fixed Wing | v1.17.0 | **0.11** | 0.18 | 15.31 | **14.12** |
| `ae8fde9e-e248-4512-8ce7-b7fc7879f9e2` | Ground Rover | v1.17.0 | **0.31** | 0.35 | **1.80** | 2.13 |
| `bd2d8eb8-ebff-46e5-83ca-a2d79532314a` | Ground Rover | v1.17.0 | **0.09** | 0.10 | 2.58 | **2.05** |
| `011e216e-9e22-4ee4-acaa-3c87ac2acc34` (76 holes) | Hexarotor | v1.16.0 | **0.10** | 0.28 | **21.38** | 26.76 |
| `2ba88f0a-8f73-4dbd-89ef-e1bab4960d50` | Hexarotor | v1.16.1 | **0.66** | 0.70 | **14.85** | 20.47 |
| `4d909281-946d-4eda-9176-b315b6da8617` | Hexarotor | v1.14.0 | 0.39 | **0.30** | **52.22** | 277.58 |
| `1ca6b209-ff8f-423e-91b3-9906be859e0f` | Normal helicopter with tail rotor | v1.14.0 | 0.30 | 0.30 | **3.21** | 25.20 |
| `31579e47-bd19-482b-9d5f-29be64f004b6` (5 holes) | Octorotor | v1.16.2 | **0.06** | 0.06 | **10.42** | 12.57 |
| `d76b1023-4d0c-42b5-bab7-44c878c38c27` | Octorotor | v1.15.4 | 0.09 | 0.09 | **17.51** | 19.19 |
| `3ea6a972-3a8e-45be-b6db-805beb3a284a` | Quad-rotor VTOL (Tailsitter) | v1.17.0 | **0.30** | 0.31 | 18.65 | **12.15** |
| `099f8c1a-64c0-41a2-8b88-2dfbacf81fbd` | Quadrotor | v1.14.0 | 0.13 | **0.12** | **2.98** | 9.21 |
| `30d3f845-554f-4aef-9ec9-33de0c47d386` (3 holes) | Quadrotor | v1.15.0 | **0.97** | 1.00 | **2.49** | 6.77 |
| `4de93a35-0dc7-43bd-8915-258d6ab76f8f` (136 holes) | Quadrotor | v1.15.4 | **27.11** | 42.98 | **27.37** | 49.59 |
| `55d080d6-4628-482c-ad6f-94564fdb5def` | Quadrotor | v1.15.1 | **0.35** | 0.40 | **11.57** | 14.33 |
| `c5f5c0ea-cc81-4521-b126-17dc955a7525` | Quadrotor | v1.15.4 | **0.08** | 0.27 | **4.62** | 6.21 |
| `f30ea392-81dd-45c3-adaf-48c6ab5557c8` | Quadrotor | v1.15.4 | 0.14 | **0.14** | 268.21 | **180.41** |
| `95f74c9e-1c2b-42e5-93b0-f41eecd0f1d3` | Surface Vessel, Boat, Ship | v1.15.0 | **0.23** | 0.26 | **20.95** | 32.38 |
| `5d529411-f445-4287-b6e7-43170575ed90` | VTOL Standard | v1.16.0 | **0.08** | 0.09 | **7.75** | 22.71 |
| `5e9d4b5a-1a47-4045-b323-49562dc67b92` | VTOL Standard | v1.15.2 | **0.09** | 0.10 | **9.54** | 10.65 |
| `bd503a73-cdb0-42af-bb51-59bc5924b2ea` (8 holes) | VTOL Standard | v1.15.1 | **0.13** | 0.15 | **36.48** | 52.82 |
| `ef76c7fb-fc7a-4541-be33-58a456fa976d` | VTOL Standard | v1.16.0 | **0.40** | 0.53 | 30.02 | **12.70** |

<!-- Flights ends -->

### Rovers and boats, with ArduPilot, too

ArduPilot's navigation filter is EKF3. ArduPilot runs as a program of its own (Rover 4.6.3, in its simulator), and only its logs are compared.
There are two kinds of drives:

- **Simulated:** ArduPilot's simulator drives a rover at up to 8 m/s and a boat at up to 6 m/s for 14 minutes each, with errors in the IMU
  and in GNSS. All three filters are compared with where the vehicle really was.
- **Real:** the public logs of rovers and boats that are long enough and don't stand all the time. ArduPilot gets the recorded data through its
  interface for simulators, without GNSS at the same times as the others. The reference is the vehicle's own receiver.

All filters have an IMU, GNSS, a magnetometer and a barometer, and no wheel speeds. GNSS is off for 60 s of every 180 s, and the errors are
from that time. As above, each number counts drives: **Brant better : the other better : a tie**.

<!-- Ground begins: `just scoreboard` writes it -->

|  | against EKF2, median | against EKF2, RMS | against ArduPilot, median | against ArduPilot, RMS |
| --- | ---: | ---: | ---: | ---: |
| 12 simulated rovers | 7 : 4 : 1 | 11 : 1 : 0 | 12 : 0 : 0 | 12 : 0 : 0 |
| 12 simulated boats | 12 : 0 : 0 | 12 : 0 : 0 | 11 : 0 : 1 | 12 : 0 : 0 |
| 4 real rovers | 1 : 3 : 0 | 2 : 2 : 0 | 1 : 3 : 0 | 2 : 2 : 0 |
| 1 real boat | 1 : 0 : 0 | 1 : 0 : 0 | 0 : 1 : 0 | 0 : 1 : 0 |

<!-- Ground ends -->

The errors, in metres:

<!-- Drives begins: `just scoreboard` writes it -->

|  | Median: Brant | EKF2 | ArduPilot | RMS: Brant | EKF2 | ArduPilot |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| simulated rovers, the middle one of 12 | 10.80 | 11.43 | 32.11 | 24.69 | 37.70 | 59.69 |
| simulated boats, the middle one of 12 | 6.73 | 17.41 | 14.52 | 15.32 | 41.06 | 39.70 |
| rover `047d3529-bfd0-44f1-90e6-0b792b896372` | 10.06 | 7.03 | 13.26 | 12.43 | 30.39 | 14.60 |
| rover `ae8fde9e-e248-4512-8ce7-b7fc7879f9e2` | 2.51 | 2.13 | 2.32 | 4.54 | 13.12 | 2.16 |
| rover `bd2d8eb8-ebff-46e5-83ca-a2d79532314a` | 2.14 | 2.05 | 0.59 | 13.68 | 12.27 | 29.36 |
| rover `f33a76e0-7774-4c4d-9dbb-bffac8fcda98` | 2.04 | 2.25 | 0.64 | 3.14 | 3.03 | 0.63 |
| boat `95f74c9e-1c2b-42e5-93b0-f41eecd0f1d3` | 25.97 | 32.38 | 23.31 | 47.18 | 54.26 | 37.13 |

<!-- Drives ends -->

- **Brant is told that a rover and a boat move along their nose,** with the setting
  [`moves_nose_first`](https://github.com/jbrodovsky/strapdown-rs/blob/v2/docs/navigation/outages.md#rovers-and-boats). It then learns with fixes how
  much the vehicle accelerates, and in a turn it learns its speed from the force. EKF2 has no such setting.
- **It lost to EKF2 without that.** With its settings for aircraft, it was 0 : 12 on twelve earlier rovers by RMS, and 4 : 8 on these. The
  setting was made because of those earlier drives. These here were recorded after it was settled.
- **The simulator flatters the setting,** because its vehicles hardly slip sideways: 4 cm/s, as an RMS. Of the five real
  drives, it makes two better by RMS and two worse. The boat gets the worst of it, with 47 m instead of 36 m.
  On 25 private drives with a phone in a car, it took off only 4 %. There, strapdown's plain defaults were
  [the better choice](https://github.com/jbrodovsky/strapdown-rs/pull/594), with half the error of EKF2.
- **ArduPilot does best where a rover stands still.** While GNSS was off, `ae8fde9e` and `f33a76e0` moved by 3 m and 1 m at most. ArduPilot's
  estimate then stays where it is, while the other two drift. Brant can recognise a standstill, but that is off here, as in the air.
- **With fixes, all three are alike:** the middle ones of the simulated drives are within 0.1 m of each other.
- **ArduPilot counts with the position that it steers by.** Some 15 s after the last fix, EKF3 stops and ArduPilot goes on with a simpler
  estimate. EKF3 alone would be hundreds of metres off on the simulated drives.
- **There are few real drives,** and they show little by themselves: most public logs of rovers hardly move. Three of the five are in the
  flights above, too, and all five had been seen when the setting was made.
- **The rest is as above** for Brant and EKF2. ArduPilot has its defaults for a rover and a boat, but
  with one IMU and without the low-pass filters on it, so that it gets the same data as the others.

`just scoreboard` doesn't make these drives again, because it would need ArduPilot. It only writes the tables from
[the scores](https://github.com/jbrodovsky/brant/blob/main/scoreboard/results/ground.json).

### Long flights

What PX4 logged of its own position, on public logs of real vehicles with PX4 1.14 to 1.18, one for each vehicle.

<!-- Endurance begins: `just scoreboard` writes it -->

| Median, or number of flights | over an hour | shorter |
| --- | ---: | ---: |
| hours in the air | 61 | 33 |
| distance of PX4 from the fixes, first quarter | 0.91 m | 0.38 m |
| the same, last quarter | 0.86 m | 0.29 m |
| flights with a switch between filters | 10 of 51 | 19 of 113 |
| switches in 10 hours | 18.7 | 46.5 |
| flights on which the origin moved | 8 of 51 | 13 of 113 |
| flights with a reset of the position | 23 of 51 | 31 of 113 |
| flights that were ever over 20 m off | 6 of 51 | 7 of 113 |

<!-- Endurance ends -->

**Time by itself does no harm:** PX4 is as close to the fixes at the end of a flight as at its beginning. The two farthest off, by 14.5 km and
by 1.2 km, had a receiver that gave wrong positions or few satellites. The third, by 1 km, lost its fixes 14 times, for up to 2 minutes,
while the receiver reported jamming.

Both filters also ran on 45 of the long flights, without GNSS for 60 s of every 180 s. The median over the flights, in metres:

| Quarter of the flight | 1st | 2nd | 3rd | 4th |
| --- | ---: | ---: | ---: | ---: |
| Brant | 10.9 | 10.3 | 10.7 | 9.4 |
| EKF2 | 17.6 | 13.8 | 15.9 | 12.6 |

This table was made once, on 2026-12-26, before the last change to Brant's filter. `just scoreboard` doesn't make it again.

### What a flat map costs

EKF2 has kept latitude, longitude and height since PX4 1.16. But PX4 still publishes a local position, on a flat map around an origin, and
much of its control uses that. The map takes the Earth to be a sphere, so distances on it are off by up to 0.6%. On the same logs:

<!-- Local frame begins: `just scoreboard` writes it -->

| Farthest from the origin | Flights | Error of the map, median | largest |
| --- | ---: | ---: | ---: |
| 0 to 1 km | 121 | 0.2 m | 3.3 m |
| 1 to 5 km | 24 | 3.6 m | 14.1 m |
| 5 to 20 km | 15 | 18.9 m | 55.6 m |
| over 20 km | 3 | 109.2 m | 117.1 m |

The origin moved on 21 of 164 flights, by 0.1 m at most.

<!-- Local frame ends -->

Brant navigates in an Earth-fixed frame. A mission's path is on a plane that touches the Earth where the flight starts, and that never moves in
flight. Each waypoint is put on it exactly, from the ellipsoid. Distances on it are off by about 0.5 m at 50 km.

### How it is compared

- **The flights** are picked by a script, by what is in the log and never by how a filter does on it: real vehicles, in the order of a hash
  of the log's id, at most one flight per vehicle, and a fixed number of each kind.
- **Settings were chosen on other flights.** The 41 flights that Brant's settings were tried on are marked `tune` in the
  [list](https://github.com/jbrodovsky/brant/blob/main/scoreboard/flights.csv), and don't count here.
- **These flights were scored before,** and Brant's filter was changed three times since. The first change came from the EPFL flights. The second
  corrects a mistake that showed on these very flights with the noisy IMU, where it was 7 : 12 without GNSS. It was found and tried on others. The third
  corrects two mistakes that a review of the code found, and changes none of the counts.
  So the first run is the strictest test: with every fix 19 : 4 : 3 on all flights and 12 : 4 : 3 on those without holes, and without GNSS
  18 : 8 and 13 : 6.
- **Each filter has one set of settings for all flights.** EKF2 has PX4's defaults, and Brant those that its guide recommends for an
  aircraft. Neither gets what the vehicle's owner had set.
- **EKF2 is checked against the vehicle.** Run here with every sensor, its position is within 0.5 m of what it was in flight, as the median
  over the flight, on 34 of 36 logs.
- **EKF2 has one correction:** the radius of the Earth along a meridian, which PX4 fixed after 1.18.0.
- **Both start alike:** at the position, velocity and attitude that the log has before the first take-off. The first two minutes don't count.

### Run it yourself

With Rust, a C++ compiler, CMake and [uv](https://docs.astral.sh/uv/), one command downloads the flights, builds and runs both filters, and
writes the tables of this page:

```bash
git clone https://github.com/jbrodovsky/brant
cd brant
just scoreboard
```

It needs about 6 GB. The numbers are the same each time on one computer. On another kind of processor the last digits can differ.

To add a flight, or if a setting of EKF2 isn't fair, [open an issue](https://github.com/jbrodovsky/brant/issues).

### Credits

- The flight logs are from [PX4's Flight Review](https://review.px4.io), where their owners published them under
  [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). They were converted for this.
- The flights with a track are by Jan Skaloud, Davide Antonio Cucci and Kenneth Joseph Paul, under the same license. The fixes were calculated from their raw data.
- EKF2 is part of [PX4](https://px4.io), under the BSD 3-Clause License, and runs through the
  [`ekf2`](https://crates.io/crates/ekf2) crate.

<!-- Revision begins: `just scoreboard` writes it -->

strapdown at [`ef851c646a66`](https://github.com/jbrodovsky/strapdown-rs/tree/ef851c646a6656e965ca59d0cd5efda02e85f069).

<!-- Revision ends -->

## Limits

- **What this comparison doesn't show:** how the whole autopilots fly, what several IMUs or receivers together are good
  for, and how PX4 does with settings made for the vehicle.
- **IMU holes in recorded logs:** seven of the 26 public flights have holes in the recorded IMU data, which EKF2 handles
  poorly in offline replay even though it did not have those holes in flight; the 19-flight column is the fairer comparison.
- **Small real ground-vehicle sample:** only four real rovers and one real boat are included, and all five had been seen
  when `moves_nose_first` was chosen. The simulated rover and boat drives flatter that setting because the simulator has
  very little lateral slip.
- **Re-runs and hardware differences:** `just scoreboard` does not re-run the ArduPilot drives or the 45-flight endurance
  outage table. Re-runs on the same machine reproduce the same numbers, while the last digits can differ on another
  processor architecture.

## Related pages

- [Measure drift without GNSS](../guides/cli/doctor.md#measure-drift-without-gnss) on a log of your own.
- [Compare filters on a recording](../guides/cli/doctor.md#compare-filters-on-a-recording).
- [Doctor](../guides/cli/doctor.md): diagnose navigation problems in PX4, ArduPilot and Brant logs.
- [Frames and units](../concepts/frames-and-units.md): how Brant's Earth-fixed frame and local tangent plane work.
- [Scoreboard generator](https://github.com/jbrodovsky/brant/tree/main/scoreboard): the scripts, flight list and saved scores that build these tables.
