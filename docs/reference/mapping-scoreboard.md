# Mapping scoreboard

How good are the maps that Brant makes from a 2D lidar? Here its [`Mapper`](../concepts/mapping.md) gets the same recordings of a real
robot as [slam_toolbox](https://github.com/SteveMacenski/slam_toolbox), the usual mapping program of ROS 2, and both are compared with
where the robot really was.

## Entries

### How far off each is

Each number is the RMS of the distance to the published places in centimetres, with the largest distance in brackets. The better one is in bold.
**On the way** is where each program had the robot at each scan, by what it knew then: a robot drives by that. **At the end** is the
whole way after the last correction: the map is made from that.

**slam_toolbox is better on most of them, and Brant loses its way on two.** Where people walk beside the robot, they drag Brant's map along.

<!-- Errors begins: `just mapping-scoreboard` writes it -->

| Recording | Way | Wheels alone | On the way: Brant | slam_toolbox | At the end: Brant | slam_toolbox |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `2012-01-25-12-14-25-part1` | 348 m | 789 | 26 (87) | **12** (27) | 19 (45) | **10** (29) |
| `2012-01-25-12-33-29-part1` | 239 m | 432 | 189 (466) | **21** (61) | 188 (460) | **11** (27) |
| `2012-01-27-07-37-01-part1` | 46 m | 40 | 16 (28) | **10** (18) | 16 (28) | **10** (18) |
| `2012-01-27-07-37-01-part3` | 47 m | 54 | 6 (21) | **3** (9) | 6 (20) | **3** (8) |
| `2012-04-02-10-54-41-part1` | 607 m | 3169 | 240 (665) | **21** (58) | 227 (625) | **14** (29) |
| `2012-04-06-11-15-29-part1` | 203 m | 964 | 27 (63) | **19** (55) | 28 (66) | **19** (55) |
| `2012-04-06-11-28-12-part1` | 594 m | 2259 | **29** (83) | 47 (125) | **15** (58) | 16 (45) |

Of the times that count in a recording, the finished way covers these parts: that of Brant 97.1 to 100.0% and that of slam_toolbox 96.9 to 99.7%.

<!-- Errors ends -->

![RMS error of the finished way on each recording, for Brant and slam_toolbox](../figures/mapping-scoreboard.svg)

### What it takes

The recordings play for as long as they lasted. The time is that of all processor cores together, and the memory is the most at one time.

<!-- Costs begins: `just mapping-scoreboard` writes it -->

| Recording | Lasts | Processor time: Brant | slam_toolbox | Memory: Brant | slam_toolbox |
| --- | ---: | ---: | ---: | ---: | ---: |
| `2012-01-25-12-14-25-part1` | 19 min | 113 s | 78 s | 175 MB | 203 MB |
| `2012-01-25-12-33-29-part1` | 13 min | 61 s | 51 s | 128 MB | 163 MB |
| `2012-01-27-07-37-01-part1` | 2 min | 6 s | 8 s | 39 MB | 89 MB |
| `2012-01-27-07-37-01-part3` | 1 min | 5 s | 6 s | 39 MB | 87 MB |
| `2012-04-02-10-54-41-part1` | 23 min | 251 s | 116 s | 270 MB | 235 MB |
| `2012-04-06-11-15-29-part1` | 10 min | 44 s | 43 s | 100 MB | 145 MB |
| `2012-04-06-11-28-12-part1` | 23 min | 230 s | 124 s | 256 MB | 235 MB |

<!-- Costs ends -->

These two aren't quite alike. slam_toolbox also receives the messages and publishes its map every 5 s, as it does on a robot. Brant reads the
recording from a text file, which counts here, and draws its map once at the end.

### The recordings

They are from the [MIT Stata Center Data Set](https://projects.csail.mit.edu/stata/): a PR2 robot drives through a floor of an office
building, with people around. Its lidar, a Hokuyo UTM-30LX, sees 30 m far and sends 20 scans each second. The wheels
drift by metres.

- **Which ones:** those of the six shortest bags with published places. One of these has two parts, so there are seven.
- **The places** are the data set's own. Its authors laid each scan over the floor plans of the building, and aimed at 2 to 3 cm. So they come from the
  same lidar, but not from a map made while driving.
- **Where the places are wrong, nothing counts.** Here and there they slide along a corridor and jump back by up to 1.5 m, faster than the robot can
  drive. The wheels are good to a few centimetres over 2 s. Where the two differ by more than 10 cm in that time, the 5 s before and after are left out,
  for both programs. That is 5% of two recordings, 1% of a third, and nothing of the others.
- **One clock was wrong.** On January 25, the clock of the lidar was 82 s behind that of the wheels. The data set's page warns of such errors. This one
  is measured and corrected.

### How they are compared

- **Both get the same:** every scan, and the poses of the wheels. slam_toolbox gets these 100 times a second, as on the robot, and both know where the lidar is on
  the robot.
- **Both have the settings that they come with.** For slam_toolbox 2.8.5 these are `mapper_params_online_sync.yaml`, with which it leaves out no scan.
- **Both are scored alike.** The way is laid over the published one as well as possible, turned and moved but not stretched. On the way, that is
  at each scan.
- **At the end, both are scored at the same times:** those of the published places that both ways cover. A finished way has only a place every half metre with Brant and
  every metre with slam_toolbox, and it ends at the last of them. In between, the robot goes as its wheels say, turned and moved so that it comes to both places. That is off by 0.5 to 2 cm (RMS) of its own:
  so far off is the published way itself if only those places of it are kept.
- **slam_toolbox runs as a program of its own,** in ROS 2 Jazzy. It is under the LGPL. Nothing of it or of ROS is in Brant, and Brant doesn't need either.

### Run it yourself

With Rust, [uv](https://docs.astral.sh/uv/), and ROS 2 with slam_toolbox, one command downloads the recordings, runs both programs and writes this page:

```bash
git clone https://github.com/jbrodovsky/brant
cd brant
just mapping-scoreboard
```

If ROS 2 isn't set up in that shell, say what starts a command in it: `just mapping-scoreboard --ros "micromamba run -n ros"`. The bags are 7 to 50 GB
each, but mostly pictures. Only the odometry is read out of them, so it downloads less than 1 GB. All in all it takes about three hours, because slam_toolbox gets the recordings at their
own pace. Brant's numbers are the same each time. Those of slam_toolbox differ a little, because its messages arrive at slightly different times.

### Credits

The recordings are by Maurice Fallon, Hordur Johannsson, Michael Kaess and John Leonard, under
[CC BY 3.0](https://creativecommons.org/licenses/by/3.0/): *The MIT Stata Center Dataset*, International Journal of Robotics Research 32(14), 2013.
They are downloaded and not copied here.

## Limits

- **One building and one robot.** All seven are of the same floor, with the same good lidar. A small robot with a lidar for 100 dollars may do differently.
- **Only the way is scored.** Whether the walls on the map are sharp follows from it, but isn't measured.
- **One run each.**

## Related pages

- [Mapping](../concepts/mapping.md): how `Mapper` works.
- [Mapping an unknown building](../learn/rooms/slam.md): try it on a simulated floor.
- [Scoreboard](scoreboard.md): the same for navigation in the air.
- [The generator](https://github.com/jbrodovsky/brant/tree/main/scoreboard): the scripts, the list of recordings and the saved scores.
