# Driving scoreboard

How well does Brant bring a robot from room to room? Here its [`Guide` and `Job`](../concepts/room-routing.md) drive the same simulated robot
through the same rooms as [Nav2](https://nav2.org), the usual navigation of ROS 2, with boxes in the way that aren't on the map.

**Both arrive at every goal. Brant is there sooner, stops nearer to the goal and needs much less of the computer. Nav2 keeps farther away from
things on most drives.** That costs it some of the time.

## Entries

### What became of the goals

There are ten courses in the simulated office. Each has six boxes at random places and six goals, one in every room, in random order.

<!-- Arrivals begins: `just driving-scoreboard` writes it -->

|  | Brant | Nav2 |
| --- | ---: | ---: |
| Arrived | 60 | 60 |
| Gave up | 0 | 0 |
| Took longer than 3 minutes | 0 | 0 |
| Touched something | 0 | 0 |
| Not tried any more | 0 | 0 |

<!-- Arrivals ends -->

![Share of all goals that was reached within a time, for Brant and Nav2](../figures/driving-scoreboard.svg)

### How the drives went

These are only the drives to the goals at which both arrived.

<!-- Drives begins: `just driving-scoreboard` writes it -->

|  | Brant | Nav2 |
| --- | ---: | ---: |
| Time, median | 22.1 s | 29.5 s |
| Time, all together | 23.0 min | 30.4 min |
| Off the goal at the end, mean | 3.4 cm | 8.2 cm |
| Off the goal at the end, worst | 5.0 cm | 25.1 cm |
| Nearest to anything on a drive, median | 6.2 cm | 24.1 cm |
| Nearest to anything on all drives | 5.2 cm | 5.1 cm |

<!-- Drives ends -->

### What it takes

<!-- Costs begins: `just driving-scoreboard` writes it -->

|  | Brant | Nav2 |
| --- | ---: | ---: |
| Processor time for each second of driving | 0.06 s | 0.70 s |
| Memory: the most of each process, added up | 16 MB | 266 MB |

<!-- Costs ends -->

The processor time is that of all cores together. For Brant it is one program that finds the robot on the map, plans and steers. For
Nav2 it is all of its programs, with those that check speeds or wait for a dock and have nothing to do here. The simulator, and the script that
passes its messages on to ROS, don't count.

The memory is the peak of each process (`VmHWM` of Linux), added up over the processes, for the course with the most. Brant is one process, so that is its true peak. Nav2 is
several: their peaks come at different times, and libraries that they share count for each of them. So Nav2 needs less at any one time than the table
says. How much less wasn't measured.

### How they are compared

- **The robot** is round, 24 cm wide, and turns on the spot. Its lidar sends 360 beams ten times a second, sees 12 m far, and has 1 cm of noise. Its wheels
  drift. It is the robot of [Driving to a goal](../learn/rooms/driving.md).
- **Both get the same:** the scans, the way by the wheels, and a map of the office without the boxes. Both know where the robot starts, and find out
  from the lidar where it is after that. Neither knows what the simulator knows.
- **Every goal can be reached.** The boxes leave a way to each that is at least 44 cm wide.
- **Arrived** is what the program says. A goal counts as reached for both within 5 cm of where they think that they are, whichever way the robot points.
  Where it truly was then is in the second table.
- **A drive ends** when the program arrives or gives up, after three minutes, or when the robot touches something. A touch ends the whole course,
  also if the program says at that moment that it has arrived.
- **The simulator runs at the pace of a clock,** because Nav2 needs that. Both run alone on the computer, one after the other.
- **Brant preferred 25 cm to each side in these drives.** The default of `GuideConfig::margin` has been 50 cm since then, which [keeps the robot
  farther from things](../guides/cli/drive.md#tune-the-planner-the-mapping-and-the-localization). These numbers haven't been taken again.
- **Nav2 runs as a program of its own,** in ROS 2 Jazzy, with a script that passes on what the simulator and Nav2 say. It isn't a bridge
  between Brant and ROS 2: nothing of ROS is in Brant, and Brant doesn't need it.

### The settings

Both have the settings that they come with, except for what describes the robot and the goal:

| | Brant | Nav2 1.3 |
|---|---|---|
| Settings | `GuideConfig::new`, `Job::new`, `LocalizerConfig::default` | `nav2_params.yaml` of `nav2_bringup` |
| Size of the robot | 12 cm | `robot_radius` 0.12 |
| Fastest | 0.5 m/s and 1 rad/s | `vx_max` 0.5, `wz_max` 1.0, and the same in the `velocity_smoother` |
| Arrived within | 5 cm | `xy_goal_tolerance` 0.05 instead of 0.25 |
| Heading at the goal | none asked for | `yaw_goal_tolerance` of a full turn |
| Start | known to 10 cm and 3° | `set_initial_pose` |

Nav2 drives here with its planner on a grid (`NavfnPlanner`), its controller that tries random ways (`MPPIController`), and `amcl`. Somebody who tunes it for
this robot may get more out of it, and Brant isn't tuned for these courses, either.

### What Nav2 has and Brant doesn't

- **Obstacles in three dimensions:** its costmaps take depth cameras and 3D lidars. Brant's guide sees what one 2D lidar sees.
- **Robots that drive sideways,** with a choice of planners and controllers as plugins. Brant has one guide for robots that turn on the spot and
  [one for cars](../concepts/car-paths.md).
- **Behavior trees:** what the robot does when it is stuck can be changed in a file. A `Job` of Brant has a list of four attempts.
- **A graph of routes** with things to do along them.
- **Years on real robots,** and people who know it. Brant's driving has only been tried in simulation.

### Run it yourself

With Rust, [uv](https://docs.astral.sh/uv/), and ROS 2 with Nav2, one command drives all courses and writes this page:

```bash
git clone https://github.com/jbrodovsky/brant
cd brant
just driving-scoreboard
```

If ROS 2 isn't set up in that shell, say what starts a command in it: `just driving-scoreboard --ros "micromamba run -n ros"`. It takes about an
hour. Let the computer do nothing else meanwhile, or Nav2 drives worse. `--courses 2` tries it with less. For each course,
`target/scoreboard/rooms` then has the course, the way of the robot and Nav2's settings. The results differ a little from run to run, because
messages arrive at slightly different times.

## Limits

- **Everything is simulated,** in one office, with a robot, a lidar and boxes that are the same as in Brant's own tests. This may favour Brant.
- **Nothing moves** but the robot.
- **One run of each course.**
- **Brant's results are from its second run.** In the first one, it lost its place between two boxes on the tenth course and didn't reach any of the six goals there. That was
  a fault, and it is corrected since. On 120 other courses, which aren't in these tables, 4 went wrong because of it before, and none does now. Nav2 arrived everywhere at once, and its
  results are from the first run.

## Related pages

- [Driving to a goal](../learn/rooms/driving.md): drive the same robot yourself.
- [Room routing](../concepts/room-routing.md): how Brant finds its way.
- [Mapping scoreboard](mapping-scoreboard.md): the same for maps.
- [The generator](https://github.com/jbrodovsky/brant/tree/main/scoreboard): the scripts, the courses and the saved results.
