# Changelog

All notable changes to Brant are documented in this file. Its crates, the program `brant` and the Python package `brant` share one
version.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and Brant adheres to
[Semantic Versioning](https://semver.org/spec/v2.0.0.html). Before 1.0, a minor version (0.x) may contain breaking changes.

## [Unreleased]

## [0.1.0] - 2027-01-01

The first release. Brant has flown in simulation only, never on a real vehicle.

### Added

- An autopilot for multirotors, fixed-wing aircraft, boats and robots on wheels, in `no_std` Rust without a heap: guidance,
  control, missions and failsafes, on the navigation of `strapdown`. The filter, the guidance law and the attitude controller can
  each be swapped in a config file, or for one of your own.
- `brant fly`, `brant drive` and `brant sail` run missions in the simulator, with wind, sensor errors and failures, and replay
  recordings.
- `brant doctor` says what is wrong with the navigation in a flight log of PX4, ArduPilot or Brant, and how far off it would have been
  without GNSS. `brant convert` turns such a log into MCAP or Parquet.
- Maps and SLAM from a 2D lidar, and driving to a goal around what is in the way, without ROS.
- Block diagrams as Rust code, with the `diagram!` macro.
- MAVLink, for QGroundControl and other ground stations.
- Drivers for lidars, a GNSS receiver, an IMU chip, motion capture and a robot base. So far they have read simulated devices only.
- A Python package that runs `brant` and gives its results as data frames.
- A starter project for a vehicle of your own, with builds for a desktop, a companion computer and an STM32H7.

[Unreleased]: https://github.com/jbrodovsky/brant/compare/v0.1.0...main
[0.1.0]: https://github.com/jbrodovsky/brant/releases/tag/v0.1.0
