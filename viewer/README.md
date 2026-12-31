# brant-viewer

`brant-view` shows a flight of Brant in the [Rerun](https://rerun.io) viewer, recorded or while it is flown: the mode and
the failsafe, what the navigation can be trusted in, where the position comes from, and what was asked for against what was
flown.

```bash
uv tool install ./viewer
brant-view target/demo/multirotor/flight.mcap
```

[uv](https://docs.astral.sh/uv/) installs what it needs, the viewer included. The guide has [a page about it](../docs/guides/cli/view.md).

This is a Python package beside the Rust crates, and no crate depends on it. It adds one tab to
[strapdown's viewer](https://github.com/jbrodovsky/strapdown-rs/tree/main/viewer), which has the options and shows the
navigation. `flight.py` has a handler for each message of the autopilot, and is the place for more. `drive.py` shows the lidar
of a robot in its rooms, and `world.py` what is around the vehicle.

`just viewer` in the repository flies the two demos and drives through the office, and then checks the format, the lints, the licenses and the tests.

## License

Licensed under either the Apache License, Version 2.0 or the MIT license, at your option.
