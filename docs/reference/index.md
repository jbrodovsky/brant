# Reference

Look up a declaration or compare recorded results here. Reference pages give the details needed while working; the
[Guides](../guides/index.md) explain how to perform a task, and [Learn](../learn/index.md) provides a first exercise.

- [Command-line interface](cli.md): generated `--help` text for every `brant` subcommand.
- Configuration files: [flight](config-fly.md), [drive](config-drive.md), [sail](config-sail.md),
  [flight route](config-plan.md), [mission](config-mission.md) and [surroundings](config-surroundings.md) keys, units, defaults
  and JSON schemas.
- [Flight settings](flight-settings.md): preset vehicles, autopilot and commander settings, and manoeuvre thresholds.
- [What a log says about the world](world-records.md): the records of walls, fences, missions, water and maps for programs that draw them.
- [What a log says about the control loops](signals.md): how each loop is wired and what is on its wires, for programs that draw them.
- [Block diagram reference](diagrams.md): declarations, elementary blocks and compiler diagnostics.
- [Scoreboard](scoreboard.md): navigation comparisons on public logs, with methodology and limits.
- [Mapping scoreboard](mapping-scoreboard.md): Brant's maps and those of slam_toolbox, from the same public recordings.
- [Driving scoreboard](driving-scoreboard.md): Brant and Nav2 drive the same simulated robot from room to room.
- [Rust API source](https://github.com/jbrodovsky/brant/tree/main/crates): crate interfaces and their documentation.
  For the API of your checkout, `just rustdoc` builds the local rustdoc pages under `target/doc/`.
