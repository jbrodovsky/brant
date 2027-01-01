# brant::doctor

Finds what is wrong with the navigation in a flight log of PX4, ArduPilot or Brant, and says how it knows.

This module is behind the feature `doctor` of [`brant`](../../README.md), and uses nothing of the autopilot. The command `brant doctor` is made of
it: [the guide](../../../../docs/guides/cli/doctor.md) shows what it finds and from which limits on.

```rust,no_run
let flight = brant::logs::read_flight("flight.ulg".as_ref())?;
let diagnosis = brant::doctor::diagnose(&flight);
println!("{}", brant::doctor::report::text(&diagnosis));
# Ok::<(), brant::logs::ReadError>(())
```

Each rule is a function from a `Flight` to an outcome: what it found, that nothing is wrong, or what the log lacks. To add
one, write that function in `src/rules/`, and give it a name in the list there. In the tests, a made-up flight has one thing
wrong for each rule. That rule has to find it, and the others have to stay quiet.
