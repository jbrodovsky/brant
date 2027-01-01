# Position sources and ranking

Brant does not presume GNSS, motion capture or any other position source. This page explains how Brant handles incoming
position messages, why only one source leads at a time, and how your ranking decides which source the autopilot trusts.

## Explanation

### What happens to a message

1. **Its time is checked.** It may be up to 1 s old. One from the future is refused, and so is one that is no newer than
   the last.
2. **It is moved to the present,** by what the estimator says of the motion since then.
3. **While a better source leads, it stays in reserve.** It is compared with the navigation, but not used.
4. **Otherwise it is used** if it fits what the estimator knows.

`Status::outside` says of each source whether it is in use or in reserve, or what is wrong and since when: silent, too
late, refused or rejected. `Status::position_source` says who leads, and `Status::gnss` whether GNSS is used. No failsafe
looks at that. They look at the navigation as a whole, so with a good source the vehicle can finish its mission, and
without one it [comes down](missions.md#failsafes) when its position is lost.

### Which source goes first

**The order is yours, and not a matter of who claims to be most accurate.** A receiver that is being deceived also says
that it is good. The stated uncertainty only decides whether a source is good enough to lead: 10 m or better.

- **Only one source leads.** An estimator that uses two can't tell which of them is wrong. A source that drifted by 0.3 m/s
  pulled a simulated x500 32 m away in two minutes, although its GNSS was good.
- **If it stops for 3 s, the next one leads.**
- **A source that contradicts a better one is doubted.** It can't take over until it fits the navigation again.
- **A new source has to fit once** before it can lead. So a wrong map doesn't pull the vehicle away.
- **A better source that comes back corrects the navigation,** also if a worse one has led it astray in the meantime.
  For GNSS, that is up to the estimator: an `Ins` finds back to it after a few fixes that don't fit.
- **A leader that jumps is rejected,** and after 5 s the next one leads.
- **A source that falls behind the IMU isn't used,** as lidar odometry does in a bare corridor. If it seems to slow down and the IMU has felt nothing of that, it stays out until it has its
  speed back. That lasts half a minute at most, because the IMU alone is soon worse. See
  [how far that gets a vehicle](../guides/extending/lidar-odometry.md#get-through-a-corridor).

An x500 flies along a line, and from 20 s on GNSS moves away to the side by 0.5 m/s. The other source is good to 2 m:

![The distance from the line over the time. With GNSS first it grows to 47 m, and with the other source first it stays below 3 m](../figures/ranking.svg)

Run the example from a source checkout of Brant:

```bash
cargo run --release -p brant-examples --example ranking
```

```text
The other source first:
   1.0 s: GNSS: in reserve
  32.0 s: GNSS: it doesn't fit the rest of the navigation
  34.0 s: GNSS: in reserve
  35.0 s: GNSS: it doesn't fit the rest of the navigation
GNSS first:
   1.0 s: GNSS: in use
the other source first: at most 2.5 m from the line
GNSS first: at most 46.8 m from the line
```

The ranking can be changed in flight. If something finds out that the receiver is being deceived, it can take GNSS out.
See [Sources of positions](../guides/extending/outside.md#set-the-source-ranking) to configure a ranking in code.

## Limits

!!! warning "The leader can lead the vehicle astray"
    These checks find what is implausible. They don't prove that a source is right. If the leader slowly goes wrong, the
    vehicle goes along with it: in simulation, an x500 followed one that drifted by 0.3 m/s for 30 m. And when the leader
    stops, a source that was doubted fits again once the navigation has become uncertain enough.

The ranking rules were tested in simulation only, with 20 flights of an x500 for each row. GNSS that is led astray moves
by 0.5 m/s and goes on saying that it is good:

| Order | What happens | Distance from its place |
|---|---|---|
| The source, GNSS | GNSS is led astray for 100 s | 3.0 m on average, 4.2 m at most |
| GNSS, the source | The same | 46 m on average, 48 m at most |
| The source, GNSS | The source is away for 60 s, while GNSS leads the vehicle 26 m astray | 1.4 m on average, 2.6 m at most, 30 s after it is back |
| GNSS, then only the source | GNSS leads the vehicle 26 m astray, and then the ranking is changed | 1.2 m on average, 2.2 m at most, 30 s later |
| The source, GNSS | The source is 100 m off from the start | 2.1 m on average, 2.2 m at most |
| The source, GNSS | The source jumps by 100 m while it leads | 3.8 m on average, 8.0 m at most |

## Related pages

- [Sources of positions](../guides/extending/outside.md): send external positions, set a ranking and arm without GNSS.
- [When a part fails](failures.md): how Brant continues the loop and reports failed sensors.
- [Design decisions](design.md): why only one source leads and why you rank sources yourself.
