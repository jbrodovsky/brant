# How path following works

A path law answers one question: with the vehicle at a cross-track distance $e$ beside its path, which course brings it
back? Choosing the right law matters most for vehicles that steer by course alone, such as fixed-wing aircraft and boats.

## Explanation

### Line-of-sight steering

The simplest path law aims at a point on the path a lookahead distance $\Delta$ ahead (line of sight):

$$
\chi = \chi_{\text{path}} - \arctan\frac{e}{\Delta} .
$$

Far from the path the vehicle flies straight toward it, and close by it turns in gently. A shorter $\Delta$ returns to
the path sooner, at the cost of swinging across it if the vehicle cannot turn fast enough.

### Course laws in Brant

Brant uses the guidance laws from `orientate`, whose guide explains each law in detail:

| Law | Tradeoff |
|---|---|
| [`LineOfSight`](https://jbrodovsky.github.io/orientate/guidance/los/) | aims a fixed distance ahead; simple and predictable |
| [`IntegralLineOfSight`](https://jbrodovsky.github.io/orientate/guidance/ilos/) | adds an integral term to remove a steady crosswind or current offset over time |
| [`VectorField`](https://jbrodovsky.github.io/orientate/guidance/vector-field/) | assigns a target course to every point around the path |
| [`PurePursuit`](https://jbrodovsky.github.io/orientate/guidance/pure-pursuit/) | steers by turn rate alone, and leaves a steady offset in wind or current |

### Horizontal path law vs. height and vehicle type

A `PathFollower` separates horizontal steering from vertical progress: the `CourseLaw` computes the course seen from
above, while the follower adds the height along the `Leg` and tracks how much distance remains.

The choice of `CourseLaw` matters most for a fixed-wing aircraft (or a boat in a current), which reaches its leg by its
course alone. A multirotor holds its leg with its position controller, so the choice of course law changes little there.

## Limits

- `PathFollower` checks leg geometry against the vehicle's still-air turn capability, not the wind. In a wind of a quarter
  of its airspeed, a fixed-wing aircraft needs 1.6 times its still-air turn radius.
- `PurePursuit` does not remove a steady cross-track offset under constant wind or current.

## Related pages

- [Path following](../learn/flight/paths.md): follow lines and orbits with `PathFollower`.
- [How a fixed-wing aircraft flies](fixed-wing.md): how course commands turn into bank angle.
- [Flight settings](../reference/flight-settings.md): path-law and preset vehicle settings.
- [Parts of your own](../guides/extending/parts.md): implement a custom `CourseLaw`.
