# Check and view block diagrams

Inspect every `diagram!` in a Rust source file without compiling it, either live in a local browser window or once from a
script.

## Before you start

Install `brant` by following [Getting started](../../learn/getting-started.md#install) and have a Rust file containing one or
more [block diagrams](../../learn/diagrams/index.md).

## Steps

### Watch in a browser while editing

Start the local viewer on your Rust file with `--watch`:

```bash
brant diagram my_controller.rs --watch
```

Your browser opens with a drawing of each `diagram!` and updates whenever you save. While a line is half-written, the last
valid drawing stays visible (faded). Press `Ctrl-C` in the terminal to stop. The page needs no network and binds only
locally.

### In a script

Omit `--watch` to check the file once and print diagnostics to the terminal:

```bash
brant diagram my_controller.rs
```

| Exit code | Meaning |
|---|---|
| `0` | No mistakes (there may still be questions) |
| `1` | At least one mistake, or the file could not be read |
| `2` | Invalid arguments |

See the [command-line reference](../../reference/cli.md#brant-diagram) for all options (`--port`, `--no-open` and
`--watch`).

### From another program

With `--json`, `brant diagram` prints what it found as data, for an editor or a check of your own:

```bash
brant diagram my_controller.rs --json
```

Each entry of `diagrams` has its `name`, `line`, `problems` and the picture as a [Mermaid](https://mermaid.js.org) flowchart.
A problem has its line and column, and for a loop the names `around` it.
Its `parts` say where the `rates`, `nodes` and `wires` stand in the file, so that a program can change one and leave the rest
as it is:

```json
{ "name": "gain", "kind": "block", "detail": "Gain<f64>", "rate": "slow", "ports": [""],
  "place": { "start": 412, "end": 443 }, "name_place": { "start": 418, "end": 422 } }
```

A place counts the bytes from the start of the file, and `end` is the first byte after the part. `ports` has the names at
which a wire can end: an empty name is the whole input, and `null` says that only the compiler knows them. `parts` is `null`
while the text between the braces can't be read. `library` lists blocks of `brant::blocks` that a diagram could have, too.

## Check the result

Mistakes (which will not compile) are drawn in red and listed with line and column numbers; questions (such as unused
outputs, which may be intentional) appear in orange:

![The page: a loop of three blocks is red, and the list says which wires are wrong and in which line](../../figures/diagram_viewer.png)

In script mode, the terminal lists each diagram and its findings:

```text
SpeedControl, line 17: 1 mistake
  my_controller.rs:41:33: mistake: `last_limited` runs every 1 and `speed_loop` every 20 steps, so write `last_limited -> sample -> speed_loop`
TestBench, line 53: no mistakes in the wires
```

Checks include:

| Kind | Example |
|---|---|
| Mistake: wrong name | ``nothing in this diagram has the name `eror` `` |
| Mistake: open port | ``no wire ends at `error.minus` `` |
| Mistake: loop without a `state` | `algebraic loop: a -> b -> a` |
| Mistake: unmarked rate change | `` `outer` runs every 5 and `inner` every 1 steps, so write `outer -> hold -> inner` `` |
| Question: unused block | ``nothing uses what comes out of `filter` `` |

## Limits

- **No type or unit checking.** A diagram with zero mistakes here may still fail to compile once Rust checks signal types
  and units.
- **Custom block ports are not known.** Ports are known for functions, the blocks of `brant::blocks` and other diagrams in the
  same file, but not for custom blocks defined elsewhere.
- **Does not execute the diagram.** To test dynamic response, [step it on a test bench](../../learn/diagrams/control.md#a-test-bench).

## Next

- Learn the `diagram!` syntax in [Block diagrams](../../learn/diagrams/index.md) or look up blocks and diagnostics in the
  [Block diagram reference](../../reference/diagrams.md).
- Look up all `brant diagram` options in the [command-line reference](../../reference/cli.md#brant-diagram).
