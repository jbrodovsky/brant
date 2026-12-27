# Diagram

`diagram` shows the [block diagrams](../learn/diagrams/index.md) in a Rust file while you write them. Nothing is compiled, so
you see at once whether the wires go where you want them:

```bash
brant diagram my_controller.rs --watch
```

Your browser opens with a drawing of each `diagram!` in the file. Save the file, and the drawing follows. What is wrong is red in it, and
is listed below with its line:

![The page: a loop of three blocks is red, and the list says which wires are wrong and in which line](../figures/diagram_viewer.png)

While a line is half written, the last drawing stays there, pale. Ctrl-C in the terminal ends it.

The page needs no network, and no other computer can reach it.

## What it finds

| | Example |
|---|---|
| Mistake: a wrong name | ``nothing in this diagram has the name `eror` `` |
| Mistake: an open port | ``no wire ends at `error.minus` `` |
| Mistake: a loop without a `state` | `algebraic loop: a -> b -> a` |
| Mistake: a change of rate that isn't written down | `` `outer` runs every 5 and `inner` every 1 steps, so write `outer -> hold -> inner` `` |
| Question: a block that nothing uses | ``nothing uses what comes out of `filter` `` |

A mistake doesn't compile. A question may be what you want, and is orange.

**A drawing without mistakes may still not compile.** Only the compiler knows the types and units of the signals. The ports are known for
functions, for the blocks of `brant-blocks`, and for other diagrams in the same file, but not for a block of your own.

It also doesn't run the diagram. For how it responds, [step it](../learn/diagrams/control.md#a-test-bench) on a test bench.

## In a script

Without `--watch`, it prints the same list and ends:

```text
SpeedControl, line 17: 1 mistake
  my_controller.rs:41:33: mistake: `last_limited` runs every 1 and `speed_loop` every 20 steps, so write `last_limited -> sample -> speed_loop`
TestBench, line 53: no mistakes in the wires
```

| Exit code | Meaning |
|---|---|
| 0 | There is no mistake, though maybe a question |
| 1 | There is a mistake, or the file can't be read |
| 2 | The arguments are wrong |

## Options

| Option | What it does |
|---|---|
| `--port 8000` | puts the page at this port. It is at 7117 otherwise, or at any that is free if something else has that one |
| `--no-open` | prints the address of the page, and doesn't open the browser |
