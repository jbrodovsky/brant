# Builds

There is one build for each place where Brant runs. `just new` puts the settings for all three into your project, and every
change to Brant is tested with them.

| Where | Command | Target | Profile |
|---|---|---|---|
| Desktop | `just fly` | that of your computer | `release` |
| Companion computer | `just companion` | `aarch64-unknown-linux-musl` | `release` |
| STM32H7 | `just board` | `thumbv7em-none-eabihf` | `firmware` |

Rust is pinned to 1.100 for all of them.

## The flag that every build needs

```toml
--8<-- "starter/.cargo/config.toml:6:7"
```

Rust 1.99 and later compile some comparisons of enums wrongly in optimised builds: two equal values
[count as different](https://github.com/rust-lang/rust/issues/165528). Without the flag, a test of Brant's failsafes fails.

**Cargo doesn't take over flags from a dependency, so your project needs it too.** Two things lose it without a word: a
`RUSTFLAGS` environment variable, which replaces all flags of the file, and a `[target.…]` section, which replaces those
under `[build]`. So the starter has it under `[target.'cfg(all())']`, which adds up with other targets, and its build stops if the flag
is missing. So does that of [`brant` itself](../getting-started.md#install).

## The STM32H7

```toml
--8<-- "starter/.cargo/config.toml:11:12"
```

```toml
--8<-- "starter/Cargo.toml:firmware"
```

This is the flight of the starter on an emulated Cortex-M7, with the simulated world in the same program:

| | As above | `opt-level = "s"` | Without `target-cpu` |
|---|---|---|---|
| Program | 465 kB | 291 kB | 603 kB |
| Stack at most | 229 kB | 220 kB | 231 kB |
| Instructions in a step, on average | 78 000 | 202 000 | 1 780 000 |
| Instructions in the longest step | 1.5 million | 3.1 million | 33 million |

- **`target-cpu=cortex-m7`** turns on the FPU for `f64`. Without it, a step takes 23 times as many instructions. The program
  then no longer runs on a Cortex-M4.
- **`opt-level = 3`**, because an STM32H743 has 2 MB of flash, and time is what is short.
- **The stack is in the AXI SRAM**, which has 512 kB. The faster DTCM has 128 kB, which is too little: the
  navigation keeps the last 200 ms in memory for GNSS fixes that come late, and that takes 80 kB of the stack.
  `board/memory/stm32h743.x` sets that.

The instructions are those of `Commander::step` over the first 24 s, on the ground and in the air, counted by QEMU. They aren't times. At 480 MHz and one
instruction per cycle, the longest step would take 3.1 ms of the 4 ms that it has. A real chip can be slower than that,
so **measure it before you fly.**

### Several IMUs

With an estimator for each of [several IMUs](../tool/fly.md#several-imus), the same flight takes:

| | One IMU | Two | Three |
|---|---|---|---|
| Instructions in a step, on average | 78 000 | 126 000 | 171 000 |
| Instructions in the longest step | 1.5 million | 2.9 million | 4.3 million |
| The longest step at 480 MHz | 3.1 ms | 6.0 ms | 9.0 ms |
| Stack at most, with the simulator | 229 kB | 493 kB | 834 kB |

**Two or three don't fit an STM32H743 yet.** On average there is time enough: three take 9% of it. But one step in 250 takes in a
GNSS fix, and that costs every filter more than ten times as much as another step, all of them at once. The stack of three is
larger than the AXI SRAM. So for now, run several on a companion computer.

## The companion computer

```toml
--8<-- "starter/.cargo/config.toml:16:17"
```

This is for a computer with 64-bit ARM Linux, such as a Raspberry Pi or a Jetson. The program has all its libraries in it, so
you can copy the file there and run it, whatever 64-bit Linux it has. To build it, you need no compiler or linker for ARM,
because Rust brings its own. For one with an Intel or AMD processor, build as for the desktop.

`brant` itself builds the same way: add `-p brant-cli` and this target in a clone of Brant, with the two lines above in
its `.cargo/config.toml`.

## Tests

`just test` optimises, since whole flights take minutes without that, and stops at a number that overflows. In the
`release` and `firmware` profiles, such a number wraps around, because a program that stops in the air is worse.
