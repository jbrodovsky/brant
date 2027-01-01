# brant-msgs

Messages between the two computers of a vehicle: a microcontroller that flies it, and a Linux computer that plans.
`no_std`, without allocation.

This crate is part of [Brant](../../README.md), and doesn't depend on its autopilot, so any program can speak with a vehicle. For a
vehicle that Brant flies, the module `brant::msgs` has its end of the line.

**Linux asks, and the vehicle decides.** Linux never sends an actuator setting. Every request and every mission goes to
the vehicle's commander, which can refuse it, and the vehicle flies on without Linux.

For now, both sides run in one desktop program, and every message still goes through its bytes. So the split is real
before there is a board.

## Who sends what

| Linux sends | The vehicle does |
|---|---|
| Heartbeat | It notes the time, as with every message |
| Request: arm, disarm, hold, continue, return or land | It answers `Ok`, or why not |
| Mission item, with its number and the checksum of the mission | It answers once all items are there |
| Outside fix: a position on the Earth or in a local frame, a velocity or a heading, with its source, its time and how uncertain it is | It checks it, and keeps it in reserve or uses it. A heading only counts before the flight |
| Stick: how fast to go ahead, to the right and up, and how fast to turn | If it holds, it moves like that for half a second, and then holds again |

| The vehicle sends | With |
|---|---|
| Answer to a request | `Ok`, or the reason with its numbers |
| Answer to a mission | `Ok`, or the item that is wrong |
| Status | Mode, item, what is doubted and since when, what keeps it from arming, what fails, and what it does about that |
| Solution | Position on the Earth or in a local frame, velocity, attitude, and how uncertain each is. While disarmed, where it would start from |
| Outside status | Which source of positions leads, whether GNSS is used, and for each source of outside fixes it is used or in reserve, or what is wrong with it, and since when |

- **There is no request to take off.** Arming starts the mission.
- **A mission counts only when it is complete** and its checksum is right. Until then, the vehicle keeps the one before.
  If an upload stops, Linux sends all items again, in any order.
- **Outside fixes are welcome, but never needed.** The vehicle flies the same without them, and there is no answer to one.
  The outside status says how each source is getting on. [Sources of positions](../../docs/guides/extending/outside.md) has the
  rules.
- **A person flies it only as long as they say so.** While somebody has a hand on the stick, Linux sends one ten times a second. If
  they let go, or the line breaks, the vehicle holds half a second later. There is no answer to a stick.
- **`Ok` to a mission says that it is stored,** not that this vehicle can fly it. The next status says that.

`brant::msgs::VehicleEnd` does this on the vehicle. It hands outside fixes to the program, for the next step of the `Commander`. On Linux, `upload` makes the messages of a mission (`brant::msgs::upload` takes a `Mission` of Brant), `write` makes the bytes
of a message, and a `Reader` finds the messages in what comes back.

## A frame

```text
00 | version, message, checksum | 00
```

[`postcard`](https://docs.rs/postcard) writes the message, and the checksum is a CRC-32C.
[COBS](https://en.wikipedia.org/wiki/Consistent_Overhead_Byte_Stuffing) takes out every zero in between, so after any
damage, the next zero is a border again. This asks the vehicle to hold:

```text
00 02 10 07 01 02 7a 12 9a 53 00
```

- **Damage is noticed:** the tests flip each bit of each kind of message, and cut frames at each byte. About one in
  4,000,000,000 frames of rubbish would get past the checksum.
- **Another version is refused,** with both versions in the reason. Whoever changes a message counts the version up, and
  a test fails until they do. The version has to stay the first byte and the checksum the last four, or an older
  reader sees only damage.
- **A mission has to be sent whole.** An item of another mission begins anew, so two that are sent at the same time never
  arrive.

## Sizes

All in bytes, with the share of a serial line at 57,600 baud, which carries 5,760 bytes a second. The rates are
proposals: this crate sends nothing by itself.

| Message | Usual | Longest | Rate | Share of the line |
|---|---|---|---|---|
| Heartbeat | 10 | 10 | once a second | 0.2 % |
| Request | 11 | 11 | now and then | |
| Mission item | 42 | 42 | now and then | |
| Outside fix | 61 | 66 | 5 times a second | 5.3 % |
| Stick | 26 | 26 | 10 times a second | 4.5 % |
| Answer to a request | 12 | 108 | now and then | |
| Answer to a mission | 16 | 113 | now and then | |
| Status | 36 | 244 | 2 times a second | 1.2 % |
| Solution | 96 | 101 | 5 times a second | 8.3 % |
| Outside status | 47 | 215 | once a second | 0.8 % |

A frame has at most 256 bytes. The longest mission has 32 items, which take a quarter of a second.

## What is left out

- **Numbers of the leg and texts of faults.** The mission says where the item in the status is, and a fault goes as its
  kind. The whole of both is in the vehicle's log.
- **Fences.** No message brings them, so the program on the vehicle sets them with `Commander::set_fences`. If a mission
  file has fences, uploading the mission leaves them behind, and the vehicle's answer doesn't show it.
- **The ranking of the sources of positions.** The program on the vehicle sets it with `Commander::rank_sources`. A line
  that could change it could also switch GNSS off.
- **Two clocks.** All times are those of the vehicle's clock. On a real line, Linux has to find out how far its own
  clock is off before it compares the two, or stamps an outside fix.
- **A serial port.** The program that uses this crate moves the bytes, and sends again what gets no answer.
