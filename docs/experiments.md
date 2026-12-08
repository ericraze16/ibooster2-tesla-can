# Bench runs

The story of how we found all this is in the [README](../README.md), and every message is
in [protocol.md](protocol.md). This page indexes the logged bench runs.

## The logged runs

Each folder in [`../logs`](../logs) is one run on the bare booster (no master cylinder, no
fluid), on Pair B, in candump format (`T` = we sent it, `R` = received). They came from
our original experiment scripts; `test_ibooster.py` checks that `ibooster.py` rebuilds
every frame they sent.

| Log | What it shows |
|---|---|
| `*_sniff` | Pair B at rest: `0x38E` 100 Hz, `0x38F` 50 Hz, `0x39D` 25 Hz, no UDS. |
| `*_map_status` | Hand pushes on the input rod, used to decode `0x38E` and `0x38F`. Pushing into the end stop latched a FAILURE (most of the log). |
| `*_actuate_pairB` | The first command: `EXTERNAL_BRAKE_REQUEST` 0.28 s after the request, no fault. |
| `*_actuate_pos` | Out at about 6 mm/s to the 18.66 mm ceiling, held about 4.5 s, retracted. The input rod follows about 2 mm behind the whole way. |
| `*_slew` | Speed linear in flow: ±512 → 7.8, ±1536 → 23, ±3072 → 43–47, ±4608 → 66–67 mm/s. |
| `*_fulldepress` | The 18.66 mm ceiling, held 1.5 s, then retracted. |
| `*_square` | 3 Hz, asked 5 ↔ 11 mm, 45 cycles, no fault: the rod swung about 4.3 ↔ 14.3 mm (overshoot). |
| `*_ebr_mode` | Request mode 2 (`0x8`, Bosch's `qTargetExternal_Q` = EBRmaxPerformance) on `0x38C`: accepted, same ceiling, false `DRIVER_APPLYING_BRAKES`. Mode 2 on `0x38B` too: rejected. `TRANSITION_TO_IDLE` lasts 2.7 s after the rod is at rest. |

The Pair A experiments (Tesla DBC messages, a replay of recorded Model 3 traffic,
diagnostics, the ESP frames on the wrong pair) aren't included: none of them moved the rod.

## Not done

- `0xF200`/`0xF202` diagnostic routine parameters (need a capture from a real tester).
- Anything behind security access.
- Pressure measurements, which need a master cylinder and a gauge on the bench.
