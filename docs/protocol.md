# iBooster Gen2 (Tesla Model 3) protocol reference

Every message on both CAN pairs, with the scalings behind the [README](../README.md)'s
summary. Measured on one unit, Tesla part number `1044671-00-C`. Signal names in `code`
come from public DBC files where one exists; the rest are ours.
[`ibooster.py`](../ibooster.py) implements all of it.

## Every message at a glance

All the traffic we saw on the two pairs, byte by byte. "CRC" and "cnt" (counter) are in
[Checksums and counters](#checksums-and-counters); scalings and value names are below.

| Bus | ID | From → to | Rate | Byte 0 | Byte 1 | Byte 2 | Byte 3 | Byte 4 | Byte 5 | Byte 6 |
|---|---|---|---|---|---|---|---|---|---|---|
| A | `0x39D` | booster → car | 25 Hz | Tesla checksum | bits 0–3 cnt, bits 4–6 booster status | bits 0–1 driver apply, bits 2–4 internal state, bits 5–7 input rod (low 3 bits) | input rod (next 8 bits) | bit 0: input rod (top bit) | | |
| A | `0x64D` / `0x65D` | tester ↔ booster | on request | UDS diagnostics (ISO-TP). Not needed for control. | | | | | | |
| A | `0x35D`, `0x32D`, `0x5BD` | booster → car | ~3 Hz, 0.5 Hz, occasional | not decoded | | | | | | |
| B | `0x38B` | ESP → booster | 100 Hz | CRC | high nibble request (`0`/`4`), low nibble cnt | `0x11` (vehicle speed) | `0x00` | | | |
| B | `0x38C` | ESP → booster | 100 Hz | CRC | high nibble request (`0`/`4`), low nibble cnt | flow bits 0–7 (`flow & 0xFF`) | flow bits 8–15 (`flow >> 8`). `0x7E00` = hold, more = extend | | | |
| B | `0x38D` | ESP → booster | 100 Hz | CRC | cnt | `0x00` | `0x00` | `0x00` | `0x40`: high nibble = pressure (low 4 bits) | `0x46`: low 6 bits = pressure (high 6 bits). `0x40 0x46` = 0 bar |
| B | `0x38E` | booster → ESP | 100 Hz | CRC | low nibble cnt | input rod, low byte | low nibble input rod high 4 bits, high nibble valid flag | output rod, low byte | low nibble output rod high 4 bits, high nibble valid flag | |
| B | `0x38F` | booster → ESP | 50 Hz | CRC | low nibble cnt | status code, first byte | status code, second byte (falls to 0 at the end stop) | `0x80` running, `0x00` booting | `0x00` | |
| B | `0x39D` | booster → ESP | 25 Hz | same as on Pair A | | | | | | |

You send the three ESP rows every 10 ms; the rest is what you read back.

## The two CAN pairs

- **Pair A**: connector pins 25 / 16, EVcreate's "vehicle CAN". Takes no commands.
- **Pair B**: pins 18 / 10, EVcreate's "yaw". Commands go here.

Both run at 500 kbit/s and are unterminated: enable your adapter's 120 Ω terminator.

## Checksums and counters

- `0x38B`–`0x38F`: byte 0 = CRC8/SAE-J1850 over bytes 1 to DLC-1 (poly `0x1D`, init `0xFF`,
  xorout `0xFF`, no reflection). Byte 1's low nibble is a 4-bit counter, separate per ID.
- `0x39D`: byte 0 = (sum of bytes 1–4 + `0x9D` + `0x03`) & `0xFF`, Tesla's checksum.

## What we send

- **Request nibble** (byte 1 high nibble of `0x38B` and `0x38C`): `0x0` idle, `0x4` external
  brake request. Don't use `0x8` (mode 2): no extra stroke, and it falsely reports the
  driver braking.
- **`0x38C` flow** (bytes 2–3): rod velocity, a 16-bit number sent low byte first. `0x7E00`
  holds; range `0x6A00`–`0x9200` (Bosch's ±40 ml/s); `flow = 0x7E00 + (mm/s) / 0.0146`,
  measured. For example, 10 mm/s is `0x7E00 + 685 = 0x80AD`, sent as byte 2 = `0xAD`,
  byte 3 = `0x80`. Hold, `0x7E00`, is sent as `00 7E`.
- **`0x38B` bytes 2–3**: we always send `0x11 0x00`. Byte 2 appears to be vehicle speed;
  other values made no difference on the bench.
- **`0x38D` bytes 5–6**: master-cylinder pressure, `raw = ((b6 & 0x3F) << 4) | (b5 >> 4)`,
  bar = raw × 0.3 − 30 (Bosch `ESPiB3_pMC1` in opendbc's `rivian_primary_actuator.dbc`).
  Our `0x40 0x46` = 0 bar.

## What the booster sends

**`0x38E` rods**: input rod `((b3 & 0xF) << 8) | b2`, output rod `((b5 & 0xF) << 8) | b4`,
both 1/64 mm per count, −5 mm. The high nibble of b3 and b5 is a flag: 1 valid, 0 booting,
2 failed. The input rod matches `0x39D`'s input rod and follows about 2 mm behind the
output rod when you drive it.

**`0x38F` status**:

| bytes 2 3 | byte 4 | Meaning |
|---|---|---|
| `42 32` | `80` | Normal |
| `00 00` | `00` | Init |
| `40 6E` | `80` | Pre-drive check |
| `8A 00` | `80` | Failure, latched until 12 V is power-cycled |

Byte 3 behaves like Bosch's `pRunout` (maximum achievable pressure): it falls to 0 at the
end stop.

**`0x39D` status**: signal names from opendbc's `IBST_status`. The input rod is 1/64 mm per
count, −5 mm, like `0x38E`.

| What happens | iBoosterStatus | internalState | driverBrakeApply |
|---|---|---|---|
| idle | READY | NO_MODE_ACTIVE | BRAKES_NOT_APPLIED |
| input rod pushed | ACTUATION | LOCAL_BRAKE_REQUEST | DRIVER_APPLYING_BRAKES |
| our command | ACTUATION | EXTERNAL_BRAKE_REQUEST | BRAKES_NOT_APPLIED |

`DRIVER_APPLYING_BRAKES` or `FAULT` in `driverBrakeApply` means a push. Use it to detect
the driver, not rod position (the input rod also moves when you drive the output rod).
Treat `internalState` as information, not a condition to wait for (README, "Trust the
rods, not the state machine").
