# Brake-by-wire from a salvaged Tesla iBooster

Our research car needed brakes a computer could press. We bought the electric brake
booster out of a wrecked Tesla Model 3 for about CAD 300, worked out how to command it
over CAN, and are publishing all of it: the messages, the bench data, the code, and what
went wrong along the way.

*By Eric Aleong, Actuate Labs · December 2026*

> **Safety.** This is reverse-engineered control of a brake actuator, done on a bench
> and, later, in a vehicle on a private closed course. It isn't validated to any safety
> standard and isn't meant for road vehicles. Anything you build with it must fall back
> to normal pedal assist and let the driver override it.

## The problem

At [Actuate Labs](https://actuatelabs.ai) we're teaching a robotics foundation model, the
kind of AI model built to control robots, to drive an electric vehicle. That takes a car a
computer can drive safely. Ours is an electric
[Moke](https://en.wikipedia.org/wiki/Moke_(2013)), a small open-sided runabout, which
we're converting into an open, low-cost drive-by-wire research platform.

![The Actuate Labs team standing around the Moke](docs/img/team.webp)

*Our team with the electric Moke we're converting into a research platform.*

Steering and throttle had reasonably direct routes to computer control. Braking didn't.
The Moke has a conventional vacuum brake booster with no electronic interface at all. We
needed brakes that:

- a computer can apply quickly and precisely,
- still work normally for the safety driver's foot, and
- fail safe: losing power or the computer leaves an ordinary braked car.

A Bosch iBooster salvaged from a Tesla Model 3 (about CAD 300) already does all three in
hardware, and it's fast and proven in production cars, so all we'd need to build was the
firmware layer around it.

## What was already out there

- **[EVcreate](https://www.evcreate.com/)** has the connector pinout and a
  [wiring guide](https://www.evcreate.com/wiring-the-ibooster/) that got our booster
  powered and giving passive assist on the bench. Their
  [CAN research](https://www.evcreate.com/ibooster-can-bus/) names its two CAN pairs,
  "vehicle CAN" and "yaw", and notes that CAN control wasn't publicly documented.
- **[OVCS](https://github.com/open-vehicle-control-system/ovcs)** and
  **[RetroPilot ocelot](https://github.com/RetroPilot/ocelot)** both command an iBooster
  Gen 2 in their own projects, with three messages (`0x38B`, `0x38C`, `0x38D`). Neither
  uses a Model 3 unit.
- **[opendbc](https://github.com/commaai/opendbc)** decodes the booster's status message
  (`0x39D`) as it appears on a Tesla's bus.

We found nothing public showing a Model 3 unit commanded over CAN. That's the gap this
fills.

## Looking in the wrong place

We started on the pair EVcreate calls vehicle CAN (we call it Pair A), because the
booster's status message is there. Nothing we sent there made it move:

1. **Tesla's own brake messages** from the public DBC: Autopilot's `DAS_control` and
   `DAS_redundantBraking`, the stability controller's (ESP's) status with a brake
   request, and the messages around them. Checksums verified on 30,000+ frames. The booster stayed idle.
2. **Replaying a real Model 3.** 171,282 frames of recorded Model 3 traffic from comma.ai's
   [commaCarSegments](https://huggingface.co/datasets/commaai/commaCarSegments), including
   a moment where the car braked on its own. Nothing.
3. **Reading openpilot's source** explained it: openpilot never talks to the booster. It
   asks the ESP to brake, and the ESP drives the booster over a separate link. With no
   ESP on our bench, no Pair A message could work.
4. **Diagnostics.** The booster answers UDS on Pair A, and its stored trouble codes were
   mostly "lost communication with brake module", consistent with a missing ESP. One
   routine gave a 5 mm pulse, but its parameters are proprietary. We stayed away from
   security access: a lockout can be permanent.
5. **The OVCS/ocelot frames on Pair A.** Still nothing, and deliberately bad checksums
   didn't even set a fault. The booster wasn't listening for them on this pair.
https://github.com/ericraze16/ibooster2-tesla-can/blob/main/README.md
What fooled us: the status message `0x39D` is sent on **both** pairs, so Pair A looked like
the booster's main bus.

## Pair B: the ESP's seat

A 15-second sniff of the second pair (EVcreate's "yaw" bus, Pair B) showed two messages
that exist only there, `0x38E` and `0x38F`, and no diagnostics. That's the ESP's private
link. Pushing the rod by hand while recording decoded both: `0x38E` is the two rod
positions, `0x38F` a status code.

Then we played the ESP: the three OVCS/ocelot frames, at 100 Hz, on Pair B. The booster
switched to external braking 0.28 seconds after our first request, with no fault.

![First actuation on Pair B](docs/img/first.png)

*The first command on Pair B. The booster accepted the request 0.28 s after it was sent.
The rod moves as soon as the commanded speed goes above zero: the command is a velocity.*

https://github.com/user-attachments/assets/23a8fe6e-62d4-420b-84f4-47215700e4f2

*The bare booster on the bench, driven over CAN from a laptop.*

## The protocol on one page

You stand in for the ESP: send `0x38B`, `0x38C` and `0x38D` on Pair B every 10 ms, **all
the time**, and read back the rest. Both pairs run at 500 kbit/s and are unterminated, so
turn on your adapter's 120 Ω terminator.

| ID | From → to | Rate | Byte 0 | Byte 1 | Bytes 2–6 |
|---|---|---|---|---|---|
| `0x38B` | ESP → booster | 100 Hz | CRC | request · counter | `11 00` |
| `0x38C` | ESP → booster | 100 Hz | CRC | request · counter | flow, a 16-bit number, low byte first: **the command** |
| `0x38D` | ESP → booster | 100 Hz | CRC | counter | `00 00 00 40 46` (master-cylinder pressure, 0 bar) |
| `0x38E` | booster → ESP | 100 Hz | CRC | counter | input rod, output rod: 12 bits each, 1/64 mm, −5 mm, with a valid flag |
| `0x38F` | booster → ESP | 50 Hz | CRC | counter | status code (`42 32` normal, `8A 00` failure), running flag |
| `0x39D` | booster → ESP (also sent on Pair A) | 25 Hz | Tesla checksum | counter · status | driver apply, internal state, input rod (opendbc `IBST_status`) |

- **CRC** is CRC8/SAE-J1850 (poly `0x1D`, init and xorout `0xFF`) over the rest of the frame.
  **Counter** is a 4-bit rolling count in the low nibble of byte 1.
- **Request** is the high nibble of byte 1: `0x0` idle (normal pedal assist), `0x4` external
  brake request.
- **Flow** is a rod velocity, not a position: `flow = 0x7E00 + (mm/s) / 0.0146`. `0x7E00`
  holds the rod where it is. Close your own position loop on `0x38E`. It goes out low byte
  first: 10 mm/s is `0x80AD`, so bytes 2–3 of `0x38C` are `AD 80`.

In code, building the command is a few lines (from [`ibooster.py`](ibooster.py)):

```python
def brake_request(counter, request, flow):          # 0x38C, every 10 ms
    body = bytes([request << 4 | counter & 0xF, flow & 0xFF, flow >> 8])
    return bytes([crc8_j1850(body)]) + body

brake_request(3, ACTIVE, flow_for(10.0))             # extend the rod at 10 mm/s
```

Every byte of every message, including what's on Pair A, is in the
[message table](docs/protocol.md#every-message-at-a-glance), with scalings and value names
below it.

## What the bench measured

All on the bare booster: no master cylinder, no fluid.

![Rod speed versus flow command](docs/img/slew.png)

*Rod speed is linear in the flow command, the same extending and retracting: 0.0146 mm/s
per count, up to 66 mm/s tested clean.*

![Stroke ceiling and state lag](docs/img/ceiling.png)

*Creeping out at 5 mm/s, the rod stops at a hard 18.66 mm ceiling for external braking.
Request mode, the speed byte and Pair A traffic don't change it. (A hand push on the input
rod reaches about 40 mm.) Note the bottom strip: after the rod is back at rest, the booster keeps
reporting `TRANSITION_TO_IDLE` for another 2.7 s.*

![3 Hz square wave](docs/img/square.png)

*Asked to switch between 5 and 11 mm three times a second, the rod keeps up, but with our
simple full-speed command it overshoots both levels, swinging about 4.5 to 14.3 mm. 45
cycles, no fault.*

| | |
|---|---|
| External stroke | 0 to 18.66 mm |
| Speed | linear, ±66 mm/s; full stroke out and back in about 0.57 s |
| Request to accepted | about 0.3 s |
| Hold | any position, `flow = 0x7E00` |

One surprise: a single jump straight to full speed (about 75 mm/s) rebooted the booster.
The rod was nowhere near the stop. We suspect our bench supply sagged, but didn't log the
voltage, and haven't gone above 66 mm/s since.

## Trust the rods, not the state machine

The biggest lesson: decide everything from what the booster **measures** (rod positions,
failure flags, and its driver-apply signal) rather than the state it **reports**.

- **The state lags.** The chart above shows it on the bench: 2.7 s of
  `TRANSITION_TO_IDLE` with the rod already at rest.
- **It can mislead you.** With the booster installed in our vehicle, on a private closed
  course:
    - After a press on the pedal, the booster stays in `LOCAL_BRAKE_REQUEST` for about
      6.4 s. A command that moves the rod is taken from there in about 0.3 s, but a request
      at zero flow usually never shows `EXTERNAL_BRAKE_REQUEST`. Our first controller waited
      for that state and kept giving up.
    - With the vehicle stopped, a held brake sometimes lost about half its stroke (12 mm
      down to 6.3–6.9 mm) and stopped following commands, while the state still said
      `EXTERNAL_BRAKE_REQUEST`. It happened in 6 of 13 holds at 12 mm. Our guess, untested: we
      report 0 bar of master-cylinder pressure in `0x38D`, which a real ESP never would at
      that rod position.
- **A state signal can just be wrong.** Request mode 2 made the booster report the driver
  pressing the pedal when nobody was touching it.

What works: start a request only when the rods are at rest, nobody is pressing and there's
no failure flag. Then judge success by whether the rod follows the command. If it's more than
2 mm off for a second or so, give up and return to idle. That one check catches a request
that wasn't taken, a stroke that dropped, and a booster that went quiet.

## In the Moke

The booster replaced the Moke's vacuum booster, with the brake lines re-plumbed and bled
around it. A Tesla part doesn't drop into a Moke, so mounting it took a bit of work. We
machined fittings for the master cylinder and ran hoses from them to two small DOT fluid
reservoirs.

![Machined fittings on the iBooster's master cylinder](docs/img/install.webp)

*The fittings we machined for the master cylinder, going in.*

![The finished install in the Moke](docs/img/installed.webp)

*The finished install: the booster at top left, hoses from the master-cylinder fittings,
and the two small fluid reservoirs at right.*

A Teensy 4 on the car's CAN bus plays the ESP, closes the position loop, and
hands the brakes back to the driver on any press. On a private closed course it gave
0.8 to 8.0 m/s² of deceleration, 0.22 s from command to braking, and a 5 m stop from
20 km/h.

## Get the code

| | |
|---|---|
| [`ibooster.py`](ibooster.py) | the protocol: build our frames, check CRCs, decode the booster's |
| [`bench.py`](bench.py) | bench tool: sniff, move to a position, measure speed |
| [`firmware/ibooster.h`](firmware/ibooster.h) | the same protocol in C, for Teensy 4.x with FlexCAN_T4 |
| [`test_ibooster.py`](test_ibooster.py) | checks the code against every frame in `logs/` |
| [`logs/`](logs) | candump-format logs of the bench runs above (T = sent, R = received) |
| [`docs/`](docs) | the message table, scalings, and an index of the runs |

You need Python 3.8+, python-can, and an slcan USB-CAN adapter on Pair B (we used a
CANable 2):

```bash
pip install -r requirements.txt
python3 -m pytest                  # no hardware needed
python3 bench.py sniff 5           # listen only
python3 bench.py move 5            # output rod to 5 mm, hold, retract
python3 bench.py slew 20           # 20 mm/s out to 13 mm, print the measured speed
```

Set `IBOOSTER_DEVICE` if your adapter isn't on `/dev/ttyACM0`. `bench.py` returns the
booster to idle on a failure, a push on the rod, either rod past 16 mm, the rod more than
2 mm off target for 1.5 s, no valid rod reading for 0.2 s, or Ctrl-C.

On a microcontroller, include `firmware/ibooster.h`: send the three frames every 10 ms
and pass received frames to `ibst::Booster::receive()`. It builds and decodes every
frame in `logs/` exactly as `ibooster.py` does.

## Credits

[EVcreate](https://www.evcreate.com/) for the pinout and wiring;
[OVCS](https://github.com/open-vehicle-control-system/ovcs) and
[RetroPilot ocelot](https://github.com/RetroPilot/ocelot) for the message IDs, frame
layouts and flow range; [opendbc](https://github.com/commaai/opendbc) for the `0x39D`
layout, Tesla's checksum and Bosch signal names; and comma.ai's
[commaCarSegments](https://huggingface.co/datasets/commaai/commaCarSegments) for recorded
Model 3 traffic (none of it is included here).

"Bosch", "iBooster" and "Tesla" are trademarks of their owners. This project isn't
affiliated with or endorsed by them.

## Licence

[MIT](LICENSE): the code, docs, logs, charts, photos and video. Use it at your own risk:
the licence comes with no warranty, and the safety note at the top still applies.
