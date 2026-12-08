#!/usr/bin/env python3
"""Drive a bare iBooster on the bench over its private CAN pair (Pair B, pins 18/10).

Bench only: the booster alone, with no master cylinder and nothing on the rods.

    python3 bench.py sniff [SECONDS]      listen only: IDs, rates, latest decode
    python3 bench.py move TARGET_MM       drive the output rod to TARGET_MM, hold, retract
    python3 bench.py slew MM_S            constant velocity out to 13 mm, report the speed, retract

Set IBOOSTER_DEVICE to the adapter's serial port (default /dev/ttyACM0, slcan).
Every run writes a candump-format log, sent frames marked T, to logs/<time>_<command>/.
"""
import collections
import os
import sys
import threading
import time
from pathlib import Path

import can

import ibooster as ib

GUARD_MM = 16.0        # stop if either rod passes this. The external stroke ends at 18.66 mm.
MAX_SPEED_MM_S = 30.0  # move: fastest the position loop asks for
KP = 4.0               # move: mm/s of rod velocity per mm of position error
SILENT_S = 0.2         # stop after this long with no valid rod reading
TRACKING_MM, TRACKING_S = 2.0, 1.5  # move: stop if the rod is this far off target for this long
REST_MM = 0.2          # a rod under this is at rest


class Stop(Exception):
    pass


class Bench:
    """Sends the ESP frames from a thread every 10 ms; read() decodes replies on the caller's thread."""

    def __init__(self, command: str):
        device = os.environ.get("IBOOSTER_DEVICE", "/dev/ttyACM0")
        self.bus = can.Bus(interface="slcan", channel=device, bitrate=500_000)
        run = Path(__file__).parent / "logs" / f"{time.strftime('%Y%m%d-%H%M%S')}_{command}"
        run.mkdir(parents=True)
        self.log = can.CanutilsLogWriter(str(run / "slcan0.log"), channel="slcan0")
        self.log_lock = threading.Lock()
        self.request, self.flow = ib.IDLE, ib.ZERO_FLOW
        self.rods = self.status = self.native = None
        self.counts = collections.Counter()
        self.last_heard = time.monotonic()
        self.stopping = threading.Event()
        self.sender = threading.Thread(target=self._send_loop, daemon=True)
        self.sender.start()
        print(f"{device}, logging to {run}")

    def _send_loop(self):
        counter, due = 0, time.monotonic()
        while not self.stopping.is_set():
            request, flow = self.request, self.flow
            for can_id, data in ((ib.VEHICLE_STATUS, ib.vehicle_status(counter, request)),
                                 (ib.BRAKE_REQUEST, ib.brake_request(counter, request, flow)),
                                 (ib.VEHICLE_ALIVE, ib.vehicle_alive(counter))):
                msg = can.Message(arbitration_id=can_id, data=data, is_extended_id=False, is_rx=False)
                self.bus.send(msg)
                with self.log_lock:
                    self.log.on_message_received(msg)
            counter = (counter + 1) % 16
            due += 0.010
            time.sleep(max(0.0, due - time.monotonic()))

    def read(self, seconds: float):
        """Take in the booster's frames for `seconds`, then check it's safe to go on."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            msg = self.bus.recv(timeout=0.01)
            if msg is None:
                continue
            with self.log_lock:
                self.log.on_message_received(msg)
            self.counts[msg.arbitration_id] += 1
            data = bytes(msg.data)
            if msg.arbitration_id == ib.RODS and (rods := ib.decode_rods(data)):
                self.rods, self.last_heard = rods, time.monotonic()
            elif msg.arbitration_id == ib.NATIVE_STATUS:
                self.native = ib.decode_native_status(data) or self.native
            elif msg.arbitration_id == ib.STATUS:
                self.status = ib.decode_status(data) or self.status
        self.check()

    def check(self):
        if self.request != ib.ACTIVE:
            return
        if time.monotonic() - self.last_heard > SILENT_S:
            raise Stop(f"no valid rod reading for {SILENT_S} s")
        if self.native == "FAILURE" or (self.status or {}).get("status") == "FAILURE":
            raise Stop("booster reports FAILURE")
        if (self.status or {}).get("driver") in ("DRIVER_APPLYING_BRAKES", "FAULT"):
            raise Stop("someone pushed the input rod")
        if self.rods and max(self.rods) > GUARD_MM:
            raise Stop(f"rod past {GUARD_MM} mm")

    @property
    def output_mm(self) -> float:
        return self.rods[1]

    def start_braking(self):
        """Make an external brake request once the physical readings say it's safe.

        Deliberately not the booster's state machine: its state lags the rods by seconds
        (README, "Trust the rods, not the state machine"). Whether the request worked is
        judged by the rod following the command (go_to), not by EXTERNAL_BRAKE_REQUEST."""
        self.read(0.5)
        if not self.rods:
            raise Stop("no valid rod reading")
        if self.native == "FAILURE" or (self.status or {}).get("status") == "FAILURE":
            raise Stop("booster reports FAILURE")
        if (self.status or {}).get("driver") in ("DRIVER_APPLYING_BRAKES", "FAULT") or self.rods[0] > REST_MM:
            raise Stop("someone is pushing the input rod")
        if self.output_mm > REST_MM:
            raise Stop(f"output rod not at rest: {self.output_mm:.2f} mm")
        self.request, self.flow = ib.ACTIVE, ib.ZERO_FLOW

    def go_to(self, target_mm: float, seconds: float):
        """Position loop: rod velocity proportional to the position error. Stops if the
        rod doesn't follow, which also catches a request the booster didn't take."""
        end = time.monotonic() + seconds
        on_target = time.monotonic()
        while time.monotonic() < end:
            error = target_mm - self.output_mm
            if abs(error) <= TRACKING_MM:
                on_target = time.monotonic()
            elif time.monotonic() - on_target > TRACKING_S:
                raise Stop(f"rod not following: {self.output_mm:.2f} mm, asked for {target_mm} ({self.status})")
            self.flow = ib.flow_for(max(-MAX_SPEED_MM_S, min(MAX_SPEED_MM_S, KP * error)))
            self.read(0.01)

    def close(self):
        """Back to idle (normal assist) whatever happened, then let go of the bus."""
        self.request, self.flow = ib.IDLE, ib.ZERO_FLOW
        time.sleep(0.5)
        self.stopping.set()
        self.sender.join()
        self.bus.shutdown()
        self.log.stop()


def sniff(bench: Bench, seconds: float):
    bench.read(seconds)
    for can_id, n in sorted(bench.counts.items()):
        print(f"  0x{can_id:03X}  {n / seconds:5.0f} Hz")
    print(f"  rods (in, out) mm: {bench.rods}\n  0x38F: {bench.native}\n  0x39D: {bench.status}")


def move(bench: Bench, target_mm: float):
    if not 0 < target_mm <= GUARD_MM - 1:
        raise Stop(f"target must be between 0 and {GUARD_MM - 1} mm")
    bench.start_braking()
    bench.go_to(target_mm, 3.0)
    print(f"output rod {bench.output_mm:.2f} mm (asked for {target_mm})")
    bench.go_to(0.0, 2.0)
    print(f"retracted to {bench.output_mm:.2f} mm")


def slew(bench: Bench, mm_s: float):
    if not 0 < mm_s <= 66:
        raise Stop("speed must be between 0 and 66 mm/s, the fastest tested clean")
    bench.start_braking()
    bench.flow = ib.flow_for(mm_s)
    times, give_up = {}, time.monotonic() + 13.0 / mm_s + 1.0
    while bench.output_mm < 13.0 and time.monotonic() < give_up:
        bench.read(0.005)
        for mark in (5.0, 11.0):
            if bench.output_mm >= mark and mark not in times:
                times[mark] = time.monotonic()
    bench.flow = ib.ZERO_FLOW
    if len(times) == 2:
        print(f"asked {mm_s} mm/s, measured {6.0 / (times[11.0] - times[5.0]):.1f} mm/s from 5 to 11 mm")
    else:
        print(f"rod stopped at {bench.output_mm:.2f} mm, short of 13 mm")
    bench.go_to(0.0, 2.0)


if __name__ == "__main__":
    if len(sys.argv) < 2 or sys.argv[1] not in ("sniff", "move", "slew"):
        sys.exit(__doc__)
    command = sys.argv[1]
    arg = float(sys.argv[2]) if len(sys.argv) > 2 else 5.0
    bench = Bench(command)
    try:
        {"sniff": sniff, "move": move, "slew": slew}[command](bench, arg)
    except Stop as stop:
        print(f"STOPPED: {stop}")
    except KeyboardInterrupt:
        print("interrupted")
    finally:
        bench.close()
