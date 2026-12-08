"""Check ibooster.py against the bench logs in logs/. No hardware needed: python3 -m pytest"""
import re
from pathlib import Path

import pytest

import ibooster as ib

LOGS = sorted(Path(__file__).parent.glob("logs/*/slcan0.log"))


def frames(log):
    """(time, id, data, sent_by_us) for every frame in a candump-format log."""
    for line in open(log):
        m = re.match(r"\(([\d.]+)\) \S+ ([0-9A-F]+)#([0-9A-F]*) ([RT])", line)
        if m:
            yield float(m[1]), int(m[2], 16), bytes.fromhex(m[3]), m[4] == "T"


def test_crc_matches_published_check_value():
    assert ib.crc8_j1850(b"123456789") == 0x4B  # the catalogue check value for CRC-8/SAE-J1850


@pytest.mark.parametrize("log", LOGS, ids=lambda p: p.parent.name)
def test_every_frame_we_sent_is_rebuilt_exactly(log):
    """Our builders reproduce, byte for byte, every frame the original bench scripts sent."""
    for _, can_id, data, ours in frames(log):
        if not ours:
            continue
        counter, request = data[1] & 0xF, data[1] >> 4
        rebuilt = {ib.VEHICLE_STATUS: lambda: ib.vehicle_status(counter, request),
                   ib.BRAKE_REQUEST: lambda: ib.brake_request(counter, request, data[2] | data[3] << 8),
                   ib.VEHICLE_ALIVE: lambda: ib.vehicle_alive(counter)}[can_id]()
        assert rebuilt == data


def test_logs_hold_our_frames():
    assert sum(ours for log in LOGS for *_, ours in frames(log)) > 30_000


@pytest.mark.parametrize("log", LOGS, ids=lambda p: p.parent.name)
def test_every_booster_frame_decodes(log):
    for _, can_id, data, ours in frames(log):
        if can_id in (ib.RODS, ib.NATIVE_STATUS) and not ours:
            assert ib.crc_ok(data)
        if can_id == ib.STATUS:
            assert ib.decode_status(data) is not None


def test_both_input_rod_readings_agree():
    """0x38E's input rod and 0x39D's sInputRodDriver are the same sensor, during hand pushes.
    (Most of this log is after a FAILURE from pushing into the end stop: rods flagged not valid.)"""
    log = next(p for p in LOGS if "map_status" in p.parent.name)
    rods, differences = None, []
    for _, can_id, data, _ in frames(log):
        if can_id == ib.RODS:
            rods = ib.decode_rods(data)
        elif can_id == ib.STATUS and rods:
            differences.append(abs(ib.decode_status(data)["input_rod_mm"] - rods[0]))
    assert len(differences) > 200
    assert sorted(differences)[len(differences) // 2] < 0.1


def test_first_actuation_reaches_external_brake_request():
    """The first run on Pair B: the booster takes our request within half a second."""
    log = next(p for p in LOGS if "actuate_pairB" in p.parent.name)
    asked = None
    for t, can_id, data, ours in frames(log):
        if ours and can_id == ib.BRAKE_REQUEST and data[1] >> 4 == ib.ACTIVE and asked is None:
            asked = t
        if can_id == ib.STATUS and asked and ib.decode_status(data)["state"] == "EXTERNAL_BRAKE_REQUEST":
            assert t - asked < 0.5
            return
    pytest.fail("never reached EXTERNAL_BRAKE_REQUEST")


def test_flow_for():
    assert ib.flow_for(0) == ib.ZERO_FLOW
    assert ib.flow_for(10) == ib.ZERO_FLOW + round(10 / ib.MM_S_PER_FLOW)
    assert ib.flow_for(1000) == ib.FLOW_MAX and ib.flow_for(-1000) == ib.FLOW_MIN
