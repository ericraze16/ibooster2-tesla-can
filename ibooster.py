"""Bosch iBooster Gen2 (from a Tesla Model 3): the frames on its private CAN pair.

Pure functions, no I/O. Frame layouts and where each value came from are in
docs/protocol.md. We stand in for the ESP module: vehicle_status(), brake_request() and
vehicle_alive() go out every 10 ms; the booster answers with 0x38E, 0x38F, 0x39D.
"""

VEHICLE_STATUS, BRAKE_REQUEST, VEHICLE_ALIVE = 0x38B, 0x38C, 0x38D  # we send
RODS, NATIVE_STATUS, STATUS = 0x38E, 0x38F, 0x39D                    # booster sends

IDLE, ACTIVE = 0x0, 0x4         # request nibble: normal pedal assist / external brake request
ZERO_FLOW = 0x7E00              # 0x38C flow that holds the rod where it is
FLOW_MIN, FLOW_MAX = 0x6A00, 0x9200
MM_S_PER_FLOW = 0.0146          # measured on the bench, linear, same both ways


def crc8_j1850(data: bytes) -> int:
    """CRC8/SAE-J1850: poly 0x1D, init 0xFF, xorout 0xFF, no reflection."""
    crc = 0xFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1D) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc ^ 0xFF


def _with_crc(body: bytes) -> bytes:
    return bytes([crc8_j1850(body)]) + body


def crc_ok(data: bytes) -> bool:
    return len(data) > 1 and data[0] == crc8_j1850(data[1:])


# --- what we send ----------------------------------------------------------------

def vehicle_status(counter: int, request: int) -> bytes:
    """0x38B. 0x11 0x00 = slow roll, the only value we ever sent."""
    return _with_crc(bytes([request << 4 | counter & 0xF, 0x11, 0x00]))


def brake_request(counter: int, request: int, flow: int) -> bytes:
    """0x38C, the command. flow is a rod velocity: see flow_for()."""
    return _with_crc(bytes([request << 4 | counter & 0xF, flow & 0xFF, flow >> 8]))


def vehicle_alive(counter: int) -> bytes:
    """0x38D. 0x40 0x46 = master-cylinder pressure 0 bar."""
    return _with_crc(bytes([counter & 0xF, 0x00, 0x00, 0x00, 0x40, 0x46]))


def flow_for(mm_s: float) -> int:
    """0x38C flow for an output-rod velocity in mm/s (+ extends, - retracts)."""
    return max(FLOW_MIN, min(FLOW_MAX, round(ZERO_FLOW + mm_s / MM_S_PER_FLOW)))


# --- what the booster sends -------------------------------------------------------

def decode_rods(data: bytes):
    """0x38E -> (input_rod_mm, output_rod_mm), or None if the CRC is bad or the
    booster flags the readings as not valid (booting or failed)."""
    if len(data) != 6 or not crc_ok(data) or data[3] >> 4 != 1 or data[5] >> 4 != 1:
        return None
    mm = lambda low, high: ((high & 0xF) << 8 | low) / 64 - 5
    return mm(data[2], data[3]), mm(data[4], data[5])


NATIVE_CODES = {(0x42, 0x32): "NORMAL", (0x00, 0x00): "INIT",
                (0x40, 0x6E): "PRE_DRIVE_CHECK", (0x8A, 0x00): "FAILURE"}


def decode_native_status(data: bytes):
    """0x38F -> a NATIVE_CODES name, the raw code, or None if the CRC is bad."""
    if len(data) != 6 or not crc_ok(data):
        return None
    return NATIVE_CODES.get((data[2], data[3]), f"{data[2]:02X}{data[3]:02X}")


BOOSTER_STATUS = ["OFF", "INIT", "FAILURE", "DIAGNOSTIC", "ACTIVE_GOOD_CHECK", "READY", "ACTUATION"]
INTERNAL_STATE = ["NO_MODE_ACTIVE", "PRE_DRIVE_CHECK", "LOCAL_BRAKE_REQUEST", "EXTERNAL_BRAKE_REQUEST",
                  "DIAGNOSTIC", "TRANSITION_TO_IDLE", "POST_DRIVE_CHECK"]
DRIVER_APPLY = ["NOT_INIT_OR_OFF", "BRAKES_NOT_APPLIED", "DRIVER_APPLYING_BRAKES", "FAULT"]


def status_checksum_ok(data: bytes) -> bool:
    """0x39D uses Tesla's additive checksum: the other bytes plus both ID bytes."""
    return len(data) == 5 and data[0] == (sum(data[1:]) + 0x9D + 0x03) & 0xFF


def decode_status(data: bytes):
    """0x39D (opendbc IBST_status) -> dict, or None if the checksum is bad."""
    if not status_checksum_ok(data):
        return None
    def name(names, value):
        return names[value] if value < len(names) else str(value)
    rod = (data[2] >> 5 | data[3] << 3 | (data[4] & 1) << 11) / 64 - 5
    return {"status": name(BOOSTER_STATUS, data[1] >> 4 & 0x7),
            "state": name(INTERNAL_STATE, data[2] >> 2 & 0x7),
            "driver": name(DRIVER_APPLY, data[2] & 0x3),
            "input_rod_mm": rod}
