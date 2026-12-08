// Bosch iBooster Gen2 (Tesla Model 3) on its private CAN pair ("Pair B", connector
// pins 18/10): the protocol in ../ibooster.py, in C for Teensy 4.x with FlexCAN_T4.
// Frames and scalings are in ../docs/protocol.md. A header, not a sketch: your loop()
// sends the three ESP frames every ESP_PERIOD_MS and passes received frames to
// Booster::receive().
//
// We stand in for the ESP module: 0x38B / 0x38C / 0x38D every 10 ms. The booster needs
// them to boot to READY, so they are sent at all times. Byte 0 is a CRC8/SAE-J1850
// over the rest of the frame, byte 1 is [request << 4 | counter].
//   request idle   -> normal assist (the booster follows its input rod)
//   request active -> external brake request: 0x38C flow is a rod velocity,
//                     flow = 0x7E00 + mm/s / 0.0146; 0x7E00 holds the rod still
// The booster answers with 0x38E rod positions (100 Hz), 0x38F native status
// (50 Hz) and 0x39D Tesla-format status (25 Hz, Tesla additive checksum).
#pragma once

#include <Arduino.h>
#include <FlexCAN_T4.h>

namespace ibst {

// CRC8/SAE-J1850: poly 0x1D, init 0xFF, xorout 0xFF, no reflection.
inline uint8_t crc8J1850(const uint8_t* data, int length) {
  uint8_t crc = 0xFF;
  for (int i = 0; i < length; i++) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; bit++) crc = crc & 0x80 ? (uint8_t)(crc << 1) ^ 0x1D : (uint8_t)(crc << 1);
  }
  return crc ^ 0xFF;
}

const uint32_t BITRATE = 500000;
const uint32_t ESP_PERIOD_MS = 10;

// ESP -> booster
const uint32_t VEHICLE_STATUS_ID = 0x38B;  // [crc][req|cnt][0x11 speed][0x00 flag]: the bench-proven "slow roll"
const uint32_t BRAKE_REQUEST_ID = 0x38C;   // [crc][req|cnt][flow lo][flow hi]
const uint32_t VEHICLE_ALIVE_ID = 0x38D;   // [crc][cnt][00 00 00][0x40 0x46]: master cylinder 0 bar
// booster -> ESP
const uint32_t ROD_ID = 0x38E;             // [crc][cnt][input rod 12 bit][output rod 12 bit]
const uint32_t NATIVE_STATUS_ID = 0x38F;   // [crc][cnt][code hi][code lo][running][0]
const uint32_t STATUS_ID = 0x39D;          // opendbc tesla_model3_party.dbc BO_ 925 IBST_status

const uint8_t REQUEST_IDLE = 0x0, REQUEST_ACTIVE = 0x4;
const uint16_t ZERO_FLOW = 0x7E00;
const float MM_S_PER_FLOW = 0.0146;  // linear, both directions (docs/protocol.md)

// 0x38E: 1/64 mm per count, -5 mm offset, 12 bits; the high nibble above each is a valid flag.
// In the bench logs (2026-09, 82k frames) it is 1 in every normal state, idle included; 0 while
// the booster boots (INIT, PRE_DRIVE_CHECK, and the first frames after a reset, before 0x39D
// says so), with the rods reading a placeholder 0 mm; 2 while it has failed.
const float ROD_MM_PER_COUNT = 1.0 / 64;
const float ROD_OFFSET_MM = -5.0;
const uint8_t ROD_VALID = 0x1;
// 0x38F bytes 2-3 while the booster has failed (latched until a 12 V power cycle)
const uint8_t NATIVE_FAILURE_HI = 0x8A, NATIVE_FAILURE_LO = 0x00;

const uint32_t ROD_TIMEOUT_MS = 100;     // 0x38E is 100 Hz
const uint32_t STATUS_TIMEOUT_MS = 200;  // 0x39D is 25 Hz, 0x38F 50 Hz

// 0x39D IBST_iBoosterStatus (12|3)
enum Status : uint8_t {
  STATUS_OFF = 0,
  STATUS_INIT = 1,
  STATUS_FAILURE = 2,
  STATUS_DIAGNOSTIC = 3,
  STATUS_ACTIVE_GOOD_CHECK = 4,
  STATUS_READY = 5,
  STATUS_ACTUATION = 6,
  STATUS_NOT_HEARD = 7,  // ours, not the booster's
};

// 0x39D IBST_internalState (18|3)
enum InternalState : uint8_t {
  STATE_NO_MODE_ACTIVE = 0,
  STATE_PRE_DRIVE_CHECK = 1,
  STATE_LOCAL_BRAKE_REQUEST = 2,
  STATE_EXTERNAL_BRAKE_REQUEST = 3,
  STATE_DIAGNOSTIC = 4,
  STATE_TRANSITION_TO_IDLE = 5,
  STATE_POST_DRIVE_CHECK = 6,
  STATE_NOT_HEARD = 7,  // ours
};

// 0x39D IBST_driverBrakeApply (16|2)
enum DriverApply : uint8_t {
  APPLY_NOT_INIT_OR_OFF = 0,
  APPLY_NOT_APPLIED = 1,
  APPLY_DRIVER_APPLYING = 2,
  APPLY_FAULT = 3,
};

// [crc][header][body...], CRC8/SAE-J1850 over bytes 1.. into byte 0.
inline CAN_message_t nativeFrame(uint32_t id, uint8_t header, const uint8_t* body, int bodyLength) {
  CAN_message_t frame;
  frame.id = id;
  frame.len = 2 + bodyLength;
  frame.buf[1] = header;
  memcpy(frame.buf + 2, body, bodyLength);
  frame.buf[0] = crc8J1850(frame.buf + 1, frame.len - 1);
  return frame;
}

inline uint8_t requestHeader(uint8_t request, uint8_t counter) {
  return (request & 0x0F) << 4 | (counter & 0x0F);
}

inline CAN_message_t vehicleStatusFrame(uint8_t request, uint8_t counter) {
  const uint8_t body[] = {0x11, 0x00};
  return nativeFrame(VEHICLE_STATUS_ID, requestHeader(request, counter), body, sizeof body);
}

inline CAN_message_t brakeRequestFrame(uint8_t request, uint8_t counter, uint16_t flow) {
  const uint8_t body[] = {(uint8_t)(flow & 0xFF), (uint8_t)(flow >> 8)};
  return nativeFrame(BRAKE_REQUEST_ID, requestHeader(request, counter), body, sizeof body);
}

inline CAN_message_t vehicleAliveFrame(uint8_t counter) {
  const uint8_t body[] = {0x00, 0x00, 0x00, 0x40, 0x46};
  return nativeFrame(VEHICLE_ALIVE_ID, counter & 0x0F, body, sizeof body);
}

inline uint16_t flowForVelocity(float mmPerS) {
  return (uint16_t)lroundf(ZERO_FLOW + mmPerS / MM_S_PER_FLOW);
}

// What the booster last told us. Everything reverts to "not heard" when it goes quiet,
// so nothing stale (e.g. READY) survives a power cycle.
class Booster {
 public:
  float inputRodMm = 0;
  float outputRodMm = 0;
  uint8_t status = STATUS_NOT_HEARD;
  uint8_t internalState = STATE_NOT_HEARD;
  uint8_t driverApply = APPLY_NOT_INIT_OR_OFF;
  bool nativeFailure = false;
  uint8_t nativeCode[2] = {};
  uint32_t badFrames = 0;    // CRC / checksum / length failures
  uint32_t invalidRods = 0;  // 0x38E frames with either rod flagged not valid

  void receive(const CAN_message_t& frame, uint32_t now) {
    switch (frame.id) {
      case ROD_ID:
        if (!nativeValid(frame, 6)) return;
        if (frame.buf[3] >> 4 != ROD_VALID || frame.buf[5] >> 4 != ROD_VALID) {
          // the booster itself says the rods aren't measured: not heard now, not after the timeout
          invalidRods += 1;
          forgetRods();
          return;
        }
        inputRodMm = rodMm(frame.buf[2], frame.buf[3]);
        outputRodMm = rodMm(frame.buf[4], frame.buf[5]);
        rodHeard = true;
        lastRodMs = now;
        break;
      case NATIVE_STATUS_ID:
        if (!nativeValid(frame, 6)) return;
        nativeCode[0] = frame.buf[2];
        nativeCode[1] = frame.buf[3];
        nativeFailure = frame.buf[2] == NATIVE_FAILURE_HI && frame.buf[3] == NATIVE_FAILURE_LO;
        nativeHeard = true;
        lastNativeMs = now;
        break;
      case STATUS_ID:
        if (!statusValid(frame)) return;
        status = (frame.buf[1] >> 4) & 0x07;
        driverApply = frame.buf[2] & 0x03;
        internalState = (frame.buf[2] >> 2) & 0x07;
        statusHeard = true;
        lastStatusMs = now;
        break;
    }
  }

  void expire(uint32_t now) {
    if (rodHeard && now - lastRodMs > ROD_TIMEOUT_MS) forgetRods();
    if (statusHeard && now - lastStatusMs > STATUS_TIMEOUT_MS) {
      statusHeard = false;
      status = STATUS_NOT_HEARD;
      internalState = STATE_NOT_HEARD;
      driverApply = APPLY_NOT_INIT_OR_OFF;
    }
    if (nativeHeard && now - lastNativeMs > STATUS_TIMEOUT_MS) {
      nativeHeard = false;
      nativeFailure = false;
      nativeCode[0] = nativeCode[1] = 0;
    }
  }

  bool heard() const { return rodHeard && statusHeard; }
  bool failed() const { return status == STATUS_FAILURE || nativeFailure; }
  // FAULT can't rule a press out, so it counts as one (as OVCS and bench.py do)
  bool driverPressing() const { return driverApply == APPLY_DRIVER_APPLYING || driverApply == APPLY_FAULT; }
  // For information only: gate on the rods and failure flags, not the state machine
  // (README, "Trust the rods, not the state machine").
  bool externalActive() const { return internalState == STATE_EXTERNAL_BRAKE_REQUEST; }

 private:
  bool rodHeard = false, statusHeard = false, nativeHeard = false;
  uint32_t lastRodMs = 0, lastStatusMs = 0, lastNativeMs = 0;

  void forgetRods() {
    rodHeard = false;
    inputRodMm = outputRodMm = 0;
  }

  static float rodMm(uint8_t low, uint8_t high) {
    return ((high & 0x0F) << 8 | low) * ROD_MM_PER_COUNT + ROD_OFFSET_MM;
  }

  bool nativeValid(const CAN_message_t& frame, int length) {
    if (frame.len != length || crc8J1850(frame.buf + 1, length - 1) != frame.buf[0]) {
      badFrames += 1;
      return false;
    }
    return true;
  }

  // Tesla additive checksum in byte 0: sum of the other bytes plus both bytes of the ID
  bool statusValid(const CAN_message_t& frame) {
    uint8_t sum = (STATUS_ID & 0xFF) + (STATUS_ID >> 8);
    for (int i = 1; i < frame.len; i++) sum += frame.buf[i];
    if (frame.len != 5 || sum != frame.buf[0]) {
      badFrames += 1;
      return false;
    }
    return true;
  }
};

}  // namespace ibst
