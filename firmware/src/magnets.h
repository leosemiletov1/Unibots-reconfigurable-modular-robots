#pragma once
/*
 * Iteration 19 Bidirectional DRV8833 H-Bridge Magnet Controller +
 * 0.05 Ohm Low-Side Shunt INA219 Lock/Peel Telemetry
 *
 * Hardware per segment (3 identical boards across Part 3, Part 1, Part 2):
 *   - Local I2C PWM IC (PCA9685 @ 0x41 / 0x42 / 0x43, 1000 Hz) driving 2x DRV8833
 *     dual H-bridges (8 logic inputs CH0..CH7 -> 4 magnet faces: +Y, -Y, +Z, -Z).
 *   - DRV8833 nSLEEP is pulled HIGH to 3V3 via local 10k pull-ups so latched magnets
 *     NEVER drop during an ESP32-S3 warm reboot or watchdog reset.
 *   - Shared DRV8833 AISEN/BISEN return flows through a 0.05 Ohm (1W, 1%) shunt
 *     monitored by an onboard INA219 (0x44 / 0x45 / 0x46) for real-time current
 *     readout and coil-inductance lock/peel detection.
 */

#include <Arduino.h>
#include <Adafruit_PWMServoDriver.h>
#include <Adafruit_INA219.h>
#include "config.h"

namespace unibot {

enum class MagnetPolarity : int8_t {
  SOUTH = -1,
  OFF   =  0,
  NORTH = +1
};

enum class FacePhase : uint8_t {
  IDLE = 0,
  PULL_IN,   // 80% duty for MAG_PULLIN_MS to snap Hirth teeth flush
  HOLD,      // 33% duty low-heat steady hold after Hirth engagement
  DEGAUSS    // 45 ms reverse-polarity pulse to break iron remanence on undock
};

struct SegmentSense {
  bool    pwmOnline  = false;
  bool    inaOnline  = false;
  float   currentMa  = 0.0f;
  float   baselineMa = 0.0f;
  bool    lockOk     = false;
  bool    peelAlert  = false;
};

class MagnetController {
public:
  // If isWarmReset is true, preserves already-latched H-bridge PWM registers
  // so docked Unibots do not fall apart after a software/brownout MCU reset.
  void begin(bool isWarmReset);

  // Set one face (seg: 0=P3, 1=P1, 2=P2; face: 0=+Y, 1=-Y, 2=+Z, 3=-Z)
  void setFace(uint8_t seg, uint8_t face, MagnetPolarity pol,
               bool allowHoldDrop = true, bool degaussOnOff = true);

  // Apply legacy 12-bit active mask + optional 12-bit polarity mask (0=NORTH, 1=SOUTH)
  void applyMasks(uint16_t activeMask, uint16_t polarityMask,
                  bool allowHoldDrop = true, bool degaussOnOff = true);

  // Explicitly turn off all 12 faces (with brief degauss pulse)
  void releaseAll(bool degauss = true);

  // Step pull-in/hold/degauss timers and poll INA219 shunts for lock/peel telemetry
  void update(uint32_t nowMs);

  const SegmentSense& segmentSense(uint8_t seg) const { return sense_[seg]; }
  uint16_t activeMask() const;
  uint16_t polarityMask() const;
  uint8_t  peelAlertMask() const;
  uint8_t  lockOkMask() const;

private:
  struct FaceState {
    MagnetPolarity polarity      = MagnetPolarity::OFF;
    MagnetPolarity degaussPol    = MagnetPolarity::OFF;
    FacePhase      phase         = FacePhase::IDLE;
    bool           allowHoldDrop = true;
    uint32_t       phaseStartMs  = 0;
  };

  void writeHBridge(uint8_t seg, uint8_t face, MagnetPolarity pol, uint16_t duty12);
  void updateShuntTelemetry(uint8_t seg);

  static constexpr uint8_t PWM_ADDRS[NUM_SEGMENTS] = {
      ADDR_HBRIDGE_P3, ADDR_HBRIDGE_P1, ADDR_HBRIDGE_P2};
  static constexpr uint8_t INA_ADDRS[NUM_SEGMENTS] = {
      ADDR_INA_P3, ADDR_INA_P1, ADDR_INA_P2};

  Adafruit_PWMServoDriver pwm_[NUM_SEGMENTS] = {
      Adafruit_PWMServoDriver(ADDR_HBRIDGE_P3),
      Adafruit_PWMServoDriver(ADDR_HBRIDGE_P1),
      Adafruit_PWMServoDriver(ADDR_HBRIDGE_P2)};
  Adafruit_INA219 ina_[NUM_SEGMENTS] = {
      Adafruit_INA219(ADDR_INA_P3),
      Adafruit_INA219(ADDR_INA_P1),
      Adafruit_INA219(ADDR_INA_P2)};

  FaceState    faces_[NUM_SEGMENTS][FACES_PER_SEG];
  SegmentSense sense_[NUM_SEGMENTS];
  uint32_t     lastSenseMs_ = 0;
};

} // namespace unibot
