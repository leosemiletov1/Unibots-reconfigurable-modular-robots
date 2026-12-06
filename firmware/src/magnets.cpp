#include "magnets.h"
#include <Wire.h>
#include <math.h>

namespace unibot {

constexpr uint8_t MagnetController::PWM_ADDRS[NUM_SEGMENTS];
constexpr uint8_t MagnetController::INA_ADDRS[NUM_SEGMENTS];

static bool probeAddr(uint8_t addr) {
  Wire.beginTransmission(addr);
  return (Wire.endTransmission() == 0);
}

void MagnetController::begin(bool isWarmReset) {
  for (uint8_t s = 0; s < NUM_SEGMENTS; ++s) {
    // 1. Initialize local segment I2C PWM IC (0x41 / 0x42 / 0x43)
    sense_[s].pwmOnline = probeAddr(PWM_ADDRS[s]);
    if (sense_[s].pwmOnline) {
      pwm_[s] = Adafruit_PWMServoDriver(PWM_ADDRS[s], Wire);
      if (!isWarmReset) {
        // Cold power-on: full reset and set quiet 1 kHz H-bridge PWM frequency
        pwm_[s].begin();
        pwm_[s].setOscillatorFrequency(static_cast<uint32_t>(PCA_OSC_HZ));
        pwm_[s].setPWMFreq(MAG_PWM_HZ);
        for (uint8_t f = 0; f < FACES_PER_SEG; ++f) {
          writeHBridge(s, f, MagnetPolarity::OFF, 0);
        }
      }
      // On warm MCU reset: do NOT call pwm_[s].begin() (which software-resets PCA9685)
      // so all already-latched DRV8833 H-bridge outputs stay energized without dropping!
    }

    // 2. Initialize local INA219 current-sense monitor (0x44 / 0x45 / 0x46)
    sense_[s].inaOnline = probeAddr(INA_ADDRS[s]);
    if (sense_[s].inaOnline) {
      ina_[s] = Adafruit_INA219(INA_ADDRS[s]);
      ina_[s].begin(&Wire);
      // Note: We read raw getShuntVoltage_mV() and divide by SHUNT_OHMS (0.05 Ohm)
      // directly in updateShuntTelemetry(), which is exact for our 50 mOhm shunt
      // and avoids library calibration register overflow at up to 3.6A per segment.
    }
  }
}

void MagnetController::writeHBridge(uint8_t seg, uint8_t face,
                                    MagnetPolarity pol, uint16_t duty12) {
  if (seg >= NUM_SEGMENTS || face >= FACES_PER_SEG || !sense_[seg].pwmOnline) {
    return;
  }
  const uint8_t chA = face * 2;
  const uint8_t chB = face * 2 + 1;
  duty12 = constrain(duty12, static_cast<uint16_t>(0), static_cast<uint16_t>(4095));

  if (pol == MagnetPolarity::OFF || duty12 == 0) {
    // DRV8833 Coast (IN_A = LOW, IN_B = LOW)
    pwm_[seg].setPWM(chA, 0, 4096);
    pwm_[seg].setPWM(chB, 0, 4096);
  } else if (pol == MagnetPolarity::NORTH) {
    // Forward coil current: IN_A = PWM, IN_B = LOW
    pwm_[seg].setPWM(chA, 0, duty12);
    pwm_[seg].setPWM(chB, 0, 4096);
  } else {
    // Reverse coil current (SOUTH): IN_A = LOW, IN_B = PWM
    pwm_[seg].setPWM(chA, 0, 4096);
    pwm_[seg].setPWM(chB, 0, duty12);
  }
}

void MagnetController::setFace(uint8_t seg, uint8_t face, MagnetPolarity pol,
                               bool allowHoldDrop, bool degaussOnOff) {
  if (seg >= NUM_SEGMENTS || face >= FACES_PER_SEG) return;

  FaceState& fs = faces_[seg][face];
  const uint32_t now = millis();

  if (pol == MagnetPolarity::OFF) {
    if (fs.polarity != MagnetPolarity::OFF && degaussOnOff) {
      // Trigger brief reverse-polarity degauss/repulsion pulse to break residual magnetism
      fs.degaussPol   = (fs.polarity == MagnetPolarity::NORTH)
                            ? MagnetPolarity::SOUTH
                            : MagnetPolarity::NORTH;
      fs.polarity     = MagnetPolarity::OFF;
      fs.phase        = FacePhase::DEGAUSS;
      fs.phaseStartMs = now;
      writeHBridge(seg, face, fs.degaussPol, MAG_DEGAUSS_PWM);
    } else if (fs.phase != FacePhase::DEGAUSS) {
      fs.polarity = MagnetPolarity::OFF;
      fs.phase    = FacePhase::IDLE;
      writeHBridge(seg, face, MagnetPolarity::OFF, 0);
    }
    return;
  }

  // Turning ON or reversing polarity -> start with 80% pull-in pulse
  const bool changed = (fs.polarity != pol) || (fs.phase == FacePhase::IDLE) ||
                       (fs.phase == FacePhase::DEGAUSS);
  fs.allowHoldDrop = allowHoldDrop;
  if (changed) {
    fs.polarity     = pol;
    fs.phase        = FacePhase::PULL_IN;
    fs.phaseStartMs = now;
    writeHBridge(seg, face, pol, MAG_PULL_PWM);
    // Reset baseline so shunt detector re-learns the new steady hold current
    sense_[seg].baselineMa = 0.0f;
    sense_[seg].peelAlert  = false;
  } else if (!allowHoldDrop && fs.phase == FacePhase::HOLD) {
    // Laptop explicitly requested full pull-in force again
    fs.phase        = FacePhase::PULL_IN;
    fs.phaseStartMs = now;
    writeHBridge(seg, face, pol, MAG_PULL_PWM);
  }
}

void MagnetController::applyMasks(uint16_t activeMaskVal, uint16_t polarityMaskVal,
                                  bool allowHoldDrop, bool degaussOnOff) {
  for (uint8_t s = 0; s < NUM_SEGMENTS; ++s) {
    for (uint8_t f = 0; f < FACES_PER_SEG; ++f) {
      const uint8_t bit = s * FACES_PER_SEG + f;
      const bool active = ((activeMaskVal >> bit) & 0x01) != 0;
      if (!active) {
        setFace(s, f, MagnetPolarity::OFF, allowHoldDrop, degaussOnOff);
      } else {
        const bool isSouth = ((polarityMaskVal >> bit) & 0x01) != 0;
        setFace(s, f, isSouth ? MagnetPolarity::SOUTH : MagnetPolarity::NORTH,
                allowHoldDrop, degaussOnOff);
      }
    }
  }
}

void MagnetController::releaseAll(bool degauss) {
  for (uint8_t s = 0; s < NUM_SEGMENTS; ++s) {
    for (uint8_t f = 0; f < FACES_PER_SEG; ++f) {
      setFace(s, f, MagnetPolarity::OFF, true, degauss);
    }
  }
}

void MagnetController::update(uint32_t nowMs) {
  // 1. Advance per-face PULL_IN -> HOLD and DEGAUSS -> IDLE state machines
  for (uint8_t s = 0; s < NUM_SEGMENTS; ++s) {
    for (uint8_t f = 0; f < FACES_PER_SEG; ++f) {
      FaceState& fs = faces_[s][f];
      if (fs.phase == FacePhase::PULL_IN && fs.allowHoldDrop &&
          (nowMs - fs.phaseStartMs) >= MAG_PULLIN_MS) {
        fs.phase = FacePhase::HOLD;
        writeHBridge(s, f, fs.polarity, MAG_HOLD_PWM);
      } else if (fs.phase == FacePhase::DEGAUSS &&
                 (nowMs - fs.phaseStartMs) >= MAG_DEGAUSS_MS) {
        fs.phase = FacePhase::IDLE;
        writeHBridge(s, f, MagnetPolarity::OFF, 0);
      }
    }
  }

  // 2. Poll INA219 0.05 Ohm shunts at 20 Hz for live current + lock/peel telemetry
  if ((nowMs - lastSenseMs_) >= 50) {
    lastSenseMs_ = nowMs;
    for (uint8_t s = 0; s < NUM_SEGMENTS; ++s) {
      updateShuntTelemetry(s);
    }
  }
}

void MagnetController::updateShuntTelemetry(uint8_t seg) {
  SegmentSense& ss = sense_[seg];
  if (!ss.inaOnline) {
    ss.currentMa = 0.0f;
    ss.lockOk    = false;
    ss.peelAlert = false;
    return;
  }

  // Exact current from 0.05 Ohm low-side shunt: I (mA) = V_shunt (mV) / 0.05 Ohm
  float shuntMv = ina_[seg].getShuntVoltage_mV();
  float curMa   = fabsf(shuntMv) / SHUNT_OHMS;
  ss.currentMa  = 0.7f * ss.currentMa + 0.3f * curMa;

  // Count how many faces in this segment are currently in steady HOLD
  uint8_t activeCount = 0;
  uint8_t holdCount   = 0;
  for (uint8_t f = 0; f < FACES_PER_SEG; ++f) {
    if (faces_[seg][f].polarity != MagnetPolarity::OFF) activeCount++;
    if (faces_[seg][f].phase == FacePhase::HOLD) holdCount++;
  }

  if (activeCount == 0) {
    ss.baselineMa = 0.0f;
    ss.lockOk     = false;
    ss.peelAlert  = false;
    return;
  }

  // Lock/peel detection during steady HOLD:
  //   - Expected steady current confirms closed coil continuity (lockOk).
  //   - A sudden current/inductance transient exceeding PEEL_DELTA_MA flags a peel event.
  ss.lockOk = (ss.currentMa >= (LOCK_MIN_MA * activeCount));
  if (holdCount == activeCount) {
    if (ss.baselineMa < 1.0f) {
      ss.baselineMa = ss.currentMa;
      ss.peelAlert  = false;
    } else {
      float delta = fabsf(ss.currentMa - ss.baselineMa);
      ss.peelAlert = (delta > PEEL_DELTA_MA);
      // Slowly track thermal drift of coil resistance
      ss.baselineMa = 0.96f * ss.baselineMa + 0.04f * ss.currentMa;
    }
  } else {
    ss.peelAlert = false;
  }
}

uint16_t MagnetController::activeMask() const {
  uint16_t mask = 0;
  for (uint8_t s = 0; s < NUM_SEGMENTS; ++s) {
    for (uint8_t f = 0; f < FACES_PER_SEG; ++f) {
      if (faces_[s][f].polarity != MagnetPolarity::OFF) {
        mask |= (1U << (s * FACES_PER_SEG + f));
      }
    }
  }
  return mask;
}

uint16_t MagnetController::polarityMask() const {
  uint16_t mask = 0;
  for (uint8_t s = 0; s < NUM_SEGMENTS; ++s) {
    for (uint8_t f = 0; f < FACES_PER_SEG; ++f) {
      if (faces_[s][f].polarity == MagnetPolarity::SOUTH) {
        mask |= (1U << (s * FACES_PER_SEG + f));
      }
    }
  }
  return mask;
}

uint8_t MagnetController::peelAlertMask() const {
  uint8_t m = 0;
  for (uint8_t s = 0; s < NUM_SEGMENTS; ++s) {
    if (sense_[s].peelAlert) m |= (1U << s);
  }
  return m;
}

uint8_t MagnetController::lockOkMask() const {
  uint8_t m = 0;
  for (uint8_t s = 0; s < NUM_SEGMENTS; ++s) {
    if (sense_[s].lockOk) m |= (1U << s);
  }
  return m;
}

} // namespace unibot
