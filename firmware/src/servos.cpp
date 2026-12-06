#include "servos.h"
#include "config.h"
#include "safety.h"
#include <Wire.h>

namespace unibot {

static bool i2cProbe(uint8_t addr) {
  Wire.beginTransmission(addr);
  return (Wire.endTransmission() == 0);
}

bool ServoController::begin(float trimJ1Deg, float trimJ2Deg) {
  trimJ1_ = trimJ1Deg;
  trimJ2_ = trimJ2Deg;

  // Keep servos safely disabled via OE# = HIGH before configuring PCA9685
  pinMode(PIN_PCA_OE_N, OUTPUT);
  digitalWrite(PIN_PCA_OE_N, HIGH);
  enabled_ = false;

  online_ = i2cProbe(ADDR_PCA_SERVOS);
  if (!online_) {
    return false;
  }

  pca_ = Adafruit_PWMServoDriver(ADDR_PCA_SERVOS, Wire);
  pca_.begin();
  pca_.setOscillatorFrequency(static_cast<uint32_t>(PCA_OSC_HZ));
  pca_.setPWMFreq(SERVO_PWM_HZ);

  // Preload neutral (0 deg, 0 deg) before enabling OE# so there is no startup kick
  currentJ1_ = targetJ1_ = 0.0f;
  currentJ2_ = targetJ2_ = 0.0f;
  writeChannel(CH_SERVO_R, currentJ1_, trimJ1_);
  writeChannel(CH_SERVO_L, currentJ2_, trimJ2_);
  return true;
}

void ServoController::setTrims(float trimJ1Deg, float trimJ2Deg) {
  trimJ1_ = constrain(trimJ1Deg, -15.0f, 15.0f);
  trimJ2_ = constrain(trimJ2Deg, -15.0f, 15.0f);
  if (online_ && enabled_) {
    writeChannel(CH_SERVO_R, currentJ1_, trimJ1_);
    writeChannel(CH_SERVO_L, currentJ2_, trimJ2_);
  }
}

void ServoController::setTargetAngles(float j1Deg, float j2Deg) {
  clampJointPair(j1Deg, j2Deg);
  targetJ1_ = j1Deg;
  targetJ2_ = j2Deg;
}

void ServoController::holdCurrentPosition() {
  targetJ1_ = currentJ1_;
  targetJ2_ = currentJ2_;
}

void ServoController::setOutputEnabled(bool enabled) {
  enabled_ = enabled && online_;
  // Active-LOW OE#: LOW = outputs active, HIGH = Hi-Z disabled
  digitalWrite(PIN_PCA_OE_N, enabled_ ? LOW : HIGH);
}

void ServoController::update(float dtSec) {
  if (!online_ || !enabled_) {
    return;
  }
  currentJ1_ = slewLimit(currentJ1_, targetJ1_, dtSec, MAX_JOINT_SPEED_DEG_S);
  currentJ2_ = slewLimit(currentJ2_, targetJ2_, dtSec, MAX_JOINT_SPEED_DEG_S);
  clampJointPair(currentJ1_, currentJ2_);

  writeChannel(CH_SERVO_R, currentJ1_, trimJ1_);
  writeChannel(CH_SERVO_L, currentJ2_, trimJ2_);
}

void ServoController::writeChannel(uint8_t ch, float jointDeg, float trimDeg) {
  // 2:1 Rolling-Contact Geared Hinge ratio:
  //   Joint rotates 2x the servo horn angle -> +/-165 deg joint = +/-82.5 deg servo horn
  //   around the 90 deg neutral center (1500 us).
  float correctedJoint = constrain(jointDeg + trimDeg, -MAX_JOINT_DEG, MAX_JOINT_DEG);
  float servoDeg = 90.0f + (correctedJoint * 0.5f);
  servoDeg = constrain(servoDeg, 0.0f, 180.0f);
  uint16_t pulseUs = static_cast<uint16_t>(
      SERVO_MIN_US + (servoDeg / 180.0f) * (SERVO_MAX_US - SERVO_MIN_US));
  pca_.writeMicroseconds(ch, pulseUs);
}

} // namespace unibot
