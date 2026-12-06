#pragma once
/*
 * Servo-Only PCA9685 (0x40) Controller for 2x NEEBRC NB-H015 Servos
 *
 * Iteration 19 Architecture:
 *   - PCA9685 @ 0x40 drives ONLY CH0 (Right Joint j1) and CH1 (Left Joint j2) at 50 Hz.
 *   - OE# on PIN_PCA_OE_N (D0 / GPIO1) has a 10k pull-up to 3V3, keeping servos
 *     strictly disabled during ESP32-S3 reset, flashing, E-STOP, or low-battery cutoff,
 *     WITHOUT affecting the latched electromagnet H-bridges (0x41/0x42/0x43).
 */

#include <Arduino.h>
#include <Adafruit_PWMServoDriver.h>

namespace unibot {

class ServoController {
public:
  bool begin(float trimJ1Deg, float trimJ2Deg);

  void setTrims(float trimJ1Deg, float trimJ2Deg);
  void setTargetAngles(float j1Deg, float j2Deg);

  // Immediately freeze targets at the current smoothed position (e.g. Wi-Fi watchdog)
  void holdCurrentPosition();

  // Enable/disable servo PWM output stage via PCA9685 OE# (active LOW)
  void setOutputEnabled(bool enabled);
  bool isOutputEnabled() const { return enabled_; }
  bool isHardwareOnline() const { return online_; }

  // Advance smooth slew-rate limiter and write 50 Hz pulses to CH0 & CH1
  void update(float dtSec);

  float currentJ1() const { return currentJ1_; }
  float currentJ2() const { return currentJ2_; }
  float targetJ1()  const { return targetJ1_; }
  float targetJ2()  const { return targetJ2_; }

private:
  void writeChannel(uint8_t ch, float jointDeg, float trimDeg);

  Adafruit_PWMServoDriver pca_{0x40};
  bool  online_    = false;
  bool  enabled_   = false;
  float trimJ1_    = 0.0f;
  float trimJ2_    = 0.0f;
  float targetJ1_  = 0.0f;
  float targetJ2_  = 0.0f;
  float currentJ1_ = 0.0f;
  float currentJ2_ = 0.0f;
};

} // namespace unibot
