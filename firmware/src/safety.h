#pragma once
/*
 * Local Hardware Safety Guardrails & Battery Voltage Monitor
 *
 * Runs locally on the ESP32-S3 before any command reaches the servos so that
 * even a corrupted Wi-Fi packet or bug on the laptop cannot damage the robot.
 */

#include <Arduino.h>

namespace unibot {

// Enforce +/-165 deg stops and |j1 + j2| <= 240 deg same-side curl protection
void clampJointPair(float& j1Deg, float& j2Deg);

// Rate-limit joint movement so servos never snap gears on sudden target jumps
float slewLimit(float currentDeg, float targetDeg, float dtSec, float maxSpeedDegS);

class BatteryMonitor {
public:
  void begin();
  void update();

  float volts() const { return filteredVolts_; }
  bool  isLowWarning() const { return lowWarn_; }
  bool  isCutoff() const { return cutoff_; }

private:
  float filteredVolts_ = 7.80f;
  bool  initialized_   = false;
  bool  lowWarn_       = false;
  bool  cutoff_        = false;
};

} // namespace unibot
