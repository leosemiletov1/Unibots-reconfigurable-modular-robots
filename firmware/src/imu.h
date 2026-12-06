#pragma once
/*
 * GY-BNO085 9-DoF IMU Driver (I2C 0x4A in Part 1 Central Hub)
 *
 * Streams fused Roll, Pitch, and Yaw in degrees from the BNO085's onboard
 * SH-2 Game Rotation Vector / Rotation Vector sensor fusion engine.
 */

#include <Arduino.h>
#include <Adafruit_BNO08x.h>

namespace unibot {

struct ImuReading {
  float rollDeg  = 0.0f;
  float pitchDeg = 0.0f;
  float yawDeg   = 0.0f;
  bool  valid    = false;
};

class ImuSensor {
public:
  bool begin();
  void update();

  bool isOnline() const { return online_; }
  const ImuReading& reading() const { return reading_; }

private:
  void enableReports();

  Adafruit_BNO08x bno_{-1}; // No hardware reset pin needed over I2C
  sh2_SensorValue_t event_{};
  ImuReading reading_{};
  bool online_ = false;
};

} // namespace unibot
