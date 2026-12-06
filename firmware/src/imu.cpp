#include "imu.h"
#include "config.h"
#include <Wire.h>
#include <math.h>

namespace unibot {

bool ImuSensor::begin() {
  pinMode(PIN_IMU_INT, INPUT_PULLUP);

  Wire.beginTransmission(ADDR_BNO085);
  if (Wire.endTransmission() != 0) {
    online_ = false;
    return false;
  }

  if (!bno_.begin_I2C(ADDR_BNO085, &Wire)) {
    online_ = false;
    return false;
  }

  online_ = true;
  enableReports();
  return true;
}

void ImuSensor::enableReports() {
  // 50 Hz (20,000 us) fused orientation quaternion
  bno_.enableReport(SH2_ROTATION_VECTOR, 20000);
}

void ImuSensor::update() {
  if (!online_) return;

  if (bno_.wasReset()) {
    enableReports();
  }

  // Drain any queued orientation events without blocking
  while (bno_.getSensorEvent(&event_)) {
    if (event_.sensorId == SH2_ROTATION_VECTOR) {
      const float qr = event_.un.rotationVector.real;
      const float qi = event_.un.rotationVector.i;
      const float qj = event_.un.rotationVector.j;
      const float qk = event_.un.rotationVector.k;

      // Convert quaternion -> Roll, Pitch, Yaw (degrees)
      const float sqr = qr * qr;
      const float sqi = qi * qi;
      const float sqj = qj * qj;
      const float sqk = qk * qk;

      const float sinp = 2.0f * (qr * qj - qk * qi);
      float pitchRad = (fabsf(sinp) >= 1.0f) ? copysignf(M_PI * 0.5f, sinp) : asinf(sinp);
      float rollRad  = atan2f(2.0f * (qr * qi + qj * qk), sqr - sqi - sqj + sqk);
      float yawRad   = atan2f(2.0f * (qr * qk + qi * qj), sqr + sqi - sqj - sqk);

      constexpr float RAD2DEG = 57.2957795f;
      reading_.rollDeg  = rollRad  * RAD2DEG;
      reading_.pitchDeg = pitchRad * RAD2DEG;
      reading_.yawDeg   = yawRad   * RAD2DEG;
      reading_.valid    = true;
    }
  }
}

} // namespace unibot
