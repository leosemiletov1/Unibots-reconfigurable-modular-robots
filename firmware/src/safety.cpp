#include "safety.h"
#include "config.h"
#include <math.h>

namespace unibot {

void clampJointPair(float& j1Deg, float& j2Deg) {
  if (isnan(j1Deg)) j1Deg = 0.0f;
  if (isnan(j2Deg)) j2Deg = 0.0f;

  j1Deg = constrain(j1Deg, -MAX_JOINT_DEG, MAX_JOINT_DEG);
  j2Deg = constrain(j2Deg, -MAX_JOINT_DEG, MAX_JOINT_DEG);

  // Same-side curling self-collision guard (Limitation 2 in docs/final-unibot-plan.md)
  if ((j1Deg * j2Deg) > 0.0f) {
    float total = fabsf(j1Deg) + fabsf(j2Deg);
    if (total > MAX_SAME_SIDE_SUM_DEG) {
      float scale = MAX_SAME_SIDE_SUM_DEG / total;
      j1Deg *= scale;
      j2Deg *= scale;
    }
  }
}

float slewLimit(float currentDeg, float targetDeg, float dtSec, float maxSpeedDegS) {
  if (dtSec <= 0.0f) return currentDeg;
  float maxStep = maxSpeedDegS * dtSec;
  float diff = targetDeg - currentDeg;
  if (fabsf(diff) <= maxStep) {
    return targetDeg;
  }
  return currentDeg + (diff > 0.0f ? maxStep : -maxStep);
}

void BatteryMonitor::begin() {
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_VBAT_SENSE, ADC_11db); // Full 0..3.1V range
  update();
}

void BatteryMonitor::update() {
  // Average 4 samples to smooth out servo/magnet switching ripple
  uint32_t sumMv = 0;
  for (int i = 0; i < 4; ++i) {
    sumMv += analogReadMilliVolts(PIN_VBAT_SENSE);
  }
  float rawV = (sumMv * 0.25f / 1000.0f) * VBAT_DIV_SCALE;

  if (!initialized_) {
    filteredVolts_ = rawV;
    initialized_ = true;
  } else {
    // Low-pass EMA filter
    filteredVolts_ = 0.85f * filteredVolts_ + 0.15f * rawV;
  }

  // Note: When powered strictly via USB-C with SW1 OFF, rawV reads ~0V.
  // Only trigger LiPo low-voltage cutoff when a battery is actually connected (> 4.5V).
  bool battConnected = (filteredVolts_ > 4.50f);
  lowWarn_ = battConnected && (filteredVolts_ < VBAT_WARN_V);
  cutoff_  = battConnected && (filteredVolts_ < VBAT_CUTOFF_V);
}

} // namespace unibot
