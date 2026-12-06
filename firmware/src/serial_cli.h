#pragma once
/*
 * USB-C Interactive Serial Calibration & Diagnostics CLI (115200 baud)
 *
 * Plug into Part 3's distal USB-C port to configure a Unibot's ID, Wi-Fi, and
 * mechanical trims, scan all 8 I2C devices, or bench-test servos & bidirectional magnets.
 */

#include <Arduino.h>
#include "storage.h"
#include "servos.h"
#include "magnets.h"
#include "imu.h"
#include "safety.h"
#include "comms.h"

namespace unibot {

class SerialCLI {
public:
  void poll(
      PersistentConfig& cfg,
      ConfigStorage&    storage,
      ServoController&  servos,
      MagnetController& magnets,
      const ImuSensor&  imu,
      const BatteryMonitor& batt,
      WifiComms&        comms,
      bool&             estopLatched);

private:
  void handleLine(
      String&           line,
      PersistentConfig& cfg,
      ConfigStorage&    storage,
      ServoController&  servos,
      MagnetController& magnets,
      const ImuSensor&  imu,
      const BatteryMonitor& batt,
      WifiComms&        comms,
      bool&             estopLatched);

  void printHelp();
  void scanI2C();

  String rxBuf_;
};

} // namespace unibot
