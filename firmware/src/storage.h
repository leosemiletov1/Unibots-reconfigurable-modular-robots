#pragma once
/*
 * Persistent NVS Flash Configuration (ESP32 Preferences)
 *
 * Lets every Unibot run the EXACT SAME compiled binary while storing its own
 * unique ID (1..255), Wi-Fi credentials, and servo mechanical zero-offset trims
 * permanently across power cycles.
 */

#include <Arduino.h>

namespace unibot {

struct PersistentConfig {
  uint8_t unibotId;
  String  wifiSsid;
  String  wifiPass;
  float   trimJ1Deg;  // Mechanical zero trim for Right Joint (j1), degrees
  float   trimJ2Deg;  // Mechanical zero trim for Left Joint  (j2), degrees
};

class ConfigStorage {
public:
  void load(PersistentConfig& cfg);
  void saveId(uint8_t id);
  void saveWifi(const String& ssid, const String& pass);
  void saveTrims(float trimJ1, float trimJ2);
  void factoryReset(PersistentConfig& cfg);
};

} // namespace unibot
