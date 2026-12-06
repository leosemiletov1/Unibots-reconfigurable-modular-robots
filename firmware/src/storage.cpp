#include "storage.h"
#include "config.h"
#include <Preferences.h>

namespace unibot {

static constexpr const char* NVS_NS = "unibot_cfg";

void ConfigStorage::load(PersistentConfig& cfg) {
  Preferences prefs;
  prefs.begin(NVS_NS, true); // read-only
  cfg.unibotId  = prefs.getUChar("id", DEFAULT_UNIBOT_ID);
  cfg.wifiSsid  = prefs.getString("ssid", DEFAULT_WIFI_SSID);
  cfg.wifiPass  = prefs.getString("pass", DEFAULT_WIFI_PASS);
  cfg.trimJ1Deg = prefs.getFloat("trim1", 0.0f);
  cfg.trimJ2Deg = prefs.getFloat("trim2", 0.0f);
  prefs.end();
}

void ConfigStorage::saveId(uint8_t id) {
  Preferences prefs;
  prefs.begin(NVS_NS, false);
  prefs.putUChar("id", id);
  prefs.end();
}

void ConfigStorage::saveWifi(const String& ssid, const String& pass) {
  Preferences prefs;
  prefs.begin(NVS_NS, false);
  prefs.putString("ssid", ssid);
  prefs.putString("pass", pass);
  prefs.end();
}

void ConfigStorage::saveTrims(float trimJ1, float trimJ2) {
  Preferences prefs;
  prefs.begin(NVS_NS, false);
  prefs.putFloat("trim1", trimJ1);
  prefs.putFloat("trim2", trimJ2);
  prefs.end();
}

void ConfigStorage::factoryReset(PersistentConfig& cfg) {
  Preferences prefs;
  prefs.begin(NVS_NS, false);
  prefs.clear();
  prefs.end();
  load(cfg);
}

} // namespace unibot
