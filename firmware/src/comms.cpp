#include "comms.h"
#include "config.h"
#include <ArduinoJson.h>

namespace unibot {

void WifiComms::begin(const String& ssid, const String& pass) {
  ssid_ = ssid;
  pass_ = pass;
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false); // Keep latency < 3 ms for 50 Hz servo streaming
  WiFi.begin(ssid_.c_str(), pass_.c_str());
  lastWifiRetryMs_ = millis();
  udpStarted_ = false;
  hasHost_ = false;
}

void WifiComms::reconnect(const String& ssid, const String& pass) {
  if (udpStarted_) {
    udp_.stop();
    udpStarted_ = false;
  }
  WiFi.disconnect(true, false);
  begin(ssid, pass);
}

bool WifiComms::pollCommand(IncomingCommand& outCmd, uint32_t nowMs) {
  if (WiFi.status() != WL_CONNECTED) {
    if ((nowMs - lastWifiRetryMs_) >= 5000) {
      lastWifiRetryMs_ = nowMs;
      WiFi.begin(ssid_.c_str(), pass_.c_str());
    }
    return false;
  }

  if (!udpStarted_) {
    udp_.begin(UDP_CMD_PORT);
    udpStarted_ = true;
  }

  bool gotPacket = false;
  // Drain all queued UDP packets so we always apply the freshest command (zero lag!)
  while (true) {
    int pktSize = udp_.parsePacket();
    if (pktSize <= 0) break;

    char buf[512];
    int len = udp_.read(buf, sizeof(buf) - 1);
    if (len <= 0) continue;
    buf[len] = '\0';

    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, buf, len);
    if (err) continue;

    hostIp_      = udp_.remoteIP();
    hasHost_     = true;
    lastCmdRxMs_ = nowMs;

    outCmd.seq          = doc["seq"]   | 0U;
    outCmd.j1Deg        = doc["j1"]    | outCmd.j1Deg;
    outCmd.j2Deg        = doc["j2"]    | outCmd.j2Deg;
    outCmd.magnetMask   = doc["mags"]  | outCmd.magnetMask;
    outCmd.polarityMask = doc["pol"]   | 0U;
    outCmd.holdMode     = doc["hold"]  | true;
    outCmd.degauss      = doc["degauss"] | true;
    outCmd.estop        = doc["estop"] | false;
    outCmd.identify     = doc["ident"] | false;
    gotPacket = true;
  }
  return gotPacket;
}

void WifiComms::sendTelemetry(const TelemetrySnapshot& snap, uint32_t nowMs) {
  if (!udpStarted_ || WiFi.status() != WL_CONNECTED) return;

  const uint32_t interval = hasHost_ ? TELEM_PERIOD_MS : HELLO_PERIOD_MS;
  if ((nowMs - lastTelemTxMs_) < interval) return;
  lastTelemTxMs_ = nowMs;

  JsonDocument doc;
  doc["id"]       = snap.unibotId;
  doc["vbat"]     = roundf(snap.vbat * 100.0f) / 100.0f;
  doc["roll"]     = roundf(snap.rollDeg * 10.0f) / 10.0f;
  doc["pitch"]    = roundf(snap.pitchDeg * 10.0f) / 10.0f;
  doc["yaw"]      = roundf(snap.yawDeg * 10.0f) / 10.0f;
  doc["j1"]       = roundf(snap.j1Deg * 10.0f) / 10.0f;
  doc["j2"]       = roundf(snap.j2Deg * 10.0f) / 10.0f;
  doc["mags"]     = snap.magnetMask;
  doc["pol"]      = snap.polarityMask;
  doc["i_p3"]     = static_cast<int>(roundf(snap.currentP3Ma));
  doc["i_p1"]     = static_cast<int>(roundf(snap.currentP1Ma));
  doc["i_p2"]     = static_cast<int>(roundf(snap.currentP2Ma));
  doc["lock"]     = snap.lockMask;
  doc["peel"]     = snap.peelMask;
  doc["low_batt"] = snap.lowBatt;
  doc["estop"]    = snap.estopActive;
  doc["cmd_port"] = UDP_CMD_PORT;

  char outBuf[384];
  size_t n = serializeJson(doc, outBuf, sizeof(outBuf));

  IPAddress dest = hasHost_ ? hostIp_ : IPAddress(255, 255, 255, 255);
  udp_.beginPacket(dest, UDP_TELEM_PORT);
  udp_.write(reinterpret_cast<const uint8_t*>(outBuf), n);
  udp_.endPacket();
}

bool WifiComms::isWatchdogTimedOut(uint32_t nowMs) const {
  if (!hasHost_) return false;
  return (nowMs - lastCmdRxMs_) > WATCHDOG_MS;
}

} // namespace unibot
