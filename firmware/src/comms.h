#pragma once
/*
 * Wi-Fi UDP Communications & Auto-Discovery
 *
 * Protocol matches unibot_control/core/protocol.py and fleet_manager.py:
 *   - Incoming Commands (Laptop -> Unibot UDP port 4210):
 *       {"seq":42,"j1":108.0,"j2":104.0,"mags":16,"pol":0,"hold":true,"estop":false}
 *       Optional fields:
 *         - "pol":     12-bit polarity mask (0 = NORTH, 1 = SOUTH; default 0)
 *         - "degauss": bool, enable 45 ms reverse pulse on undock (default true)
 *   - Outgoing Telemetry / HELLO (Unibot -> Laptop UDP port 4211):
 *       {"id":1,"vbat":7.85,"roll":0.2,"pitch":-1.1,"yaw":45.0,
 *        "j1":108.0,"j2":104.0,"mags":16,"pol":0,
 *        "i_p3":310,"i_p1":0,"i_p2":0,"lock":1,"peel":0,"cmd_port":4210}
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>

namespace unibot {

struct IncomingCommand {
  uint32_t seq          = 0;
  float    j1Deg        = 0.0f;
  float    j2Deg        = 0.0f;
  uint16_t magnetMask   = 0;
  uint16_t polarityMask = 0;
  bool     holdMode     = true;
  bool     degauss      = true;
  bool     estop        = false;
  bool     identify     = false; // Rapidly flash cyan LED to locate this Unibot on bench
};

struct TelemetrySnapshot {
  uint8_t  unibotId     = 1;
  float    vbat         = 0.0f;
  float    rollDeg      = 0.0f;
  float    pitchDeg     = 0.0f;
  float    yawDeg       = 0.0f;
  float    j1Deg        = 0.0f;
  float    j2Deg        = 0.0f;
  uint16_t magnetMask   = 0;
  uint16_t polarityMask = 0;
  float    currentP3Ma  = 0.0f;
  float    currentP1Ma  = 0.0f;
  float    currentP2Ma  = 0.0f;
  uint8_t  lockMask     = 0;
  uint8_t  peelMask     = 0;
  bool     lowBatt      = false;
  bool     estopActive  = false;
};

class WifiComms {
public:
  void begin(const String& ssid, const String& pass);
  void reconnect(const String& ssid, const String& pass);

  // Maintain Wi-Fi link; returns true if a fresh command packet arrived
  bool pollCommand(IncomingCommand& outCmd, uint32_t nowMs);

  // Send telemetry (20 Hz once laptop is known, or 1 Hz HELLO broadcast before discovery)
  void sendTelemetry(const TelemetrySnapshot& snap, uint32_t nowMs);

  bool      isWifiConnected() const { return WiFi.status() == WL_CONNECTED; }
  bool      hasHost()         const { return hasHost_; }
  bool      isWatchdogTimedOut(uint32_t nowMs) const;
  IPAddress localIP()         const { return WiFi.localIP(); }
  IPAddress hostIP()          const { return hostIp_; }

private:
  WiFiUDP   udp_;
  String    ssid_;
  String    pass_;
  bool      udpStarted_     = false;
  bool      hasHost_        = false;
  IPAddress hostIp_{0, 0, 0, 0};
  uint32_t  lastCmdRxMs_    = 0;
  uint32_t  lastTelemTxMs_  = 0;
  uint32_t  lastWifiRetryMs_ = 0;
};

} // namespace unibot
