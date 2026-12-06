#include "serial_cli.h"
#include "config.h"
#include <Wire.h>

namespace unibot {

void SerialCLI::poll(
    PersistentConfig& cfg,
    ConfigStorage&    storage,
    ServoController&  servos,
    MagnetController& magnets,
    const ImuSensor&  imu,
    const BatteryMonitor& batt,
    WifiComms&        comms,
    bool&             estopLatched) {
  while (Serial.available() > 0) {
    char ch = static_cast<char>(Serial.read());
    if (ch == '\r') continue;
    if (ch == '\n') {
      rxBuf_.trim();
      if (rxBuf_.length() > 0) {
        handleLine(rxBuf_, cfg, storage, servos, magnets, imu, batt, comms, estopLatched);
      }
      rxBuf_ = "";
    } else if (rxBuf_.length() < 128) {
      rxBuf_ += ch;
    }
  }
}

void SerialCLI::printHelp() {
  Serial.println(F("\n=== Unibot USB Serial CLI (Iteration 19) ==="));
  Serial.println(F("  info                         Show ID, Wi-Fi, VBAT, IMU, currents & trims"));
  Serial.println(F("  scan                         Scan I2C bus (expects 0x40..0x46, 0x4A)"));
  Serial.println(F("  id <1..255>                  Save permanent Unibot ID to flash"));
  Serial.println(F("  wifi <ssid> <password>       Save Wi-Fi credentials & reconnect"));
  Serial.println(F("  trim <j1_deg> <j2_deg>       Save servo zero-offset trims (+/-15 deg)"));
  Serial.println(F("  pose <j1_deg> <j2_deg>       Move servos locally for bench testing"));
  Serial.println(F("  mag <seg 0..2> <face 0..3> <n|s|off>  Test bidirectional DRV8833 face"));
  Serial.println(F("  release                      Turn OFF all 12 magnet faces (w/ degauss)"));
  Serial.println(F("  estop / resume               Disable or re-enable servo PCA9685 OE#"));
  Serial.println(F("  resetcfg                     Factory-reset NVS flash config"));
}

void SerialCLI::scanI2C() {
  Serial.println(F("Scanning I2C bus (400 kHz, SDA=D4, SCL=D5)..."));
  uint8_t found = 0;
  for (uint8_t addr = 0x08; addr <= 0x77; ++addr) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.printf("  Found 0x%02X", addr);
      if      (addr == ADDR_PCA_SERVOS) Serial.print(F("  [PCA9685 Servos Only]"));
      else if (addr == ADDR_HBRIDGE_P3) Serial.print(F("  [HBRIDGE_P3 DRV8833 PWM]"));
      else if (addr == ADDR_HBRIDGE_P1) Serial.print(F("  [HBRIDGE_P1 DRV8833 PWM]"));
      else if (addr == ADDR_HBRIDGE_P2) Serial.print(F("  [HBRIDGE_P2 DRV8833 PWM]"));
      else if (addr == ADDR_INA_P3)     Serial.print(F("  [INA219 Part 3 Shunt]"));
      else if (addr == ADDR_INA_P1)     Serial.print(F("  [INA219 Part 1 Shunt]"));
      else if (addr == ADDR_INA_P2)     Serial.print(F("  [INA219 Part 2 Shunt]"));
      else if (addr == ADDR_BNO085)     Serial.print(F("  [GY-BNO085 9-DoF IMU]"));
      Serial.println();
      found++;
    }
  }
  Serial.printf("Scan complete: %u device(s) online.\n", found);
}

void SerialCLI::handleLine(
    String&           line,
    PersistentConfig& cfg,
    ConfigStorage&    storage,
    ServoController&  servos,
    MagnetController& magnets,
    const ImuSensor&  imu,
    const BatteryMonitor& batt,
    WifiComms&        comms,
    bool&             estopLatched) {
  if (line.equalsIgnoreCase("help") || line == "?") {
    printHelp();
    return;
  }

  if (line.equalsIgnoreCase("scan")) {
    scanI2C();
    return;
  }

  if (line.equalsIgnoreCase("info")) {
    const ImuReading& r = imu.reading();
    Serial.printf("\n--- Unibot #%u (Iter 19 Firmware) ---\n", cfg.unibotId);
    Serial.printf("Wi-Fi:   %s (%s) | Host: %s\n",
                  cfg.wifiSsid.c_str(),
                  comms.isWifiConnected() ? comms.localIP().toString().c_str() : "DISCONNECTED",
                  comms.hasHost() ? comms.hostIP().toString().c_str() : "waiting...");
    Serial.printf("Battery: %.2f V %s\n", batt.volts(),
                  batt.isCutoff() ? "[CUTOFF]" : (batt.isLowWarning() ? "[LOW]" : "[OK]"));
    Serial.printf("Servos:  j1=%.1f (trim %.1f) | j2=%.1f (trim %.1f) | OE=%s | ESTOP=%s\n",
                  servos.currentJ1(), cfg.trimJ1Deg, servos.currentJ2(), cfg.trimJ2Deg,
                  servos.isOutputEnabled() ? "ON" : "OFF",
                  estopLatched ? "YES" : "NO");
    Serial.printf("IMU:     %s | R=%.1f P=%.1f Y=%.1f deg\n",
                  imu.isOnline() ? "ONLINE" : "OFFLINE", r.rollDeg, r.pitchDeg, r.yawDeg);
    Serial.printf("Magnets: active=0x%03X pol=0x%03X | I(mA): P3=%.0f P1=%.0f P2=%.0f | lock=0x%X peel=0x%X\n",
                  magnets.activeMask(), magnets.polarityMask(),
                  magnets.segmentSense(SEG_P3).currentMa,
                  magnets.segmentSense(SEG_P1).currentMa,
                  magnets.segmentSense(SEG_P2).currentMa,
                  magnets.lockOkMask(), magnets.peelAlertMask());
    return;
  }

  if (line.startsWith("id ")) {
    int newId = line.substring(3).toInt();
    if (newId >= 1 && newId <= 255) {
      cfg.unibotId = static_cast<uint8_t>(newId);
      storage.saveId(cfg.unibotId);
      Serial.printf("Saved Unibot ID = %u to flash.\n", cfg.unibotId);
    } else {
      Serial.println(F("Usage: id <1..255>"));
    }
    return;
  }

  if (line.startsWith("wifi ")) {
    int sp = line.indexOf(' ', 5);
    if (sp > 5) {
      cfg.wifiSsid = line.substring(5, sp);
      cfg.wifiPass = line.substring(sp + 1);
      storage.saveWifi(cfg.wifiSsid, cfg.wifiPass);
      Serial.printf("Saved Wi-Fi SSID '%s'. Reconnecting...\n", cfg.wifiSsid.c_str());
      comms.reconnect(cfg.wifiSsid, cfg.wifiPass);
    } else {
      Serial.println(F("Usage: wifi <ssid> <password>"));
    }
    return;
  }

  if (line.startsWith("trim ")) {
    float t1 = 0.0f, t2 = 0.0f;
    if (sscanf(line.c_str() + 5, "%f %f", &t1, &t2) == 2) {
      cfg.trimJ1Deg = constrain(t1, -15.0f, 15.0f);
      cfg.trimJ2Deg = constrain(t2, -15.0f, 15.0f);
      storage.saveTrims(cfg.trimJ1Deg, cfg.trimJ2Deg);
      servos.setTrims(cfg.trimJ1Deg, cfg.trimJ2Deg);
      Serial.printf("Saved trims: j1=%.2f deg, j2=%.2f deg\n", cfg.trimJ1Deg, cfg.trimJ2Deg);
    } else {
      Serial.println(F("Usage: trim <j1_deg> <j2_deg>"));
    }
    return;
  }

  if (line.startsWith("pose ")) {
    float j1 = 0.0f, j2 = 0.0f;
    if (sscanf(line.c_str() + 5, "%f %f", &j1, &j2) == 2) {
      estopLatched = false;
      servos.setOutputEnabled(true);
      servos.setTargetAngles(j1, j2);
      Serial.printf("Target pose set to j1=%.1f, j2=%.1f\n", servos.targetJ1(), servos.targetJ2());
    } else {
      Serial.println(F("Usage: pose <j1_deg> <j2_deg>"));
    }
    return;
  }

  if (line.startsWith("mag ")) {
    int seg = 0, face = 0;
    char modeStr[12] = {0};
    if (sscanf(line.c_str() + 4, "%d %d %11s", &seg, &face, modeStr) == 3 &&
        seg >= 0 && seg < NUM_SEGMENTS && face >= 0 && face < FACES_PER_SEG) {
      MagnetPolarity pol = MagnetPolarity::OFF;
      if (modeStr[0] == 'n' || modeStr[0] == 'N' || modeStr[0] == '+') {
        pol = MagnetPolarity::NORTH;
      } else if (modeStr[0] == 's' || modeStr[0] == 'S' || modeStr[0] == '-') {
        pol = MagnetPolarity::SOUTH;
      }
      magnets.setFace(static_cast<uint8_t>(seg), static_cast<uint8_t>(face), pol);
      Serial.printf("Seg %d Face %d -> %s\n", seg, face, modeStr);
    } else {
      Serial.println(F("Usage: mag <seg 0=P3,1=P1,2=P2> <face 0=+Y,1=-Y,2=+Z,3=-Z> <n|s|off>"));
    }
    return;
  }

  if (line.equalsIgnoreCase("release")) {
    magnets.releaseAll(true);
    Serial.println(F("Released all 12 magnet faces (with 45 ms degauss pulse)."));
    return;
  }

  if (line.equalsIgnoreCase("estop")) {
    estopLatched = true;
    servos.setOutputEnabled(false);
    Serial.println(F("E-STOP ENGAGED (Servo PCA9685 OE# = HIGH; magnets remain latched)."));
    return;
  }

  if (line.equalsIgnoreCase("resume")) {
    estopLatched = false;
    servos.holdCurrentPosition();
    servos.setOutputEnabled(true);
    Serial.println(F("E-STOP cleared; servo outputs enabled."));
    return;
  }

  if (line.equalsIgnoreCase("resetcfg")) {
    storage.factoryReset(cfg);
    Serial.println(F("Factory-reset flash config. Rebooting..."));
    delay(200);
    ESP.restart();
    return;
  }

  Serial.println(F("Unknown command. Type 'help' for list."));
}

} // namespace unibot
