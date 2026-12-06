/*
 * Final Unibot — Complete XIAO ESP32-S3 Firmware (Iteration 19 Hardware)
 *
 * Matches docs/wiring-plan.md (Iteration 19):
 *   - Seeed Studio XIAO ESP32-S3 (Part 3 distal tip, USB-C CLI + 2.4 GHz Wi-Fi UDP)
 *   - PCA9685 @ 0x40 (50 Hz, SERVOS ONLY: CH0 Right NB-H015, CH1 Left NB-H015, OE# on D0)
 *   - 3x Local I2C PWM + Dual DRV8833 H-Bridges @ 0x41 (P3), 0x42 (P1), 0x43 (P2)
 *     at 1000 Hz (bidirectional NORTH/SOUTH, 80% pull-in -> 33% Hirth hold,
 *     45 ms reverse-polarity degauss pulse, latched across MCU resets via nSLEEP pull-up)
 *   - 3x INA219 @ 0x44 (P3), 0x45 (P1), 0x46 (P2) across 0.05 Ohm shunts (lock/peel sense)
 *   - GY-BNO085 9-DoF IMU @ 0x4A (Part 1 kinematic center)
 *   - 2S LiPo VBAT divider on D2 (100k / 47k) + Cyan Status LED on D3
 */

#include <Arduino.h>
#include <Wire.h>
#include <esp_system.h>

#include "config.h"
#include "storage.h"
#include "safety.h"
#include "servos.h"
#include "magnets.h"
#include "imu.h"
#include "comms.h"
#include "serial_cli.h"

using namespace unibot;

static PersistentConfig g_cfg;
static ConfigStorage    g_storage;
static BatteryMonitor   g_batt;
static ServoController  g_servos;
static MagnetController g_magnets;
static ImuSensor        g_imu;
static WifiComms        g_comms;
static SerialCLI        g_cli;

static IncomingCommand  g_lastCmd;
static bool             g_estopLatched  = false;
static uint32_t         g_lastControlMs = 0;
static uint32_t         g_lastLedMs     = 0;
static bool             g_ledState      = false;

static void updateStatusLed(uint32_t nowMs) {
  // Visual status codes on external cyan LED (D3) & onboard XIAO LED (GPIO21, active LOW):
  //   - Solid ON:         Connected to laptop & operating normally
  //   - Fast blink (100ms): E-STOP or Low-Battery Cutoff
  //   - Medium blink (250ms): Connecting to Wi-Fi
  //   - Slow blink (600ms): Wi-Fi connected, waiting for laptop HELLO discovery
  uint32_t periodMs = 0;
  if (g_lastCmd.identify) {
    periodMs = 55; // Ultra-fast strobe so human can immediately spot this Unibot ID
  } else if (g_estopLatched || g_batt.isCutoff() || g_batt.isLowWarning()) {
    periodMs = 100;
  } else if (!g_comms.isWifiConnected()) {
    periodMs = 250;
  } else if (!g_comms.hasHost() || g_comms.isWatchdogTimedOut(nowMs)) {
    periodMs = 600;
  }

  if (periodMs == 0) {
    g_ledState = true;
  } else if ((nowMs - g_lastLedMs) >= periodMs) {
    g_lastLedMs = nowMs;
    g_ledState = !g_ledState;
  }

  digitalWrite(PIN_STAT_LED, g_ledState ? HIGH : LOW);
  digitalWrite(PIN_USER_LED, g_ledState ? LOW : HIGH); // XIAO built-in LED is active LOW
}

void setup() {
  Serial.begin(115200);
  delay(250);

  pinMode(PIN_STAT_LED, OUTPUT);
  pinMode(PIN_USER_LED, OUTPUT);
  digitalWrite(PIN_STAT_LED, HIGH);
  digitalWrite(PIN_USER_LED, LOW);

  // Detect warm reset vs cold power-on so docked magnets stay latched on MCU reset!
  const esp_reset_reason_t reason = esp_reset_reason();
  const bool isWarmReset = (reason != ESP_RST_POWERON && reason != ESP_RST_UNKNOWN);

  g_storage.load(g_cfg);

  Serial.printf("\n=== Unibot #%u Booting (Iter 19 | %s reset) ===\n",
                g_cfg.unibotId, isWarmReset ? "WARM" : "COLD");

  // Bring up shared 3.3V I2C bus (D4=SDA, D5=SCL @ 400 kHz)
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(I2C_CLOCK_HZ);

  g_batt.begin();

  const bool servosOk = g_servos.begin(g_cfg.trimJ1Deg, g_cfg.trimJ2Deg);
  Serial.printf("  PCA9685 Servos (0x40): %s\n", servosOk ? "ONLINE" : "NOT FOUND");

  g_magnets.begin(isWarmReset);
  for (uint8_t s = 0; s < NUM_SEGMENTS; ++s) {
    const SegmentSense& ss = g_magnets.segmentSense(s);
    Serial.printf("  Segment %u: HBridge=%s | INA219=%s\n",
                  s, ss.pwmOnline ? "OK" : "OFFLINE", ss.inaOnline ? "OK" : "OFFLINE");
  }

  const bool imuOk = g_imu.begin();
  Serial.printf("  GY-BNO085 IMU  (0x4A): %s\n", imuOk ? "ONLINE" : "NOT FOUND");

  // Enable servo PCA9685 OE# only if battery is safe
  if (!g_batt.isCutoff()) {
    g_servos.setOutputEnabled(true);
  } else {
    Serial.println(F("  WARNING: Battery below cutoff — servos kept disabled!"));
  }

  g_comms.begin(g_cfg.wifiSsid, g_cfg.wifiPass);
  Serial.printf("  Connecting to Wi-Fi '%s' (type 'help' for USB CLI)...\n",
                g_cfg.wifiSsid.c_str());

  g_lastControlMs = millis();
}

void loop() {
  const uint32_t nowMs = millis();

  // 1. Handle any interactive USB-C calibration / diagnostic commands
  g_cli.poll(g_cfg, g_storage, g_servos, g_magnets, g_imu, g_batt, g_comms, g_estopLatched);

  // 2. Poll Wi-Fi UDP for fresh commands from laptop controller
  if (g_comms.pollCommand(g_lastCmd, nowMs)) {
    if (g_lastCmd.estop) {
      g_estopLatched = true;
      g_servos.setOutputEnabled(false);
    } else {
      g_estopLatched = false;
      if (!g_batt.isCutoff()) {
        g_servos.setOutputEnabled(true);
      }
      g_servos.setTargetAngles(g_lastCmd.j1Deg, g_lastCmd.j2Deg);
      g_magnets.applyMasks(
          g_lastCmd.magnetMask,
          g_lastCmd.polarityMask,
          g_lastCmd.holdMode,
          g_lastCmd.degauss);
    }
  }

  // 3. Wi-Fi Watchdog: if laptop goes silent > 500 ms, freeze servos safely in place
  //    while KEEPING all docked magnets energized so the robot never collapses!
  if (g_comms.isWatchdogTimedOut(nowMs)) {
    g_servos.holdCurrentPosition();
  }

  // 4. Fixed 50 Hz (20 ms) actuator & sensor update loop
  if ((nowMs - g_lastControlMs) >= CONTROL_PERIOD_MS) {
    const float dtSec = (nowMs - g_lastControlMs) * 0.001f;
    g_lastControlMs = nowMs;

    g_batt.update();
    if (g_batt.isCutoff() && g_servos.isOutputEnabled()) {
      g_servos.setOutputEnabled(false);
    }

    g_servos.update(dtSec);
    g_magnets.update(nowMs);
    g_imu.update();

    // Stream 20 Hz telemetry (or 1 Hz HELLO discovery broadcast) to laptop
    TelemetrySnapshot snap;
    snap.unibotId     = g_cfg.unibotId;
    snap.vbat         = g_batt.volts();
    snap.rollDeg      = g_imu.reading().rollDeg;
    snap.pitchDeg     = g_imu.reading().pitchDeg;
    snap.yawDeg       = g_imu.reading().yawDeg;
    snap.j1Deg        = g_servos.currentJ1();
    snap.j2Deg        = g_servos.currentJ2();
    snap.magnetMask   = g_magnets.activeMask();
    snap.polarityMask = g_magnets.polarityMask();
    snap.currentP3Ma  = g_magnets.segmentSense(SEG_P3).currentMa;
    snap.currentP1Ma  = g_magnets.segmentSense(SEG_P1).currentMa;
    snap.currentP2Ma  = g_magnets.segmentSense(SEG_P2).currentMa;
    snap.lockMask     = g_magnets.lockOkMask();
    snap.peelMask     = g_magnets.peelAlertMask();
    snap.lowBatt      = g_batt.isLowWarning() || g_batt.isCutoff();
    snap.estopActive  = g_estopLatched;
    g_comms.sendTelemetry(snap, nowMs);
  }

  // 5. Update status LED blink pattern
  updateStatusLed(nowMs);
}
