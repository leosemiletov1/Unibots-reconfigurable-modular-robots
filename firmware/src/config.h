#pragma once
/*
 * Unibot Firmware — Master Hardware & Protocol Configuration (Iteration 19)
 *
 * Target: Seeed Studio XIAO ESP32-S3 (Part 3 distal tip, E3 roof mount)
 * Matches docs/wiring-plan.md (Iteration 19: Bidirectional DRV8833 H-Bridges +
 * 0.05 Ohm Low-Side Shunts + INA219 + Decoupled Servo-Only PCA9685 OE#).
 */

#include <Arduino.h>

namespace unibot {

// ------------------------------------------------ XIAO ESP32-S3 Pinout ---
constexpr int PIN_PCA_OE_N   = D0;   // GPIO1: Active-LOW enable for PCA9685 0x40 (SERVOS ONLY)
constexpr int PIN_IMU_INT    = D1;   // GPIO2: GY-BNO085 data-ready interrupt (active LOW)
constexpr int PIN_VBAT_SENSE = D2;   // GPIO3: 100k / 47k V_BAT+ ADC sense divider
constexpr int PIN_STAT_LED   = D3;   // GPIO4: External cyan status LED (220 Ohm)
constexpr int PIN_I2C_SDA    = D4;   // GPIO5: Shared 3.3V I2C SDA (4.7k pull-up)
constexpr int PIN_I2C_SCL    = D5;   // GPIO6: Shared 3.3V I2C SCL (4.7k pull-up)
constexpr int PIN_USER_LED   = 21;   // Onboard XIAO ESP32-S3 user LED (active LOW)

// ---------------------------------------------------- I2C Address Map ---
constexpr uint32_t I2C_CLOCK_HZ    = 400000; // 400 kHz Fast Mode I2C

// Servo-only PWM controller (Part 3, 50 Hz, gated by PIN_PCA_OE_N)
constexpr uint8_t ADDR_PCA_SERVOS  = 0x40;

// Per-segment Local I2C PWM ICs driving 2x DRV8833 Dual H-Bridges (1000 Hz,
// nSLEEP pulled HIGH to 3V3 locally so magnets remain latched across MCU resets)
constexpr uint8_t ADDR_HBRIDGE_P3  = 0x41;   // Part 3 (Right outer limb)
constexpr uint8_t ADDR_HBRIDGE_P1  = 0x42;   // Part 1 (Central hub)
constexpr uint8_t ADDR_HBRIDGE_P2  = 0x43;   // Part 2 (Left outer limb)

// Per-segment INA219 current-sense monitors across 0.05 Ohm low-side shunts
constexpr uint8_t ADDR_INA_P3      = 0x44;   // Part 3 shunt monitor
constexpr uint8_t ADDR_INA_P1      = 0x45;   // Part 1 shunt monitor
constexpr uint8_t ADDR_INA_P2      = 0x46;   // Part 2 shunt monitor

// Central 9-DoF IMU (Part 1 kinematic center)
constexpr uint8_t ADDR_BNO085      = 0x4A;

// Segment indices used consistently across magnets, INA219, and protocol bitmasks
// Bit layout matches unibot_control/core/protocol.py:
//   bits  0..3 : Part 3 (+Y, -Y, +Z, -Z)  -> SEG_P3 = 0
//   bits  4..7 : Part 1 (+Y, -Y, +Z, -Z)  -> SEG_P1 = 1
//   bits  8..11: Part 2 (+Y, -Y, +Z, -Z)  -> SEG_P2 = 2
constexpr uint8_t NUM_SEGMENTS     = 3;
constexpr uint8_t FACES_PER_SEG    = 4;      // 0:+Y, 1:-Y, 2:+Z, 3:-Z
constexpr uint8_t TOTAL_MAG_FACES  = NUM_SEGMENTS * FACES_PER_SEG; // 12 face pairs (24 coils)

constexpr uint8_t SEG_P3           = 0;
constexpr uint8_t SEG_P1           = 1;
constexpr uint8_t SEG_P2           = 2;

// ----------------------------------------- Servo Actuation (NB-H015) ---
constexpr uint8_t CH_SERVO_R       = 0;      // PCA9685 0x40 CH0 -> Part 3 Right Joint (j1)
constexpr uint8_t CH_SERVO_L       = 1;      // PCA9685 0x40 CH1 -> Part 2 Left Joint  (j2)

constexpr float   SERVO_PWM_HZ     = 50.0f;  // Standard 50 Hz servo frame
constexpr float   PCA_OSC_HZ       = 25000000.0f;
constexpr int     SERVO_MIN_US     = 500;    // 0 deg servo horn
constexpr int     SERVO_MAX_US     = 2500;   // 180 deg servo horn

// Option 1A Rolling-Contact Geared Hinge Limits (docs/final-unibot-plan.md)
constexpr float   MAX_JOINT_DEG         = 165.0f; // +/-165 deg joint = +/-82.5 deg servo
constexpr float   MAX_SAME_SIDE_SUM_DEG = 240.0f; // Prevents Part 2 vs Part 3 collision
constexpr float   MAX_JOINT_SPEED_DEG_S = 220.0f; // Smooth slew limiter (joint deg/s)

// ------------------------------ Bidirectional H-Bridge Magnet Control ---
constexpr float    MAG_PWM_HZ        = 1000.0f; // 1 kHz quiet DC coil PWM on 0x41..0x43
constexpr uint16_t MAG_PULL_PWM      = 3276;    // ~80% duty (pull-in on 6V coil from 7.4V 2S)
constexpr uint16_t MAG_HOLD_PWM      = 1352;    // ~33% duty (Hirth-engaged low-heat hold!)
constexpr uint16_t MAG_DEGAUSS_PWM   = 1638;    // ~40% brief reverse pulse to break remanence

constexpr uint32_t MAG_PULLIN_MS     = 350;     // Auto-drop from 80% pull-in to 33% hold
constexpr uint32_t MAG_DEGAUSS_MS    = 45;      // Brief reverse pulse on undock before coast

// 0.05 Ohm (50 mOhm) 1W low-side current-sense shunt & peel/lock thresholds
constexpr float    SHUNT_OHMS        = 0.05f;
constexpr float    PEEL_DELTA_MA     = 140.0f;  // Sudden current jump while holding -> peel flag
constexpr float    LOCK_MIN_MA       = 120.0f;  // Minimum expected current per active face

// ----------------------------------------- Battery Monitoring (2S LiPo) ---
constexpr float    VBAT_DIV_SCALE    = (100.0f + 47.0f) / 47.0f; // 3.12766
constexpr float    VBAT_WARN_V       = 6.80f;   // 3.40 V/cell low-battery warning
constexpr float    VBAT_CUTOFF_V     = 6.50f;   // 3.25 V/cell hard servo cutoff (protects LiPo)

// ----------------------------------------- Wi-Fi UDP Network Protocol ---
constexpr uint16_t UDP_CMD_PORT      = 4210;    // Laptop -> Unibot JSON commands
constexpr uint16_t UDP_TELEM_PORT    = 4211;    // Unibot -> Laptop HELLO & telemetry
constexpr uint32_t CONTROL_PERIOD_MS = 20;      // 50 Hz main control loop
constexpr uint32_t TELEM_PERIOD_MS   = 50;      // 20 Hz telemetry rate
constexpr uint32_t HELLO_PERIOD_MS   = 1000;    // 1 Hz discovery broadcast until laptop replies
constexpr uint32_t WATCHDOG_MS       = 500;     // Freeze servos (keep magnets!) if Wi-Fi silent

// Default credentials (override permanently via USB Serial CLI: `wifi <ssid> <pass>`)
constexpr uint8_t  DEFAULT_UNIBOT_ID = 1;
constexpr const char* DEFAULT_WIFI_SSID = "UnibotNet";
constexpr const char* DEFAULT_WIFI_PASS = "unibot1234";

} // namespace unibot
