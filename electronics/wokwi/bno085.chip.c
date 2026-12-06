#include "wokwi-api.h"
#include <stdlib.h>
#include <stdint.h>

typedef struct {
  pin_t pin_3v3;
  pin_t pin_gnd;
  pin_t pin_int;
  uint32_t attr_roll;
  uint32_t attr_pitch;
  uint32_t attr_yaw;
  uint8_t tx_buf[7];
  uint8_t tx_idx;
} chip_state_t;

static void refresh_packet(chip_state_t *chip) {
  int16_t r = (int16_t)(attr_read_float(chip->attr_roll) * 100.0f);
  int16_t p = (int16_t)(attr_read_float(chip->attr_pitch) * 100.0f);
  int16_t y = (int16_t)(attr_read_float(chip->attr_yaw) * 100.0f);
  chip->tx_buf[0] = 0x4A;
  chip->tx_buf[1] = (uint8_t)(r >> 8);
  chip->tx_buf[2] = (uint8_t)(r & 0xFF);
  chip->tx_buf[3] = (uint8_t)(p >> 8);
  chip->tx_buf[4] = (uint8_t)(p & 0xFF);
  chip->tx_buf[5] = (uint8_t)(y >> 8);
  chip->tx_buf[6] = (uint8_t)(y & 0xFF);
}

static bool on_i2c_connect(void *user_data, uint32_t address, bool read) {
  (void)address;
  chip_state_t *chip = (chip_state_t *)user_data;
  if (pin_read(chip->pin_3v3) != HIGH) {
    return false;
  }
  if (read) {
    refresh_packet(chip);
    chip->tx_idx = 0;
    pin_write(chip->pin_int, HIGH);
  }
  return true;
}

static uint8_t on_i2c_read(void *user_data) {
  chip_state_t *chip = (chip_state_t *)user_data;
  if (chip->tx_idx < sizeof(chip->tx_buf)) {
    return chip->tx_buf[chip->tx_idx++];
  }
  return 0x00;
}

static bool on_i2c_write(void *user_data, uint8_t data) {
  (void)user_data;
  (void)data;
  return true;
}

static void on_i2c_disconnect(void *user_data) {
  (void)user_data;
}

static void on_drdy_timer(void *user_data) {
  chip_state_t *chip = (chip_state_t *)user_data;
  if (pin_read(chip->pin_3v3) == HIGH) {
    pin_write(chip->pin_int, LOW); // active-low DRDY pulse
  }
}

void chip_init(void) {
  chip_state_t *chip = (chip_state_t *)malloc(sizeof(chip_state_t));
  chip->pin_3v3 = pin_init("3V3", INPUT_PULLDOWN);
  chip->pin_gnd = pin_init("GND", INPUT);
  chip->pin_int = pin_init("INT", OUTPUT_HIGH);
  chip->tx_idx = 0;

  chip->attr_roll  = attr_init_float("roll", 0.0f);
  chip->attr_pitch = attr_init_float("pitch", 0.0f);
  chip->attr_yaw   = attr_init_float("yaw", 0.0f);

  const i2c_config_t i2c = {
    .address = 0x4A,
    .scl = pin_init("SCL", INPUT),
    .sda = pin_init("SDA", INPUT),
    .connect = on_i2c_connect,
    .read = on_i2c_read,
    .write = on_i2c_write,
    .disconnect = on_i2c_disconnect,
    .user_data = chip,
  };
  i2c_init(&i2c);

  const timer_config_t timer_cfg = {
    .callback = on_drdy_timer,
    .user_data = chip,
  };
  timer_t t = timer_init(&timer_cfg);
  timer_start(t, 100000, true);
}
