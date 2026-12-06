#include "wokwi-api.h"
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>

#define REG_MODE1      0x00
#define REG_MODE2      0x01
#define REG_LED0_ON_L  0x06
#define REG_ALL_ON_L   0xFA
#define REG_PRE_SCALE  0xFE

typedef struct chip_state_t chip_state_t;

typedef struct {
  chip_state_t *parent;
  uint8_t ch;
  timer_t timer;
  bool high_phase;
} servo_sched_t;

struct chip_state_t {
  pin_t pin_vcc;
  pin_t pin_gnd;
  pin_t pin_oe;
  pin_t pin_vplus;
  pin_t ch_pins[16];
  uint8_t regs[256];
  uint8_t reg_ptr;
  bool expecting_reg;
  servo_sched_t servos[2];
};

static uint32_t get_period_us(const chip_state_t *chip) {
  uint32_t pre = chip->regs[REG_PRE_SCALE];
  if (pre < 3) pre = 3;
  return ((pre + 1U) * 4096U) / 25U;
}

static uint16_t get_channel_ticks(const chip_state_t *chip, uint8_t ch) {
  uint8_t base = (uint8_t)(REG_LED0_ON_L + 4U * ch);
  uint16_t on_val  = (uint16_t)chip->regs[base] | ((uint16_t)chip->regs[base + 1] << 8);
  uint16_t off_val = (uint16_t)chip->regs[base + 2] | ((uint16_t)chip->regs[base + 3] << 8);
  if (off_val & 0x1000U) return 0;
  if (on_val & 0x1000U) return 4096;
  return (uint16_t)((off_val - on_val) & 0x0FFFU);
}

static bool outputs_enabled(const chip_state_t *chip) {
  if (pin_read(chip->pin_vcc) != HIGH) return false;
  if (pin_read(chip->pin_oe) == HIGH) return false;
  if (chip->regs[REG_MODE1] & 0x10U) return false; // SLEEP bit
  return true;
}

static void update_digital_channels(chip_state_t *chip) {
  bool en = outputs_enabled(chip);
  for (uint8_t ch = 2; ch < 14; ch++) {
    if (ch == 2 || ch == 3 || ch == 4 || ch == 5 ||
        ch == 6 || ch == 7 || ch == 8 || ch == 9 ||
        ch == 10 || ch == 11 || ch == 12 || ch == 13) {
      bool active = en && (get_channel_ticks(chip, ch) > 0U);
      pin_write(chip->ch_pins[ch], active ? HIGH : LOW);
    }
  }
  if (!en) {
    pin_write(chip->ch_pins[0], LOW);
    pin_write(chip->ch_pins[1], LOW);
  }
}

static void on_servo_timer(void *user_data) {
  servo_sched_t *s = (servo_sched_t *)user_data;
  chip_state_t *chip = s->parent;
  uint32_t period_us = get_period_us(chip);
  if (period_us < 2000U) period_us = 20000U;

  if (!outputs_enabled(chip)) {
    pin_write(chip->ch_pins[s->ch], LOW);
    s->high_phase = false;
    timer_start(s->timer, period_us, false);
    return;
  }

  uint16_t ticks = get_channel_ticks(chip, s->ch);
  uint32_t high_us = (uint32_t)ticks * period_us / 4096U;

  if (!s->high_phase) {
    if (high_us >= 100U && high_us < period_us - 100U) {
      pin_write(chip->ch_pins[s->ch], HIGH);
      s->high_phase = true;
      timer_start(s->timer, high_us, false);
    } else {
      pin_write(chip->ch_pins[s->ch], (high_us >= period_us - 100U) ? HIGH : LOW);
      timer_start(s->timer, period_us, false);
    }
  } else {
    pin_write(chip->ch_pins[s->ch], LOW);
    s->high_phase = false;
    uint32_t low_us = (period_us > high_us) ? (period_us - high_us) : 1000U;
    timer_start(s->timer, low_us, false);
  }
}

static bool on_i2c_connect(void *user_data, uint32_t address, bool read) {
  (void)address;
  chip_state_t *chip = (chip_state_t *)user_data;
  if (pin_read(chip->pin_vcc) != HIGH) return false;
  if (!read) {
    chip->expecting_reg = true;
  }
  return true;
}

static uint8_t on_i2c_read(void *user_data) {
  chip_state_t *chip = (chip_state_t *)user_data;
  uint8_t val = chip->regs[chip->reg_ptr];
  if (chip->regs[REG_MODE1] & 0x20U) {
    chip->reg_ptr++;
  }
  return val;
}

static bool on_i2c_write(void *user_data, uint8_t data) {
  chip_state_t *chip = (chip_state_t *)user_data;
  if (chip->expecting_reg) {
    chip->reg_ptr = data;
    chip->expecting_reg = false;
    return true;
  }

  uint8_t reg = chip->reg_ptr;
  if (reg >= REG_ALL_ON_L && reg <= REG_ALL_ON_L + 3) {
    uint8_t offset = (uint8_t)(reg - REG_ALL_ON_L);
    for (uint8_t ch = 0; ch < 16; ch++) {
      chip->regs[REG_LED0_ON_L + 4U * ch + offset] = data;
    }
  } else {
    chip->regs[reg] = data;
  }

  if (chip->regs[REG_MODE1] & 0x20U) { // Auto-increment
    chip->reg_ptr++;
  }
  update_digital_channels(chip);
  return true;
}

static void on_i2c_disconnect(void *user_data) {
  (void)user_data;
}

static void on_ctrl_pin_change(void *user_data, pin_t pin, uint32_t value) {
  (void)pin;
  (void)value;
  update_digital_channels((chip_state_t *)user_data);
}

void chip_init(void) {
  chip_state_t *chip = (chip_state_t *)calloc(1, sizeof(chip_state_t));
  chip->regs[REG_MODE1] = 0x11;     // SLEEP = 1 at power-on (datasheet default)
  chip->regs[REG_PRE_SCALE] = 0x1E; // 200 Hz datasheet default

  chip->pin_vcc   = pin_init("VCC", INPUT_PULLDOWN);
  chip->pin_gnd   = pin_init("GND", INPUT);
  chip->pin_oe    = pin_init("OE", INPUT_PULLUP);
  chip->pin_vplus = pin_init("V+", INPUT);

  const char *ch_names[14] = {
    "CH0", "CH1", "CH2", "CH3", "CH4", "CH5", "CH6",
    "CH7", "CH8", "CH9", "CH10", "CH11", "CH12", "CH13"
  };
  for (uint8_t i = 0; i < 14; i++) {
    chip->ch_pins[i] = pin_init(ch_names[i], OUTPUT_LOW);
  }

  const i2c_config_t i2c = {
    .address = 0x40,
    .scl = pin_init("SCL", INPUT),
    .sda = pin_init("SDA", INPUT),
    .connect = on_i2c_connect,
    .read = on_i2c_read,
    .write = on_i2c_write,
    .disconnect = on_i2c_disconnect,
    .user_data = chip,
  };
  i2c_init(&i2c);

  const pin_watch_config_t watch = {
    .edge = BOTH,
    .pin_change = on_ctrl_pin_change,
    .user_data = chip,
  };
  pin_watch(chip->pin_oe, &watch);
  pin_watch(chip->pin_vcc, &watch);

  for (uint8_t s = 0; s < 2; s++) {
    chip->servos[s].parent = chip;
    chip->servos[s].ch = s;
    chip->servos[s].high_phase = false;
    const timer_config_t tcfg = {
      .callback = on_servo_timer,
      .user_data = &chip->servos[s],
    };
    chip->servos[s].timer = timer_init(&tcfg);
    timer_start(chip->servos[s].timer, 20000, false);
  }
}
