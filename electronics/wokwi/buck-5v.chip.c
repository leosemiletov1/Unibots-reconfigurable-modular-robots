#include "wokwi-api.h"
#include <stdlib.h>

typedef struct {
  pin_t pin_vin;
  pin_t pin_gnd;
  pin_t pin_5v_out;
  pin_t pin_gnd_out;
} chip_state_t;

static void update_buck(chip_state_t *chip) {
  bool on = (pin_read(chip->pin_vin) == HIGH) && (pin_read(chip->pin_gnd) == LOW);
  pin_write(chip->pin_5v_out, on ? HIGH : LOW);
  pin_write(chip->pin_gnd_out, LOW);
}

static void on_pin_change(void *user_data, pin_t pin, uint32_t value) {
  (void)pin;
  (void)value;
  update_buck((chip_state_t *)user_data);
}

void chip_init(void) {
  chip_state_t *chip = (chip_state_t *)malloc(sizeof(chip_state_t));
  chip->pin_vin = pin_init("VIN", INPUT_PULLDOWN);
  chip->pin_gnd = pin_init("GND", INPUT);
  chip->pin_5v_out = pin_init("5V_OUT", OUTPUT_LOW);
  chip->pin_gnd_out = pin_init("GND_OUT", OUTPUT_LOW);

  const pin_watch_config_t watch = {
    .edge = BOTH,
    .pin_change = on_pin_change,
    .user_data = chip,
  };
  pin_watch(chip->pin_vin, &watch);
  pin_watch(chip->pin_gnd, &watch);
  update_buck(chip);
}
