#include "wokwi-api.h"
#include <stdlib.h>
#include <stdbool.h>

typedef struct {
  pin_t pin_vbat;
  pin_t pin_gnd;
  pin_t pin_mplus;
  pin_t in_pins[4];
  pin_t out_pins[4];
} chip_state_t;

static void update_outputs(chip_state_t *chip) {
  bool vbat_ok = (pin_read(chip->pin_vbat) == HIGH);
  if (vbat_ok) {
    pin_mode(chip->pin_mplus, OUTPUT_HIGH);
  } else {
    pin_mode(chip->pin_mplus, INPUT);
  }

  for (int i = 0; i < 4; i++) {
    if (pin_read(chip->in_pins[i]) == HIGH) {
      // N-MOSFET conducts low-side drain to GND
      pin_mode(chip->out_pins[i], OUTPUT_LOW);
    } else {
      // N-MOSFET open-drain Hi-Z (flyback diode protects off transient)
      pin_mode(chip->out_pins[i], INPUT_PULLUP);
    }
  }
}

static void on_pin_change(void *user_data, pin_t pin, uint32_t value) {
  (void)pin;
  (void)value;
  update_outputs((chip_state_t *)user_data);
}

void chip_init(void) {
  chip_state_t *chip = (chip_state_t *)malloc(sizeof(chip_state_t));
  chip->pin_vbat  = pin_init("VBAT", INPUT_PULLDOWN);
  chip->pin_gnd   = pin_init("GND", INPUT);
  chip->pin_mplus = pin_init("M+", INPUT);

  const char *in_names[4]  = {"IN0", "IN1", "IN2", "IN3"};
  const char *out_names[4] = {"M0-", "M1-", "M2-", "M3-"};

  const pin_watch_config_t watch = {
    .edge = BOTH,
    .pin_change = on_pin_change,
    .user_data = chip,
  };
  pin_watch(chip->pin_vbat, &watch);

  for (int i = 0; i < 4; i++) {
    chip->in_pins[i]  = pin_init(in_names[i], INPUT_PULLDOWN);
    chip->out_pins[i] = pin_init(out_names[i], INPUT_PULLUP);
    pin_watch(chip->in_pins[i], &watch);
  }
  update_outputs(chip);
}
