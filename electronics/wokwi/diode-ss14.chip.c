#include "wokwi-api.h"
#include <stdlib.h>

typedef struct {
  pin_t pin_a;
  pin_t pin_k;
} chip_state_t;

static void on_anode_change(void *user_data, pin_t pin, uint32_t value) {
  (void)pin;
  chip_state_t *chip = (chip_state_t *)user_data;
  if (value == HIGH) {
    pin_mode(chip->pin_k, OUTPUT_HIGH);
  } else {
    pin_mode(chip->pin_k, INPUT);
  }
}

void chip_init(void) {
  chip_state_t *chip = (chip_state_t *)malloc(sizeof(chip_state_t));
  chip->pin_a = pin_init("A", INPUT_PULLDOWN);
  chip->pin_k = pin_init("K", INPUT);

  const pin_watch_config_t watch = {
    .edge = BOTH,
    .pin_change = on_anode_change,
    .user_data = chip,
  };
  pin_watch(chip->pin_a, &watch);
  on_anode_change(chip, chip->pin_a, pin_read(chip->pin_a));
}
