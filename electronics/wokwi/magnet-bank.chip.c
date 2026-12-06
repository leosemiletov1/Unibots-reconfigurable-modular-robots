#include "wokwi-api.h"
#include <stdlib.h>
#include <stdbool.h>

typedef struct {
  pin_t pin_mplus;
  pin_t neg_pins[4];
  pin_t led_pins[4];
} chip_state_t;

static void update_coils(chip_state_t *chip) {
  bool sup = (pin_read(chip->pin_mplus) == HIGH);
  for (int i = 0; i < 4; i++) {
    bool active = sup && (pin_read(chip->neg_pins[i]) == LOW);
    pin_write(chip->led_pins[i], active ? HIGH : LOW);
  }
}

static void on_pin_change(void *user_data, pin_t pin, uint32_t value) {
  (void)pin;
  (void)value;
  update_coils((chip_state_t *)user_data);
}

void chip_init(void) {
  chip_state_t *chip = (chip_state_t *)malloc(sizeof(chip_state_t));
  chip->pin_mplus = pin_init("M+", INPUT_PULLDOWN);

  const char *neg_names[4] = {"PY-", "NY-", "PZ-", "NZ-"};
  const char *led_names[4] = {"LED_PY", "LED_NY", "LED_PZ", "LED_NZ"};

  const pin_watch_config_t watch = {
    .edge = BOTH,
    .pin_change = on_pin_change,
    .user_data = chip,
  };
  pin_watch(chip->pin_mplus, &watch);

  for (int i = 0; i < 4; i++) {
    chip->neg_pins[i] = pin_init(neg_names[i], INPUT_PULLUP);
    chip->led_pins[i] = pin_init(led_names[i], OUTPUT_LOW);
    pin_watch(chip->neg_pins[i], &watch);
  }
  update_coils(chip);
}
