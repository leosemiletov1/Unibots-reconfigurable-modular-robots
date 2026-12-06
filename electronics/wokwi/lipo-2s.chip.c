#include "wokwi-api.h"
#include <stdlib.h>

typedef struct {
  pin_t pin_vplus;
  pin_t pin_gnd;
  uint32_t voltage_attr;
} chip_state_t;

void chip_init(void) {
  chip_state_t *chip = (chip_state_t *)malloc(sizeof(chip_state_t));
  chip->pin_vplus = pin_init("V+", OUTPUT_HIGH);
  chip->pin_gnd = pin_init("GND", OUTPUT_LOW);
  chip->voltage_attr = attr_init_float("voltage", 7.4f);
}
