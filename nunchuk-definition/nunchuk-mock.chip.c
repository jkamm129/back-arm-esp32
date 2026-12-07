// Wokwi Custom Chip - For docs and examples see:
// https://docs.wokwi.com/chips-api/getting-started
//
// SPDX-License-Identifier: MIT
// Copyright 2023 Jackson Kamm

#include "wokwi-api.h"
#include <stdio.h>
#include <stdlib.h>

enum {
  NUNCHUK_ADDRESS = 0x52,
  REPORT_SIZE = 6,
  ACCEL_X = 512,
  ACCEL_Y = 512,
  ACCEL_Z = 512,
};

typedef struct {
  uint32_t joystick_x_attr;
  uint32_t joystick_y_attr;
  uint32_t button_c_attr;
  uint32_t button_z_attr;
  uint8_t report[REPORT_SIZE];
  uint8_t read_index;
} chip_state_t;

static void update_report(chip_state_t *state) {
  state->report[0] = (uint8_t)attr_read(state->joystick_x_attr);
  state->report[1] = (uint8_t)attr_read(state->joystick_y_attr);
  state->report[2] = (uint8_t)(ACCEL_X >> 2);
  state->report[3] = (uint8_t)(ACCEL_Y >> 2);
  state->report[4] = (uint8_t)(ACCEL_Z >> 2);

  // Button bits are active-low; bits 2-7 carry the accelerometer low bits.
  state->report[5] = 0x03;
  if (attr_read(state->button_z_attr)) {
    state->report[5] &= (uint8_t)~0x01;
  }
  if (attr_read(state->button_c_attr)) {
    state->report[5] &= (uint8_t)~0x02;
  }
  state->report[5] |= (uint8_t)((ACCEL_X & 0x03) << 2);
  state->report[5] |= (uint8_t)((ACCEL_Y & 0x03) << 4);
  state->report[5] |= (uint8_t)((ACCEL_Z & 0x03) << 6);
  printf("report: %02X %02X %02X %02X %02X %02X\n",
       state->report[0], state->report[1], state->report[2],
       state->report[3], state->report[4], state->report[5]);
}

bool on_i2c_connect(void *user_data, uint32_t address, bool read) {
  chip_state_t *state = user_data;
  if (address != NUNCHUK_ADDRESS) {
    return false;
  }

  if (read) {
    update_report(state);
    state->read_index = 0;
  }
  return true;
}

uint8_t on_i2c_read(void *user_data) {
  chip_state_t *state = user_data;
  if (state->read_index >= REPORT_SIZE) {
    return 0xFF;
  }
  return state->report[state->read_index++];
}

bool on_i2c_write(void *user_data, uint8_t data) {
  // The library's init commands and 0x00 refresh command need no response data.
  (void)user_data;
  (void)data;
  return true;
}

void chip_init(void) {
  chip_state_t *chip = calloc(1, sizeof(*chip));
  if (chip == NULL) {
    printf("Failed to allocate Nunchuk state\n");
    return;
  }

  chip->joystick_x_attr = attr_init("joystickX", 127);
  chip->joystick_y_attr = attr_init("joystickY", 128);
  chip->button_c_attr = attr_init("buttonC", 0);
  chip->button_z_attr = attr_init("buttonZ", 0);

  i2c_config_t i2c = {
    .address = NUNCHUK_ADDRESS,
    .scl = pin_init("SCL", INPUT_PULLUP),
    .sda = pin_init("SDA", INPUT_PULLUP),
    .connect = on_i2c_connect,
    .read = on_i2c_read,
    .write = on_i2c_write,
    .user_data = chip,
  };
  i2c_init(&i2c);

  printf("Nunchuk Setup Complete!\n");
}
