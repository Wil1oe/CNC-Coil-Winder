#ifndef CARRIAGE_HOMING_SEQUENCE_H
#define CARRIAGE_HOMING_SEQUENCE_H

#include "pin_control.h"
#include "esp_rom_sys.h"

/// @brief The homing sequence for the carriage
/// @param motor_pin_bundle The gpio bundle made for the carriage motor
/// @param limit_switch_pin_bundle The gpio bundle made for the limit switches
/// @return The number of steps between home and far
uint32_t home_carraige(gpio_bundle motor_pin_bundle, gpio_bundle limit_switch_pin_bundle);

#endif