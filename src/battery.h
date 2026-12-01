#pragma once

#include <stdint.h>

float read_battery_voltage(void);
uint8_t battery_voltage_to_percent(float voltage);
