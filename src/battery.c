#include <stdint.h>

#include <zephyr/kernel.h>

#include "battery.h"

#define BATTERY_EMPTY_VOLTAGE 3.7f
#define BATTERY_FULL_VOLTAGE  4.2f

float read_battery_voltage(void)
{
  volatile uint32_t raw_value = 0;

  // Configure SAADC
  NRF_SAADC->ENABLE = 1;
  NRF_SAADC->RESOLUTION = SAADC_RESOLUTION_VAL_12bit;
  
  NRF_SAADC->CH[0].CONFIG = 
    (SAADC_CH_CONFIG_GAIN_Gain1_4 << SAADC_CH_CONFIG_GAIN_Pos) |
    (SAADC_CH_CONFIG_MODE_SE << SAADC_CH_CONFIG_MODE_Pos) |
    (SAADC_CH_CONFIG_REFSEL_Internal << SAADC_CH_CONFIG_REFSEL_Pos);
  
  NRF_SAADC->CH[0].PSELP = SAADC_CH_PSELP_PSELP_VDDHDIV5;
  NRF_SAADC->CH[0].PSELN = SAADC_CH_PSELN_PSELN_NC;
  
  // Sample
  NRF_SAADC->RESULT.PTR = (uint32_t)(uintptr_t)&raw_value;
  NRF_SAADC->RESULT.MAXCNT = 1;

  NRF_SAADC->EVENTS_STARTED = 0;
  NRF_SAADC->TASKS_START = 1;
  while (!NRF_SAADC->EVENTS_STARTED);
  NRF_SAADC->EVENTS_STARTED = 0;

  NRF_SAADC->EVENTS_END = 0;
  NRF_SAADC->TASKS_SAMPLE = 1;
  while (!NRF_SAADC->EVENTS_END);
  NRF_SAADC->EVENTS_END = 0;

  NRF_SAADC->EVENTS_STOPPED = 0;
  NRF_SAADC->TASKS_STOP = 1;
  while (!NRF_SAADC->EVENTS_STOPPED);
  NRF_SAADC->EVENTS_STOPPED = 0;
  NRF_SAADC->ENABLE = 0;

  // Keep the original conversion: 1/4 gain, 0.6 V reference and VDDH/5 input.
  double raw_double = (double)raw_value;
  double step1 = raw_double * 2.4;
  double step2 = step1 / 4095.0;
  double vddh = 5.0 * step2;

  return (float)vddh;
}

uint8_t battery_voltage_to_percent(float voltage)
{
  float percentage = (voltage - BATTERY_EMPTY_VOLTAGE) * 100.0f /
                     (BATTERY_FULL_VOLTAGE - BATTERY_EMPTY_VOLTAGE);

  if (percentage <= 0.0f) {
    return 0;
  }
  if (percentage >= 100.0f) {
    return 100;
  }

  return (uint8_t)(percentage + 0.5f);
}
