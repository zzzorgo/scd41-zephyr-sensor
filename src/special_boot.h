#pragma once

#include <stdint.h>

enum special_boot_mode {
	SPECIAL_BOOT_NORMAL = 0,
	SPECIAL_BOOT_CALIBRATION = 1,
};

/*
 * Increment the persistent boot counter, wait for the power-cycle window, and
 * clear it. Returns a special_boot_mode or a negative errno value.
 */
int special_boot_detect(uint32_t required_boots, uint32_t window_ms);
