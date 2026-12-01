#include <errno.h>

#include <zephyr/device.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/drivers/hwinfo.h>
#include <zephyr/kernel.h>
#include <zephyr/kvss/nvs.h>
#include <zephyr/logging/log.h>
#include <zephyr/storage/flash_map.h>

#include "special_boot.h"

LOG_MODULE_REGISTER(special_boot);

#define BOOT_COUNTER_ID 1

static struct nvs_fs boot_counter_fs;

#if defined(CONFIG_LOG)
static void log_reset_cause(void)
{
	uint32_t cause;
	int ret = hwinfo_get_reset_cause(&cause);

	if (ret < 0) {
		LOG_WRN("Reset-cause read failed: %d", ret);
		return;
	}

	LOG_INF("Reset cause=0x%08x: pin=%u software=%u brownout=%u POR=%u watchdog=%u bootloader=%u",
		cause, !!(cause & RESET_PIN), !!(cause & RESET_SOFTWARE),
		!!(cause & RESET_BROWNOUT), !!(cause & RESET_POR),
		!!(cause & RESET_WATCHDOG), !!(cause & RESET_BOOTLOADER));
}
#else
static inline void log_reset_cause(void)
{
}
#endif

static int boot_counter_mount(void)
{
	struct flash_pages_info page_info;
	int ret;

	boot_counter_fs.flash_device = PARTITION_DEVICE(storage_partition);
	if (!device_is_ready(boot_counter_fs.flash_device)) {
		LOG_ERR("NVS flash device is not ready");
		return -ENODEV;
	}

	boot_counter_fs.offset = PARTITION_OFFSET(storage_partition);
	ret = flash_get_page_info_by_offs(boot_counter_fs.flash_device,
					  boot_counter_fs.offset, &page_info);
	if (ret < 0) {
		return ret;
	}

	boot_counter_fs.sector_size = page_info.size;
	boot_counter_fs.sector_count =
		PARTITION_SIZE(storage_partition) / page_info.size;
	if (boot_counter_fs.sector_count < 2) {
		LOG_ERR("NVS storage has only %u sector(s)",
			boot_counter_fs.sector_count);
		return -EINVAL;
	}

	LOG_INF("Mounting boot-counter NVS: device=%s offset=0x%lx sector=%u count=%u",
		boot_counter_fs.flash_device->name,
		(unsigned long)boot_counter_fs.offset,
		(unsigned int)boot_counter_fs.sector_size,
		(unsigned int)boot_counter_fs.sector_count);

	return nvs_mount(&boot_counter_fs);
}

static int boot_counter_write(uint32_t value)
{
	int ret = nvs_write(&boot_counter_fs, BOOT_COUNTER_ID, &value,
			    sizeof(value));

	return ret < 0 ? ret : 0;
}

int special_boot_detect(uint32_t required_boots, uint32_t window_ms)
{
	uint32_t counter = 0;
	uint32_t stored_counter;
	int ret;

	LOG_INF("Calibration-entry detection started: required boots=%u window=%u ms",
		required_boots, window_ms);
	log_reset_cause();

	if (required_boots == 0 || window_ms == 0) {
		LOG_ERR("Invalid calibration-entry configuration");
		return -EINVAL;
	}

	ret = boot_counter_mount();
	if (ret < 0) {
		LOG_ERR("NVS mount failed: %d", ret);
		return ret;
	}

	ret = nvs_read(&boot_counter_fs, BOOT_COUNTER_ID, &counter,
		       sizeof(counter));
	if (ret == -ENOENT) {
		counter = 0;
		LOG_INF("No stored boot counter; starting at zero");
	} else if (ret < 0) {
		LOG_ERR("NVS boot-counter read failed: %d", ret);
		return ret;
	} else if (ret != sizeof(counter)) {
		LOG_ERR("NVS boot-counter size mismatch: got %d expected %u",
			ret, (unsigned int)sizeof(counter));
		return -EIO;
	} else {
		LOG_INF("Stored boot counter=%u", counter);
	}

	stored_counter = counter;
	if (counter < UINT32_MAX) {
		counter++;
	}
	LOG_INF("Boot counter increment: %u -> %u", stored_counter, counter);

	ret = boot_counter_write(counter);
	if (ret < 0) {
		LOG_ERR("NVS boot-counter write failed: %d", ret);
		return ret;
	}
	LOG_INF("Boot counter %u committed to flash", counter);

	/* Cutting power during this window leaves the incremented value in NVS. */
	if (counter >= required_boots) {
		LOG_INF("Calibration threshold reached (%u/%u); keep power on",
			counter, required_boots);
	} else {
		LOG_INF("Calibration sequence progress %u/%u; power off within %u ms to continue",
			counter, required_boots, window_ms);
	}
	LOG_INF("Waiting for calibration-entry window to expire");
	k_sleep(K_MSEC(window_ms));
	LOG_INF("Calibration-entry window expired; device stayed powered");

	ret = boot_counter_write(0);
	if (ret < 0) {
		LOG_ERR("NVS boot-counter clear failed: %d", ret);
		return ret;
	}
	LOG_INF("Boot counter cleared after completed window");

	if (counter >= required_boots) {
		LOG_INF("Calibration mode selected");
		return SPECIAL_BOOT_CALIBRATION;
	}

	LOG_INF("Normal mode selected; only %u/%u rapid boots detected",
		counter, required_boots);
	return SPECIAL_BOOT_NORMAL;
}
