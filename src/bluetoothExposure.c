#include "bluetoothExposure.h"

#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(bluetooth_exposure);

#define SERVICE_DATA_LEN 18
#define SERVICE_UUID 0xfcd2

#define CALIBRATION_ADV_PARAM BT_LE_ADV_PARAM(BT_LE_ADV_OPT_EXT_ADV, \
					      BT_GAP_ADV_FAST_INT_MIN_2, \
					      BT_GAP_ADV_FAST_INT_MAX_2, NULL)

static const char normal_name[] = CONFIG_BT_DEVICE_NAME;
static const char calibrating_name[] = "SCD41 CALIBRATING";
static const char calibration_ok_name[] = "SCD41 CAL OK";
static const char calibration_failed_name[] = "SCD41 CAL FAILED";
static const char boot_error_name[] = "SCD41 BOOT ERROR";

enum bt_sample_adv_evt {
	BT_SAMPLE_EVT_CONNECTED,
	BT_SAMPLE_EVT_DISCONNECTED,
	BT_SAMPLE_EVT_MAX,
};

enum bt_sample_adv_st {
	BT_SAMPLE_ST_ADV,
	BT_SAMPLE_ST_CONNECTED,
};

static volatile enum bt_sample_adv_st app_st = BT_SAMPLE_ST_ADV;

static struct k_poll_signal poll_sig = K_POLL_SIGNAL_INITIALIZER(poll_sig);

static uint8_t service_data[SERVICE_DATA_LEN] = {
	BT_UUID_16_ENCODE(SERVICE_UUID),
	0x40,   /* BTHome Device Information */
	0x02,	/* Temperature */
	0xc4,	/* Low byte */
	0x00,   /* High byte */
	0x03,	/* Humidity */
	0xbf,	/* 50.55%  low byte*/
	0x13,   /* 50.55%  high byte*/
	0x04,   /* Preassure hPa */
	0x00,   /* byte 1 */
	0x00,   /* byte 2 */
	0x00,   /* byte 3 */
	0x12,   /* CO2 */
	0x00,   /* byte 1 */
	0x00,   /* byte 2 */
	0x01,   /* Battery */
	0x00    /* byte 1 */
};

// static struct bt_data ad[] = {
static struct bt_data advertisement_payload[] = {
	BT_DATA(BT_DATA_NAME_COMPLETE, normal_name, sizeof(normal_name) - 1),
	BT_DATA(BT_DATA_SVC_DATA16, service_data, ARRAY_SIZE(service_data))
};

static void select_advertising_name(enum advertising_mode mode)
{
	const char *name = normal_name;
	size_t name_len = sizeof(normal_name) - 1;

	switch (mode) {
	case ADVERTISING_MODE_CALIBRATING:
		name = calibrating_name;
		name_len = sizeof(calibrating_name) - 1;
		break;
	case ADVERTISING_MODE_CALIBRATION_OK:
		name = calibration_ok_name;
		name_len = sizeof(calibration_ok_name) - 1;
		break;
	case ADVERTISING_MODE_CALIBRATION_FAILED:
		name = calibration_failed_name;
		name_len = sizeof(calibration_failed_name) - 1;
		break;
	case ADVERTISING_MODE_BOOT_ERROR:
		name = boot_error_name;
		name_len = sizeof(boot_error_name) - 1;
		break;
	case ADVERTISING_MODE_NORMAL:
	default:
		break;
	}

	advertisement_payload[0].data = (const uint8_t *)name;
	advertisement_payload[0].data_len = name_len;
}

int _start_advertising(struct bt_le_ext_adv *full_advertisement)
{
	int err;

// 	printk("Starting Extended Advertising\n");
	err = bt_le_ext_adv_start(full_advertisement, BT_LE_EXT_ADV_START_DEFAULT);
	if (err) {
		LOG_ERR("Failed to start extended advertising: %d", err);
	}

	return err;
}

int prepare_bluetooth_advertising(struct bt_le_ext_adv **full_advertisement)
{
	return prepare_bluetooth_advertising_mode(full_advertisement,
						  ADVERTISING_MODE_NORMAL);
}

int prepare_bluetooth_advertising_mode(
	struct bt_le_ext_adv **full_advertisement,
	enum advertising_mode mode
)
{
	int err;

	select_advertising_name(mode);
	LOG_INF("Preparing advertising mode=%d payload=%u bytes",
		mode, (unsigned int)(advertisement_payload[0].data_len +
		advertisement_payload[1].data_len + 4));
	if (mode == ADVERTISING_MODE_CALIBRATING ||
	    mode == ADVERTISING_MODE_CALIBRATION_OK ||
	    mode == ADVERTISING_MODE_CALIBRATION_FAILED) {
		err = bt_enable(NULL);
		if (err) {
			LOG_ERR("Bluetooth initialization failed: %d", err);
			return err;
		}

		err = bt_le_ext_adv_create(CALIBRATION_ADV_PARAM, NULL,
					   full_advertisement);
		if (err) {
			LOG_ERR("Creating calibration advertising set failed: %d", err);
			return err;
		}

		LOG_INF("Calibration advertising set created");
		return 0;
	}

	err = bt_enable(NULL);

	if (err) {
		LOG_ERR("Bluetooth initialization failed: %d", err);
		return err;
	}

	err = bt_le_ext_adv_create(BT_LE_EXT_ADV_CONN, NULL, full_advertisement);

// 	printk("full_advertisement %p\n", (void*) full_advertisement);

	if (err) {
		LOG_ERR("Failed to create advertising set: %d", err);
		return err;
	}

	return 0;
}

int set_advertising_mode(
	struct bt_le_ext_adv **full_advertisement,
	enum advertising_mode mode
)
{
	select_advertising_name(mode);
	int err = bt_le_ext_adv_set_data(*full_advertisement,
					 advertisement_payload,
					 ARRAY_SIZE(advertisement_payload), NULL, 0);

	if (err) {
		LOG_ERR("Setting advertising mode %d data failed: %d", mode, err);
		return err;
	}

	LOG_INF("Advertising mode %d data installed", mode);
	return 0;
}

int start_advertising(struct bt_le_ext_adv **full_advertisement)
{
	int err = _start_advertising(*full_advertisement);

	if (err) {
		return err;
	}

	return 0;
}

int stop_advertising(struct bt_le_ext_adv **full_advertisement)
{
	int err = bt_le_ext_adv_stop(*full_advertisement);

	if (err) {
		return err;
	}

	return 0;
}

int update_service_data(
	struct bt_le_ext_adv **full_advertisement,
	int16_t temp_bt_home,
	int16_t humidity_bt_home,
	int32_t pressure_bt_home,
	int32_t co2_bt_home,
	uint8_t battery_charge
)
{
	int err;

	service_data[4] = temp_bt_home & 0xFF;
	service_data[5] = (temp_bt_home >> 8) & 0xFF;

	service_data[7] = humidity_bt_home & 0xFF;
	service_data[8] = (humidity_bt_home >> 8) & 0xFF;

	service_data[10] = pressure_bt_home & 0xFF;
	service_data[11] = (pressure_bt_home >> 8) & 0xFF;
	service_data[12] = (pressure_bt_home >> 16) & 0xFF;

	service_data[14] = co2_bt_home & 0xFF;
	service_data[15] = (co2_bt_home >> 8) & 0xFF;

	service_data[17] = battery_charge;

	err = bt_le_ext_adv_set_data(*full_advertisement, advertisement_payload, ARRAY_SIZE(advertisement_payload), NULL, 0);

	if (err) {
		LOG_ERR("Failed to update advertising data: %d", err);
		return err;
	}

	return 0;
}
