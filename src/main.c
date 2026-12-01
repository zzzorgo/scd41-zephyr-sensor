#include <zephyr/types.h>
#include <stddef.h>
// #include <zephyr/sys/printk.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/sensor/scd4x.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/poweroff.h>
#include <zephyr/sys/reboot.h>

#include "bluetoothExposure.h"
#include "battery.h"
#include "special_boot.h"

LOG_MODULE_REGISTER(sensor_app);

static const struct device *const scd_sensor = DEVICE_DT_GET(DT_ALIAS(scd41));
static const struct device *const bme_sensor = DEVICE_DT_GET(DT_ALIAS(bme280));
static const struct i2c_dt_spec bme_i2c = I2C_DT_SPEC_GET(DT_ALIAS(bme280));

#define ADVERTISING_TIME        K_SECONDS(2)
#define BATTERY_CHECK_INTERVAL_MS (60LL * 60LL * 1000LL)
#define SHUTDOWN_VOLTAGE        3.4f

#define SPECIAL_BOOT_COUNT              3
#define SPECIAL_BOOT_WINDOW_MS          3000
#define CALIBRATION_REFERENCE_PPM       420
#define CALIBRATION_DURATION_MS         (7LL * 60LL * 1000LL)
#define CALIBRATION_SAMPLE_INTERVAL_MS  (60LL * 1000LL)
#define CALIBRATION_RESULT_TIME         K_SECONDS(15)

#define BME280_REG_CTRL_MEAS    0xF4
#define BME280_MODE_MASK        0x03


#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/crc.h>

enum scd4x_model_t {
	SCD4X_MODEL_SCD40,
	SCD4X_MODEL_SCD41,
};

enum scd4x_mode_t {
	SCD4X_MODE_NORMAL,
	SCD4X_MODE_LOW_POWER,
	SCD4X_MODE_SINGLE_SHOT,
};

struct scd4x_config {
	struct i2c_dt_spec bus;
	enum scd4x_model_t model;
	enum scd4x_mode_t mode;
};

struct scd4x_data {
	uint16_t temp_sample;
	uint16_t humi_sample;
	uint16_t co2_sample;
};

struct cmds_t {
	uint16_t cmd;
	uint16_t cmd_duration_ms;
};

#define SCD4X_CMD_REINIT                         0
#define SCD4X_CMD_START_PERIODIC_MEASUREMENT     1
#define SCD4X_CMD_STOP_PERIODIC_MEASUREMENT      2
#define SCD4X_CMD_READ_MEASUREMENT               3
#define SCD4X_CMD_SET_TEMPERATURE_OFFSET         4
#define SCD4X_CMD_GET_TEMPERATURE_OFFSET         5
#define SCD4X_CMD_SET_SENSOR_ALTITUDE            6
#define SCD4X_CMD_GET_SENSOR_ALTITUDE            7
#define SCD4X_CMD_SET_AMBIENT_PRESSURE           8
#define SCD4X_CMD_GET_AMBIENT_PRESSURE           9
#define SCD4X_CMD_FORCED_RECALIB                 10
#define SCD4X_CMD_SET_AUTOMATIC_CALIB_ENABLE     11
#define SCD4X_CMD_GET_AUTOMATIC_CALIB_ENABLE     12
#define SCD4X_CMD_LOW_POWER_PERIODIC_MEASUREMENT 13
#define SCD4X_CMD_GET_DATA_READY_STATUS          14
#define SCD4X_CMD_PERSIST_SETTINGS               15
#define SCD4X_CMD_SELF_TEST                      16
#define SCD4X_CMD_FACTORY_RESET                  17
#define SCD4X_CMD_MEASURE_SINGLE_SHOT            18
#define SCD4X_CMD_MEASURE_SINGLE_SHOT_RHT        19
#define SCD4X_CMD_POWER_DOWN                     20
#define SCD4X_CMD_WAKE_UP                        21
#define SCD4X_CMD_SET_SELF_CALIB_INITIAL_PERIOD  22
#define SCD4X_CMD_GET_SELF_CALIB_INITIAL_PERIOD  23
#define SCD4X_CMD_SET_SELF_CALIB_STANDARD_PERIOD 24
#define SCD4X_CMD_GET_SELF_CALIB_STANDARD_PERIOD 25

#define SCD4X_AMBIENT_PRESSURE_IDX_MAX   1200

#define SCD4X_MAX_TEMP 175
#define SCD4X_MIN_TEMP -45

#define SCD4X_CRC_POLY 0x31
#define SCD4X_CRC_INIT 0xFF

const struct cmds_t scd4x_cmds_MULTI[] = {
	{0x3646, 30},   {0x21B1, 0},  {0x3F86, 500}, {0xEC05, 1},   {0x241D, 1},     {0x2318, 1},
	{0x2427, 1},    {0x2322, 1},  {0xE000, 1},   {0xE000, 1},   {0x362F, 400},   {0x2416, 1},
	{0x2313, 1},    {0x21AC, 0},  {0xE4B8, 1},   {0x3615, 800}, {0x3639, 10000}, {0x3632, 1200},
	{0x219D, 5000}, {0x2196, 50}, {0x36E0, 1},   {0x36F6, 30},  {0x2445, 1},     {0x2340, 1},
	{0x244E, 1},    {0x234B, 1},
};

static uint8_t scd4x_calc_crc(uint16_t value)
{
	uint8_t buf[2];

	sys_put_be16(value, buf);

	return crc8(buf, 2, SCD4X_CRC_POLY, SCD4X_CRC_INIT, false);
}

static int scd4x_write_command(const struct device *dev, uint8_t cmd)
{
	const struct scd4x_config *cfg = dev->config;
	uint8_t tx_buf[2];
	int ret;

	sys_put_be16(scd4x_cmds_MULTI[cmd].cmd, tx_buf);

	ret = i2c_write_dt(&cfg->bus, tx_buf, sizeof(tx_buf));

	if (scd4x_cmds_MULTI[cmd].cmd_duration_ms) {
		k_msleep(scd4x_cmds_MULTI[cmd].cmd_duration_ms);
	}

	return ret;
}

static int scd4x_write_reg(const struct device *dev, uint8_t cmd, uint16_t *data, uint8_t data_size)
{
	const struct scd4x_config *cfg = dev->config;
	int ret;
	uint8_t tx_buf[((data_size * 3) + 2)];

	sys_put_be16(scd4x_cmds_MULTI[cmd].cmd, tx_buf);

	uint8_t tx_buf_pos = 2;

	for (uint8_t i = 0; i < data_size; i++) {
		sys_put_be16(data[i], &tx_buf[tx_buf_pos]);
		tx_buf_pos += 2;
		tx_buf[tx_buf_pos++] = scd4x_calc_crc(data[i]);
	}

	ret = i2c_write_dt(&cfg->bus, tx_buf, sizeof(tx_buf));
	if (ret < 0) {
		 //printk("Failed to write i2c data.");
		return ret;
	}

	if (scd4x_cmds_MULTI[cmd].cmd_duration_ms) {
		k_msleep(scd4x_cmds_MULTI[cmd].cmd_duration_ms);
	}
	return 0;
}

static int scd4x_read_reg(const struct device *dev, uint8_t *rx_buf,
			  uint8_t rx_buf_size)
{
	const struct scd4x_config *cfg = dev->config;
	int ret = i2c_read_dt(&cfg->bus, rx_buf, rx_buf_size);

	if (ret < 0) {
		return ret;
	}

	for (uint8_t i = 0; i < (rx_buf_size / 3); i++) {
		uint16_t value = sys_get_be16(&rx_buf[i * 3]);

		if (scd4x_calc_crc(value) != rx_buf[(i * 3) + 2]) {
			return -EIO;
		}
	}

	return 0;
}

int wakeup_scd41(const struct device *dev)
{
	/*send wake up command twice because of an expected nack return in power down mode*/
	scd4x_write_command(dev, SCD4X_CMD_WAKE_UP);
	int ret = scd4x_write_command(dev, SCD4X_CMD_WAKE_UP);
	if (ret < 0) {
		 //printk("Failed write wake_up command.");
		return ret;
	}

	return 0;
}

int power_down_scd41(const struct device *dev) 
{
	int ret = scd4x_write_command(dev, SCD4X_CMD_POWER_DOWN);
	if (ret < 0) {
		 //printk("Failed to write power_down command.");
		return ret;
	}

	return 0;
}

static int force_recalibration_scd41(const struct device *dev,
				     uint16_t target_concentration,
				     uint16_t *frc_correction)
{
	uint8_t rx_buf[3];
	int power_down_ret;
	int ret;

	/*
	 * Calibration conditioning deliberately leaves the sensor awake and idle
	 * after its final single shot. Sensirion then requires
	 * stop_periodic_measurement and its full 500 ms completion time before FRC.
	 */
	LOG_INF("FRC: SCD41 remained awake and idle after conditioning");
	LOG_INF("FRC: issuing required stop command and waiting 500 ms");
	ret = scd4x_write_command(dev, SCD4X_CMD_STOP_PERIODIC_MEASUREMENT);
	if (ret < 0) {
		LOG_ERR("FRC: stop command failed: %d", ret);
		goto power_down;
	}

	LOG_INF("FRC: sending %u ppm reference", target_concentration);
	ret = scd4x_write_reg(dev, SCD4X_CMD_FORCED_RECALIB,
			       &target_concentration, 1);
	if (ret < 0) {
		LOG_ERR("FRC: command write failed: %d", ret);
		goto power_down;
	}

	ret = scd4x_read_reg(dev, rx_buf, sizeof(rx_buf));
	if (ret < 0) {
		LOG_ERR("FRC: response read or CRC check failed: %d", ret);
		goto power_down;
	}

	*frc_correction = sys_get_be16(rx_buf);
	LOG_INF("FRC: raw response=0x%04x", *frc_correction);
	if (*frc_correction == UINT16_MAX) {
		LOG_ERR("FRC: sensor rejected calibration as not sufficiently conditioned");
		ret = -EIO;
		goto power_down;
	}

	*frc_correction -= 0x8000;
	ret = 0;

power_down:
	power_down_ret = power_down_scd41(dev);
	if (power_down_ret < 0) {
		LOG_WRN("FRC: final sensor power-down failed: %d", power_down_ret);
		if (ret == 0) {
			ret = power_down_ret;
		}
	}

	return ret;
}

int _set_ambient_pressure_scd41(const struct device *dev, const struct sensor_value *val)
{
	int ret;

	uint16_t ambient_pressure = val->val1;

	ret = scd4x_write_reg(dev, SCD4X_CMD_SET_AMBIENT_PRESSURE, &ambient_pressure, 1);
	if (ret < 0) {
		 //printk("Failed to write set_ambient_pressure register.");
		return ret;
	}

	return 0;
}

int set_ambient_pressure_scd41(const struct device *dev, const struct sensor_value *val)
{
	if (val->val1 > SCD4X_AMBIENT_PRESSURE_IDX_MAX || val->val1 < 700) {
		return -EINVAL;
	}
	int ret = _set_ambient_pressure_scd41(dev, val);
	if (ret < 0) {
		 //printk("Failed to set ambient pressure.");
		return ret;
	}
	
	return 0;
}

static int scd4x_channel_get(const struct device *dev, enum sensor_channel chan,
			     struct sensor_value *val)
{
	const struct scd4x_data *data = dev->data;
	int64_t tmp_val;

	switch ((enum sensor_channel)chan) {
	case SENSOR_CHAN_AMBIENT_TEMP:
		/*Calculation from Datasheet*/
		tmp_val = data->temp_sample * SCD4X_MAX_TEMP;
		val->val1 = (int32_t)(tmp_val / 0xFFFF) + SCD4X_MIN_TEMP;
		val->val2 = ((tmp_val % 0xFFFF) * 1000000) / 0xFFFF;
		break;
	case SENSOR_CHAN_HUMIDITY:
		/*Calculation from Datasheet*/
		tmp_val = data->humi_sample * 100;
		val->val1 = (int32_t)(tmp_val / 0xFFFF);
		val->val2 = ((tmp_val % 0xFFFF) * 1000000) / 0xFFFF;
		break;
	case SENSOR_CHAN_CO2:
		val->val1 = data->co2_sample;
		val->val2 = 0;
		break;
	default:
		return -ENOTSUP;
	}
	return 0;
}

int get_co2_data_scd41(
	const struct device *dev,
	const struct sensor_value * pressure,
	struct sensor_value * co2_measurement
) {
	int ret;

	ret = wakeup_scd41(dev);
	if (ret < 0) {
		return ret;
	}

	ret = set_ambient_pressure_scd41(dev, pressure);
	if (ret < 0) {
		return ret;
	}

	ret = scd4x_write_command(dev, SCD4X_CMD_MEASURE_SINGLE_SHOT);
	if (ret < 0) {
		return ret;
	}

	ret = scd4x_channel_get(dev, SENSOR_CHAN_CO2, co2_measurement);
	if (ret < 0) {
		return ret;
	}

	ret = power_down_scd41(dev);
	if (ret < 0) {
		return ret;
	}

	return 0;
}

int round_to_integer(double number) {
	int result = (int)(number + (number >= 0 ? 0.5 : -0.5));
	return result;
}

int start_measuring(void)
{
	int ret;

	if (!device_is_ready(scd_sensor))
	{
		LOG_ERR("SCD41 %s is not ready", scd_sensor->name);
		return -1;
	}


	struct sensor_value auto_calibration = {
		.val1 = 0,
		.val2 = 0,
	};

	ret = sensor_attr_get(scd_sensor, SENSOR_CHAN_ALL,
			      SENSOR_ATTR_SCD4X_AUTOMATIC_CALIB_ENABLE,
			      &auto_calibration);
	if (ret < 0) {
		LOG_WRN("SCD41 automatic-calibration status read failed: %d", ret);
	}

	if (ret == 0 && auto_calibration.val1 != 0) {
		auto_calibration.val1 = 0;
		ret = sensor_attr_set(scd_sensor, SENSOR_CHAN_ALL,
				      SENSOR_ATTR_SCD4X_AUTOMATIC_CALIB_ENABLE,
				      &auto_calibration);
		if (ret < 0) {
			LOG_WRN("Disabling SCD41 automatic calibration failed: %d", ret);
		} else {
			LOG_INF("SCD41 automatic calibration disabled");
		}
	} else if (ret == 0) {
		LOG_INF("SCD41 automatic calibration already disabled");
	}

	if (!device_is_ready(bme_sensor))
	{
		LOG_ERR("BME280 %s is not ready", bme_sensor->name);
		return -1;
	}

	LOG_INF("Sensors ready: %s, %s", scd_sensor->name, bme_sensor->name);

	return 0;
}

int get_measurement_data(
	struct sensor_value *co2_measurement,
	struct sensor_value *temperature_measurement,
	struct sensor_value *pressure_measurement,
	struct sensor_value *humidity_measurement
) {
	int ret;

	LOG_INF("Measurement cycle started");

	ret = sensor_sample_fetch(bme_sensor);

	if (ret < 0)
	{
		LOG_ERR("BME280 sample fetch failed: %d", ret);
		return ret;
	}

	ret = sensor_channel_get(bme_sensor, SENSOR_CHAN_AMBIENT_TEMP, temperature_measurement);
	if (ret < 0) {
		return ret;
	}

	ret = sensor_channel_get(bme_sensor, SENSOR_CHAN_HUMIDITY, humidity_measurement);
	if (ret < 0) {
		return ret;
	}

	ret = sensor_channel_get(bme_sensor, SENSOR_CHAN_PRESS, pressure_measurement);
	if (ret < 0) {
		return ret;
	}

 	//printk("bme temp %d %d\n", temperature_measurement->val1, temperature_measurement->val2);
 	//printk("bme hum %d %d\n", humidity_measurement->val1, humidity_measurement->val2);
 	//printk("bme press %d %d\n", pressure_measurement->val1, pressure_measurement->val2);

	// pressure in hecto pascals for correct CO2 measurement
	int pressure_correction = pressure_measurement->val1 * 10 + round_to_integer(pressure_measurement->val2 / 100000.0);

	struct sensor_value correction = {
		.val1 = pressure_correction,
		.val2 = 0,
	};

	LOG_INF("BME280 sample ready; SCD41 pressure correction=%d hPa",
		 pressure_correction);

	ret = wakeup_scd41(scd_sensor);
	if (ret < 0) {
		LOG_ERR("SCD41 wake failed: %d", ret);
		return ret;
	}
	LOG_INF("SCD41 awake");

	ret = sensor_attr_set(scd_sensor, SENSOR_CHAN_CO2,
			      SENSOR_ATTR_SCD4X_AMBIENT_PRESSURE, &correction);
	if (ret < 0) {
		LOG_ERR("SCD41 pressure compensation failed: %d", ret);
		power_down_scd41(scd_sensor);
		return ret;
	}
	LOG_INF("SCD41 pressure compensation applied");

	LOG_INF("SCD41 single-shot fetch started (about 5 seconds)");
	ret = sensor_sample_fetch(scd_sensor);
	if (ret < 0)
	{
		LOG_ERR("SCD41 sample fetch failed: %d", ret);
		power_down_scd41(scd_sensor);
		return ret;
	}
	LOG_INF("SCD41 single-shot fetch completed; driver powered sensor down");

	ret = sensor_channel_get(scd_sensor, SENSOR_CHAN_CO2, co2_measurement);
	if (ret < 0) {
		LOG_ERR("SCD41 CO2 channel read failed: %d", ret);
		return ret;
	}

	/*
	 * In single-shot mode Zephyr's SCD4x driver powers the sensor down at the
	 * end of a successful sensor_sample_fetch(). Sending POWER_DOWN again is
	 * expected to NACK and would incorrectly turn a valid sample into -EIO.
	 */
	LOG_INF("measurement: CO2=%d ppm temp=%d.%06d C humidity=%d.%06d %% pressure=%d.%06d kPa",
		co2_measurement->val1,
		temperature_measurement->val1, temperature_measurement->val2,
		humidity_measurement->val1, humidity_measurement->val2,
		pressure_measurement->val1, pressure_measurement->val2);
	return 0;
}

static int get_calibration_measurement_data(
	struct sensor_value *co2_measurement,
	struct sensor_value *temperature_measurement,
	struct sensor_value *pressure_measurement,
	struct sensor_value *humidity_measurement)
{
	uint8_t rx_buf[9];
	uint16_t pressure_correction;
	int ret;

	LOG_INF("Calibration measurement cycle started; SCD41 remains awake");
	ret = sensor_sample_fetch(bme_sensor);
	if (ret < 0) {
		LOG_ERR("Calibration BME280 sample fetch failed: %d", ret);
		return ret;
	}

	ret = sensor_channel_get(bme_sensor, SENSOR_CHAN_AMBIENT_TEMP,
				 temperature_measurement);
	if (ret < 0) {
		LOG_ERR("Calibration BME280 temperature read failed: %d", ret);
		return ret;
	}

	ret = sensor_channel_get(bme_sensor, SENSOR_CHAN_HUMIDITY,
				 humidity_measurement);
	if (ret < 0) {
		LOG_ERR("Calibration BME280 humidity read failed: %d", ret);
		return ret;
	}

	ret = sensor_channel_get(bme_sensor, SENSOR_CHAN_PRESS,
				 pressure_measurement);
	if (ret < 0) {
		LOG_ERR("Calibration BME280 pressure read failed: %d", ret);
		return ret;
	}

	pressure_correction = pressure_measurement->val1 * 10 +
		round_to_integer(pressure_measurement->val2 / 100000.0);
	ret = scd4x_write_reg(scd_sensor, SCD4X_CMD_SET_AMBIENT_PRESSURE,
			       &pressure_correction, 1);
	if (ret < 0) {
		LOG_ERR("Calibration SCD41 pressure compensation failed: %d", ret);
		return ret;
	}

	LOG_INF("Calibration SCD41 single shot started; pressure=%u hPa",
		pressure_correction);
	ret = scd4x_write_command(scd_sensor, SCD4X_CMD_MEASURE_SINGLE_SHOT);
	if (ret < 0) {
		LOG_ERR("Calibration SCD41 single-shot command failed: %d", ret);
		return ret;
	}

	ret = scd4x_write_command(scd_sensor, SCD4X_CMD_READ_MEASUREMENT);
	if (ret < 0) {
		LOG_ERR("Calibration SCD41 read command failed: %d", ret);
		return ret;
	}

	ret = scd4x_read_reg(scd_sensor, rx_buf, sizeof(rx_buf));
	if (ret < 0) {
		LOG_ERR("Calibration SCD41 response read or CRC check failed: %d", ret);
		return ret;
	}

	co2_measurement->val1 = sys_get_be16(rx_buf);
	co2_measurement->val2 = 0;
	LOG_INF("Calibration single shot complete: CO2=%d ppm; sensor left idle",
		co2_measurement->val1);

	return 0;
}

static int update_measurement_advertisement(
	struct bt_le_ext_adv **advertisement,
	const struct sensor_value *co2_measurement,
	const struct sensor_value *temperature_measurement,
	const struct sensor_value *pressure_measurement,
	const struct sensor_value *humidity_measurement,
	uint8_t battery_charge)
{
	int16_t temp_bt_home = temperature_measurement->val1 * 100 +
		round_to_integer(temperature_measurement->val2 / 10000.0);
	int16_t humidity_bt_home = humidity_measurement->val1 * 100 +
		round_to_integer(humidity_measurement->val2 / 10000.0);
	int32_t pressure_bt_home = pressure_measurement->val1 * 1000 +
		round_to_integer(pressure_measurement->val2 / 1000.0);

	return update_service_data(advertisement, temp_bt_home,
				   humidity_bt_home, pressure_bt_home,
				   co2_measurement->val1, battery_charge);
}

static void shutdown_at_low_battery(void);

static int run_calibration(void)
{
	struct bt_le_ext_adv *advertisement = NULL;
	struct sensor_value co2_measurement;
	struct sensor_value temperature_measurement;
	struct sensor_value pressure_measurement;
	struct sensor_value humidity_measurement;
	int64_t calibration_started;
	int64_t next_measurement;
	uint8_t battery_charge;
	uint8_t valid_measurements = 0;
	uint16_t frc_correction;
	int ret;

	LOG_INF("Entered calibration routine; preparing continuous fast advertising");
	ret = prepare_bluetooth_advertising_mode(
		&advertisement, ADVERTISING_MODE_CALIBRATING);
	if (ret < 0) {
		LOG_ERR("Calibration Bluetooth setup failed: %d", ret);
		return ret;
	}

	ret = set_advertising_mode(&advertisement,
				   ADVERTISING_MODE_CALIBRATING);
	if (ret < 0) {
		LOG_ERR("Installing calibration advertising data failed: %d", ret);
		bt_disable();
		return ret;
	}

	ret = start_advertising(&advertisement);
	if (ret < 0) {
		LOG_ERR("Starting calibration advertising failed: %d", ret);
		bt_disable();
		return ret;
	}
	LOG_INF("Calibration status advertising is active as SCD41 CALIBRATING");

	float battery_voltage = read_battery_voltage();

	battery_charge = battery_voltage_to_percent(battery_voltage);
	LOG_INF("Calibration started: battery=%d mV (%u%%)",
		(int)(battery_voltage * 1000.0f), battery_charge);
	if (battery_voltage <= SHUTDOWN_VOLTAGE) {
		stop_advertising(&advertisement);
		shutdown_at_low_battery();
	}

	LOG_INF("Waking SCD41 once for uninterrupted calibration conditioning");
	ret = wakeup_scd41(scd_sensor);
	if (ret < 0) {
		LOG_ERR("Calibration SCD41 wake failed: %d", ret);
		goto calibration_finished;
	}
	LOG_INF("SCD41 will remain awake between all calibration single shots");

	calibration_started = k_uptime_get();
	next_measurement = calibration_started;

	while (next_measurement < calibration_started + CALIBRATION_DURATION_MS) {
		int64_t wait_ms = next_measurement - k_uptime_get();

		if (wait_ms > 0) {
			k_msleep((int32_t)wait_ms);
		}

		ret = get_calibration_measurement_data(
			&co2_measurement, &temperature_measurement,
			&pressure_measurement, &humidity_measurement);
		if (ret < 0) {
			LOG_ERR("Calibration measurement failed: %d", ret);
			power_down_scd41(scd_sensor);
			goto calibration_finished;
		}

		if (co2_measurement.val1 > 0) {
			valid_measurements++;
			LOG_INF("Calibration sample %u: %d ppm", valid_measurements,
				co2_measurement.val1);
			ret = update_measurement_advertisement(
				&advertisement, &co2_measurement,
				&temperature_measurement, &pressure_measurement,
				&humidity_measurement, battery_charge);
			if (ret < 0) {
				power_down_scd41(scd_sensor);
				goto calibration_finished;
			}
		}

		next_measurement += CALIBRATION_SAMPLE_INTERVAL_MS;
	}

	int64_t remaining_ms = calibration_started + CALIBRATION_DURATION_MS -
			       k_uptime_get();
	if (remaining_ms > 0) {
		k_msleep((int32_t)remaining_ms);
	}

	if (valid_measurements < 4) {
		LOG_ERR("Calibration has only %u valid measurements", valid_measurements);
		ret = -EIO;
		power_down_scd41(scd_sensor);
		goto calibration_finished;
	}

	LOG_INF("FRC conditioning complete: %u valid one-minute single shots over 7 minutes",
		valid_measurements);
	ret = force_recalibration_scd41(scd_sensor,
					 CALIBRATION_REFERENCE_PPM,
					 &frc_correction);
	if (ret == 0) {
		LOG_INF("Forced calibration succeeded; correction=%d ppm",
			(int16_t)frc_correction);
	} else {
		LOG_ERR("Forced calibration failed: %d", ret);
	}

calibration_finished:
	{
		int result_adv_ret = set_advertising_mode(
			&advertisement,
			ret == 0 ? ADVERTISING_MODE_CALIBRATION_OK :
				   ADVERTISING_MODE_CALIBRATION_FAILED);
		if (result_adv_ret < 0) {
			LOG_ERR("Installing calibration result advertising failed: %d",
				result_adv_ret);
		} else {
			LOG_INF("Advertising calibration result for 15 seconds: %s",
				ret == 0 ? "success" : "failure");
		}
	}
	k_sleep(CALIBRATION_RESULT_TIME);
	stop_advertising(&advertisement);
	bt_disable();
	sys_reboot(SYS_REBOOT_COLD);

	return ret;
}

static void shutdown_at_low_battery(void)
{
	LOG_WRN("Critical battery voltage; entering System OFF");
	/* Leave both sensors in their lowest-power state before System OFF. */
	power_down_scd41(scd_sensor);
	i2c_reg_update_byte_dt(&bme_i2c, BME280_REG_CTRL_MEAS,
			       BME280_MODE_MASK, 0);

	bt_disable();
	sys_poweroff();

	/* sys_poweroff() does not return, but keep the fallback safe. */
	while (1) {
		k_sleep(K_FOREVER);
	}
}

static uint32_t measurement_interval_minutes(uint8_t battery_charge)
{
	if (battery_charge > 60) {
		return 1;
	}
	if (battery_charge > 30) {
		return 2;
	}
	if (battery_charge > 10) {
		return 5;
	}

	return 30;
}

int main(void)
{
	LOG_INF("SCD41 sensor firmware starting");

	struct bt_le_ext_adv *advertisement = NULL;

	uint8_t battery_charge = 0;
	int64_t battery_measurement_due_ms = 0;
	bool boot_measurement_pending = true;
	LOG_INF("Checking rapid-power-cycle calibration entry");
	int boot_mode = special_boot_detect(SPECIAL_BOOT_COUNT,
					    SPECIAL_BOOT_WINDOW_MS);
	if (boot_mode < 0) {
		LOG_ERR("Boot-mode detection failed: %d", boot_mode);
	} else {
		LOG_INF("Boot mode: %s", boot_mode == SPECIAL_BOOT_CALIBRATION ?
			"calibration" : "normal");
	}

	if (start_measuring() < 0) {
		LOG_ERR("Sensor initialization failed");
		return -1;
	}

	if (boot_mode == SPECIAL_BOOT_CALIBRATION) {
		LOG_INF("Boot detector requested calibration mode");
		return run_calibration();
	}
	LOG_INF("Continuing into normal measurement mode");

	if (prepare_bluetooth_advertising_mode(
			&advertisement,
			boot_mode < 0 ? ADVERTISING_MODE_BOOT_ERROR :
					ADVERTISING_MODE_NORMAL) < 0) {
		LOG_ERR("Bluetooth initialization failed");
		return -1;
	}
	LOG_INF("Bluetooth advertising set ready");

	while (1) {
		struct sensor_value co2_measurement;
		struct sensor_value temperature_measurement;
		struct sensor_value pressure_measurement;
		struct sensor_value humidity_measurement;
		bool measure_battery =
			k_uptime_get() >= battery_measurement_due_ms;
		bool shutdown_required = false;

		if (measure_battery) {
			float battery_voltage = read_battery_voltage();

			battery_charge = battery_voltage_to_percent(battery_voltage);
			shutdown_required = battery_voltage <= SHUTDOWN_VOLTAGE;
			battery_measurement_due_ms = k_uptime_get() +
				BATTERY_CHECK_INTERVAL_MS;
			LOG_INF("battery=%d mV (%u%%)",
				(int)(battery_voltage * 1000.0f), battery_charge);
		}

		int ret;

		do {
			ret = get_measurement_data(
				&co2_measurement,
				&temperature_measurement,
				&pressure_measurement,
				&humidity_measurement);

			if (boot_measurement_pending && !shutdown_required &&
			    (ret < 0 || co2_measurement.val1 <= 0)) {
				if (ret < 0) {
					LOG_WRN("Initial measurement failed (%d); retrying", ret);
				} else {
					LOG_WRN("Initial CO2 value is %d; suppressing advertisement and retrying",
						co2_measurement.val1);
				}
				k_sleep(K_MSEC(30));
			}
		} while (boot_measurement_pending && !shutdown_required &&
			 (ret < 0 || co2_measurement.val1 <= 0));

		if (boot_measurement_pending && ret == 0 && co2_measurement.val1 > 0) {
			boot_measurement_pending = false;
			LOG_INF("Initial valid measurement acquired");
		}

		if (ret == 0 && co2_measurement.val1 > 0) {
			ret = update_measurement_advertisement(
				&advertisement,
				&co2_measurement,
				&temperature_measurement,
				&pressure_measurement,
				&humidity_measurement,
				battery_charge);

			if (ret < 0) {
				LOG_ERR("Updating advertisement failed: %d", ret);
			} else {
				LOG_INF("Advertisement payload updated; battery=%u%%",
					battery_charge);
				ret = start_advertising(&advertisement);
				if (ret < 0) {
					LOG_ERR("Starting advertisement failed: %d", ret);
				} else {
					LOG_INF("Advertising measurement for 2 seconds");
					k_sleep(ADVERTISING_TIME);
					ret = stop_advertising(&advertisement);
					if (ret < 0) {
						LOG_ERR("Stopping advertisement failed: %d", ret);
					} else {
						LOG_INF("Advertising stopped");
					}
				}
			}
		}

		if (shutdown_required) {
			shutdown_at_low_battery();
		}

		/* Timed System ON sleep preserves RAM and resumes at the next statement. */
		uint32_t sleep_minutes =
			measurement_interval_minutes(battery_charge);
		LOG_INF("Sleeping for %u minute(s); cached battery=%u%%",
			sleep_minutes, battery_charge);
		k_sleep(K_MINUTES(sleep_minutes));
	}

	return 0;
}
