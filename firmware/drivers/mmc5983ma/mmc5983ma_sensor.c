/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Zephyr sensor driver for the MEMSIC MMC5983MA magnetometer on SPI.
 * Section names refer to the datasheet Rev A (4/3/2019).
 *
 * Every sample is the difference of two measurements, one after a SET and one
 * after a RESET pulse, see "Using SET and RESET to remove bridge offset". The
 * pulses flip the sensing polarity, so the bridge offset, which drifts with the
 * temperature, cancels. They also restore the sensor after a field of more than
 * 10 G. sensor_sample_fetch() blocks for about 20 ms.
 *
 * The channels are the axes of the datasheet, in gauss. They form a LEFT-handed
 * coordinate system.
 */

#define DT_DRV_COMPAT memsic_mmc5983ma

#include <errno.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/__assert.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(mmc5983ma, CONFIG_SENSOR_LOG_LEVEL);

#define MMC5983MA_SPI_READ BIT(7)

#define MMC5983MA_REG_XOUT0      0x00
#define MMC5983MA_REG_STATUS     0x08
#define MMC5983MA_REG_CTRL0      0x09
#define MMC5983MA_REG_CTRL1      0x0A
#define MMC5983MA_REG_PRODUCT_ID 0x2F

#define MMC5983MA_STATUS_MEAS_M_DONE BIT(0)

/* The control registers are write-only, all their bits are 0 after a reset */
#define MMC5983MA_CTRL0_TM_M   BIT(0)
#define MMC5983MA_CTRL0_SET    BIT(3)
#define MMC5983MA_CTRL0_RESET  BIT(4)
#define MMC5983MA_CTRL1_SW_RST BIT(7)

#define MMC5983MA_PRODUCT_ID 0x30

/* Power-on time after SW_RST: 10 ms */
#define MMC5983MA_RESET_TIME K_MSEC(15)
/* The pulse takes 500 ns, the rest recharges the capacitor on the CAP pin */
#define MMC5983MA_PULSE_TIME K_MSEC(1)
/* BW = 00, the reset value: 100 Hz bandwidth, 0.4 mG RMS noise */
#define MMC5983MA_MEASUREMENT_TIME K_MSEC(8)
#define MMC5983MA_POLL_INTERVAL    K_MSEC(1)
#define MMC5983MA_POLL_COUNT       10

/* Xout0 to XYZout2 */
#define MMC5983MA_DATA_LEN 7
#define MMC5983MA_RAW_MAX  BIT_MASK(18)

/*
 * 16384 counts/G, and the difference of the two measurements is twice the
 * field: 1000000 / (2 * 16384) uG per count.
 */
#define MMC5983MA_DIFF_TO_MICROGAUSS(diff) ((int64_t)(diff) * 15625 / 512)

struct mmc5983ma_config {
	struct spi_dt_spec bus;
};

struct mmc5983ma_data {
	/* SET minus RESET measurement of X, Y and Z */
	int32_t diff[3];
};

static int mmc5983ma_read(const struct device *dev, uint8_t reg, uint8_t *buf, size_t len)
{
	const struct mmc5983ma_config *config = dev->config;
	uint8_t tx[1 + MMC5983MA_DATA_LEN] = {reg | MMC5983MA_SPI_READ};
	uint8_t rx[sizeof(tx)];
	/*
	 * One buffer for address and data: between two buffers the STM32 driver
	 * disables the SPI, and a level change of SCK would be an extra clock.
	 */
	const struct spi_buf tx_buf = {.buf = tx, .len = 1 + len};
	const struct spi_buf rx_buf = {.buf = rx, .len = 1 + len};
	const struct spi_buf_set tx_set = {.buffers = &tx_buf, .count = 1};
	const struct spi_buf_set rx_set = {.buffers = &rx_buf, .count = 1};
	int ret;

	__ASSERT_NO_MSG(len <= MMC5983MA_DATA_LEN);

	ret = spi_transceive_dt(&config->bus, &tx_set, &rx_set);
	if (ret < 0) {
		return ret;
	}

	memcpy(buf, &rx[1], len);
	return 0;
}

static int mmc5983ma_write(const struct device *dev, uint8_t reg, uint8_t value)
{
	const struct mmc5983ma_config *config = dev->config;
	uint8_t tx[] = {reg, value};
	const struct spi_buf tx_buf = {.buf = tx, .len = sizeof(tx)};
	const struct spi_buf_set tx_set = {.buffers = &tx_buf, .count = 1};

	return spi_write_dt(&config->bus, &tx_set);
}

/* pulse: MMC5983MA_CTRL0_SET or MMC5983MA_CTRL0_RESET */
static int mmc5983ma_measure(const struct device *dev, uint8_t pulse, int32_t raw[3])
{
	uint8_t buf[MMC5983MA_DATA_LEN];
	uint8_t status;
	int ret;

	ret = mmc5983ma_write(dev, MMC5983MA_REG_CTRL0, pulse);
	if (ret < 0) {
		return ret;
	}
	k_sleep(MMC5983MA_PULSE_TIME);

	ret = mmc5983ma_write(dev, MMC5983MA_REG_CTRL0, MMC5983MA_CTRL0_TM_M);
	if (ret < 0) {
		return ret;
	}
	k_sleep(MMC5983MA_MEASUREMENT_TIME);

	for (int i = 0;; i++) {
		ret = mmc5983ma_read(dev, MMC5983MA_REG_STATUS, &status, 1);
		if (ret < 0) {
			return ret;
		}
		if ((status & MMC5983MA_STATUS_MEAS_M_DONE) != 0) {
			break;
		}
		if (i == MMC5983MA_POLL_COUNT) {
			return -ETIMEDOUT;
		}
		k_sleep(MMC5983MA_POLL_INTERVAL);
	}

	ret = mmc5983ma_read(dev, MMC5983MA_REG_XOUT0, buf, sizeof(buf));
	if (ret < 0) {
		return ret;
	}

	for (int i = 0; i < 3; i++) {
		/* Bits 17:10, bits 9:2, and bits 1:0 of all axes in XYZout2 */
		raw[i] = (buf[2 * i] << 10) | (buf[2 * i + 1] << 2) |
			 ((buf[6] >> (6 - 2 * i)) & BIT_MASK(2));

		/* Beyond +-8 G, or the sensor does not drive the data line */
		if (raw[i] == 0 || raw[i] == MMC5983MA_RAW_MAX) {
			return -ERANGE;
		}
	}

	return 0;
}

static int mmc5983ma_sample_fetch(const struct device *dev, enum sensor_channel chan)
{
	struct mmc5983ma_data *data = dev->data;
	int32_t set[3];
	int32_t reset[3];
	int ret;

	switch (chan) {
	case SENSOR_CHAN_ALL:
	case SENSOR_CHAN_MAGN_X:
	case SENSOR_CHAN_MAGN_Y:
	case SENSOR_CHAN_MAGN_Z:
	case SENSOR_CHAN_MAGN_XYZ:
		break;
	default:
		return -ENOTSUP;
	}

	ret = mmc5983ma_measure(dev, MMC5983MA_CTRL0_SET, set);
	if (ret < 0) {
		return ret;
	}

	ret = mmc5983ma_measure(dev, MMC5983MA_CTRL0_RESET, reset);
	if (ret < 0) {
		return ret;
	}

	for (int i = 0; i < 3; i++) {
		data->diff[i] = set[i] - reset[i];
	}

	return 0;
}

static int mmc5983ma_channel_get(const struct device *dev, enum sensor_channel chan,
				 struct sensor_value *val)
{
	const struct mmc5983ma_data *data = dev->data;

	switch (chan) {
	case SENSOR_CHAN_MAGN_X:
	case SENSOR_CHAN_MAGN_Y:
	case SENSOR_CHAN_MAGN_Z:
		return sensor_value_from_micro(
			val, MMC5983MA_DIFF_TO_MICROGAUSS(data->diff[chan - SENSOR_CHAN_MAGN_X]));
	case SENSOR_CHAN_MAGN_XYZ:
		for (int i = 0; i < 3; i++) {
			(void)sensor_value_from_micro(&val[i],
						      MMC5983MA_DIFF_TO_MICROGAUSS(data->diff[i]));
		}
		return 0;
	default:
		return -ENOTSUP;
	}
}

static int mmc5983ma_init(const struct device *dev)
{
	const struct mmc5983ma_config *config = dev->config;
	uint8_t id;
	int ret;

	if (!spi_is_ready_dt(&config->bus)) {
		LOG_ERR("SPI bus not ready");
		return -ENODEV;
	}

	ret = mmc5983ma_write(dev, MMC5983MA_REG_CTRL1, MMC5983MA_CTRL1_SW_RST);
	if (ret < 0) {
		LOG_ERR("Reset failed: %d", ret);
		return ret;
	}
	k_sleep(MMC5983MA_RESET_TIME);

	ret = mmc5983ma_read(dev, MMC5983MA_REG_PRODUCT_ID, &id, 1);
	if (ret < 0) {
		LOG_ERR("Reading the product ID failed: %d", ret);
		return ret;
	}
	if (id != MMC5983MA_PRODUCT_ID) {
		LOG_ERR("Product ID is 0x%02x, expected 0x%02x", id, MMC5983MA_PRODUCT_ID);
		return -ENODEV;
	}

	return 0;
}

static DEVICE_API(sensor, mmc5983ma_api) = {
	.sample_fetch = mmc5983ma_sample_fetch,
	.channel_get = mmc5983ma_channel_get,
};

#define MMC5983MA_DEFINE(inst)                                                                     \
	static struct mmc5983ma_data mmc5983ma_data_##inst;                                        \
	static const struct mmc5983ma_config mmc5983ma_config_##inst = {                           \
		.bus = SPI_DT_SPEC_INST_GET(inst, SPI_OP_MODE_CONTROLLER | SPI_WORD_SET(8) |       \
							  SPI_TRANSFER_MSB),                       \
	};                                                                                         \
	SENSOR_DEVICE_DT_INST_DEFINE(inst, mmc5983ma_init, NULL, &mmc5983ma_data_##inst,           \
				     &mmc5983ma_config_##inst, POST_KERNEL,                        \
				     CONFIG_SENSOR_INIT_PRIORITY, &mmc5983ma_api);

DT_INST_FOREACH_STATUS_OKAY(MMC5983MA_DEFINE)
