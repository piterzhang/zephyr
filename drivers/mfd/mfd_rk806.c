/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT rockchip_rk806

#include <errno.h>
#ifdef CONFIG_MFD_RK806_IRQ
#include <zephyr/drivers/gpio.h>
#ifdef CONFIG_PINCTRL
#include <zephyr/drivers/pinctrl.h>
#endif
#endif
#include <zephyr/drivers/mfd/rk806.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(mfd_rk806, CONFIG_MFD_LOG_LEVEL);

#define RK806_CMD_READ  0x00U
#define RK806_CMD_WRITE BIT(7)
#define RK806_CHIP_NAME 0x5aU
#define RK806_CHIP_VER  0x5bU
#define RK806_CHIP_ID   0x806U

struct rk806_config {
	struct spi_dt_spec spi;
	struct spi_config read_config;
#ifdef CONFIG_MFD_RK806_IRQ
	struct gpio_dt_spec irq;
#ifdef CONFIG_PINCTRL
	const struct pinctrl_dev_config *pins;
#endif
#endif
};

struct rk806_data {
	struct k_mutex lock;
	bool release_pending;
#ifdef CONFIG_MFD_RK806_IRQ
	const struct device *dev;
	const struct device *child;
	rk806_pwrkey_handler_t handler;
	struct gpio_callback cb;
	struct k_work_delayable work;
	atomic_t ready;
	uint16_t retry_ms;
	uint8_t pending;
	uint8_t unconfirmed;
#endif
};

/*
 * A failed release can leave the bus locked to read_config. Never start a
 * transfer with a different owner until the previous read has been released.
 */
static int rk806_lock(const struct device *dev)
{
	const struct rk806_config *cfg = dev->config;
	struct rk806_data *data = dev->data;
	int ret;

	if (k_is_in_isr()) {
		return -EWOULDBLOCK;
	}

	ret = k_mutex_lock(&data->lock, K_FOREVER);
	if (ret != 0) {
		return ret;
	}

	if (data->release_pending) {
		ret = spi_release(cfg->spi.bus, &cfg->read_config);
		if (ret != 0 && ret != -EINVAL) {
			k_mutex_unlock(&data->lock);
			return ret;
		}
		data->release_pending = false;
	}

	return 0;
}

int mfd_rk806_read(const struct device *dev, uint8_t reg, uint8_t *value)
{
	const struct rk806_config *cfg = dev->config;
	struct rk806_data *data = dev->data;
	uint8_t cmd[] = {RK806_CMD_READ, reg, 0U};
	uint8_t rx;
	const struct spi_buf tx_buf = {.buf = cmd, .len = sizeof(cmd)};
	const struct spi_buf rx_buf = {.buf = &rx, .len = sizeof(rx)};
	const struct spi_buf_set tx_set = {.buffers = &tx_buf, .count = 1};
	const struct spi_buf_set rx_set = {.buffers = &rx_buf, .count = 1};
	int release_ret;
	int ret;

	if (value == NULL) {
		return -EINVAL;
	}

	ret = rk806_lock(dev);
	if (ret != 0) {
		return ret;
	}

	/*
	 * The PMIC drives the data line only after the three-byte command.
	 * Keep CS asserted and use the same lock owner for both phases.
	 */
	ret = spi_write(cfg->spi.bus, &cfg->read_config, &tx_set);
	if (ret == 0) {
		ret = spi_read(cfg->spi.bus, &cfg->read_config, &rx_set);
	}

	/*
	 * A failed command may still own the bus. Controllers that already
	 * dropped the lock can return -EINVAL when there is nothing to release.
	 */
	release_ret = spi_release(cfg->spi.bus, &cfg->read_config);
	if (release_ret != 0 && release_ret != -EINVAL) {
		data->release_pending = true;
		LOG_ERR("Failed to release SPI bus: %d", release_ret);
	}
	if (ret == 0) {
		ret = release_ret;
	}

	k_mutex_unlock(&data->lock);
	if (ret == 0) {
		*value = rx;
	}

	return ret;
}

int mfd_rk806_write(const struct device *dev, uint8_t reg, uint8_t value)
{
	const struct rk806_config *cfg = dev->config;
	struct rk806_data *data = dev->data;
	uint8_t cmd[] = {RK806_CMD_WRITE, reg, 0U, value};
	const struct spi_buf buf = {.buf = cmd, .len = sizeof(cmd)};
	const struct spi_buf_set tx = {.buffers = &buf, .count = 1};
	int ret;

	ret = rk806_lock(dev);
	if (ret != 0) {
		return ret;
	}

	ret = spi_write_dt(&cfg->spi, &tx);
	k_mutex_unlock(&data->lock);

	return ret;
}

#ifdef CONFIG_MFD_RK806_IRQ
#define RK806_INT_STS0        0x77
#define RK806_INT_MSK0        0x78
#define RK806_GPIO_INT_CONFIG 0x7b
#define RK806_INT_POL         BIT(1)
#define RK806_KEY_EVENTS      (RK806_PWRON_FALL | RK806_PWRON_RISE)
#define RK806_DRAIN_LIMIT     8
#define RK806_RETRY_MIN_MS    10
#define RK806_RETRY_MAX_MS    1000
#define RK806_POLL_MS         50

static void rk806_irq_work(struct k_work *work)
{
	struct rk806_data *data =
		CONTAINER_OF(k_work_delayable_from_work(work), struct rk806_data, work);
	const struct device *dev = data->dev;
	const struct rk806_config *cfg = dev->config;
	uint8_t status;
	int ret;

	for (int i = 0; i < RK806_DRAIN_LIMIT; i++) {
		if (data->pending != 0) {
			ret = data->handler(data->child, data->pending);
			if (ret != 0) {
				goto retry;
			}
			data->pending = 0;
		}

		ret = mfd_rk806_read(dev, RK806_INT_STS0, &status);
		if (ret != 0) {
			goto retry;
		}
		status &= RK806_KEY_EVENTS;
		/*
		 * A failed acknowledge may already have cleared the latch.
		 * Deliver the snapshot once and suppress only the bits still
		 * present on the next read while retrying their acknowledge.
		 */
		data->pending = status & ~data->unconfirmed;
		data->unconfirmed = 0;
		if (status == 0) {
			ret = gpio_pin_get_dt(&cfg->irq);
			if (ret < 0) {
				goto retry;
			}
			data->retry_ms = RK806_RETRY_MIN_MS;
			/* Another source may hold INT active and hide the next edge. */
			if (ret > 0) {
				k_work_schedule(&data->work, K_MSEC(RK806_POLL_MS));
			}
			return;
		}
		ret = mfd_rk806_write(dev, RK806_INT_STS0, status);
		if (ret != 0) {
			data->unconfirmed = status;
			goto retry;
		}
	}
	k_work_schedule(&data->work, K_NO_WAIT);
	return;

retry:
	LOG_WRN_RATELIMIT("RK806 interrupt processing failed (%d)", ret);
	k_work_schedule(&data->work, K_MSEC(data->retry_ms));
	data->retry_ms = MIN(data->retry_ms * 2, RK806_RETRY_MAX_MS);
}

static void rk806_irq_callback(const struct device *port, struct gpio_callback *cb,
			       gpio_port_pins_t pins)
{
	struct rk806_data *data = CONTAINER_OF(cb, struct rk806_data, cb);

	if (atomic_get(&data->ready)) {
		k_work_reschedule(&data->work, K_NO_WAIT);
	}
}

static void rk806_restore_field(const struct device *dev, uint8_t reg, uint8_t mask, uint8_t saved)
{
	uint8_t value;
	int ret = mfd_rk806_read(dev, reg, &value);

	if (ret == 0 && ((value ^ saved) & mask) != 0) {
		ret = mfd_rk806_write(dev, reg, (value & ~mask) | (saved & mask));
	}
	if (ret != 0) {
		LOG_ERR("Cannot restore RK806 register 0x%02x (%d)", reg, ret);
	}
}

int mfd_rk806_register_pwrkey(const struct device *dev, const struct device *child,
			      rk806_pwrkey_handler_t handler)
{
	const struct rk806_config *cfg = dev->config;
	struct rk806_data *data = dev->data;
	bool active_high = (cfg->irq.dt_flags & GPIO_ACTIVE_LOW) == 0;
	uint8_t mask, polarity;
	bool change_pol;
	int ret;

	if (child == NULL || handler == NULL) {
		return -EINVAL;
	}
	if (cfg->irq.port == NULL || !gpio_is_ready_dt(&cfg->irq)) {
		return -ENODEV;
	}
	if (data->handler != NULL) {
		return -EBUSY;
	}
#ifdef CONFIG_PINCTRL
	if (cfg->pins != NULL) {
		ret = pinctrl_apply_state(cfg->pins, PINCTRL_STATE_DEFAULT);
		if (ret != 0) {
			return ret;
		}
	}
#endif
	ret = gpio_pin_configure_dt(&cfg->irq, GPIO_INPUT);
	if (ret != 0) {
		return ret;
	}
	ret = mfd_rk806_read(dev, RK806_INT_MSK0, &mask);
	if (ret != 0) {
		return ret;
	}
	ret = mfd_rk806_read(dev, RK806_GPIO_INT_CONFIG, &polarity);
	if (ret != 0) {
		return ret;
	}
	data->dev = dev;
	data->retry_ms = RK806_RETRY_MIN_MS;
	k_work_init_delayable(&data->work, rk806_irq_work);
	gpio_init_callback(&data->cb, rk806_irq_callback, BIT(cfg->irq.pin));
	ret = gpio_add_callback(cfg->irq.port, &data->cb);
	if (ret != 0) {
		return ret;
	}
	change_pol = active_high != ((polarity & RK806_INT_POL) != 0);
	if (change_pol) {
		ret = mfd_rk806_write(dev, RK806_GPIO_INT_CONFIG, polarity ^ RK806_INT_POL);
		if (ret != 0) {
			goto cleanup;
		}
	}
	ret = gpio_pin_interrupt_configure_dt(&cfg->irq, GPIO_INT_EDGE_TO_ACTIVE);
	if (ret != 0) {
		goto cleanup;
	}
	if ((mask & RK806_KEY_EVENTS) != 0) {
		ret = mfd_rk806_write(dev, RK806_INT_MSK0, mask & ~RK806_KEY_EVENTS);
		if (ret != 0) {
			rk806_restore_field(dev, RK806_INT_MSK0, RK806_KEY_EVENTS, mask);
			goto cleanup;
		}
	}
	data->handler = handler;
	data->child = child;
	atomic_set(&data->ready, 1);
	k_work_reschedule(&data->work, K_NO_WAIT);
	return 0;

cleanup:
	gpio_pin_interrupt_configure_dt(&cfg->irq, GPIO_INT_DISABLE);
	gpio_remove_callback(cfg->irq.port, &data->cb);
	if (change_pol) {
		rk806_restore_field(dev, RK806_GPIO_INT_CONFIG, RK806_INT_POL, polarity);
	}
	return ret;
}
#endif /* CONFIG_MFD_RK806_IRQ */

static int rk806_init(const struct device *dev)
{
	const struct rk806_config *cfg = dev->config;
	struct rk806_data *data = dev->data;
	uint8_t name;
	uint8_t version;
	int ret;

	if (!spi_is_ready_dt(&cfg->spi)) {
		LOG_ERR_DEVICE_NOT_READY(cfg->spi.bus);
		return -ENODEV;
	}

	k_mutex_init(&data->lock);
	ret = mfd_rk806_read(dev, RK806_CHIP_NAME, &name);
	if (ret != 0) {
		return ret;
	}
	ret = mfd_rk806_read(dev, RK806_CHIP_VER, &version);
	if (ret != 0) {
		return ret;
	}

	/* The low nibble of CHIP_VER is the silicon revision. */
	if ((((uint16_t)name << 4) | (version >> 4)) != RK806_CHIP_ID) {
		LOG_ERR("Unexpected chip ID: %02x %02x", name, version);
		return -ENODEV;
	}

	return 0;
}

#if defined(CONFIG_MFD_RK806_IRQ) && defined(CONFIG_PINCTRL)
#define RK806_HAS_PINS(n) DT_INST_NODE_HAS_PROP(n, pinctrl_0)
#define RK806_PINS(n)     COND_CODE_1(RK806_HAS_PINS(n), (PINCTRL_DT_INST_DEFINE(n);), ())
#define RK806_PIN_CFG(n)                                                                           \
	COND_CODE_1(RK806_HAS_PINS(n), (.pins = PINCTRL_DT_INST_DEV_CONFIG_GET(n),), ())
#else
#define RK806_PINS(n)
#define RK806_PIN_CFG(n)
#endif

#ifdef CONFIG_MFD_RK806_IRQ
#define RK806_IRQ_CFG(n) .irq = GPIO_DT_SPEC_INST_GET_OR(n, int_gpios, {0}),
#else
#define RK806_IRQ_CFG(n)
#endif

#define RK806_DEFINE(inst)                                                                         \
	RK806_PINS(inst)                                                                           \
	BUILD_ASSERT(!DT_INST_PROP(inst, spi_hold_cs), "RK806 manages chip select internally");    \
	static const struct rk806_config rk806_cfg_##inst = {                                      \
		.spi = SPI_DT_SPEC_INST_GET(inst, SPI_WORD_SET(8)),                                \
		.read_config =                                                                     \
			SPI_CONFIG_DT_INST(inst, SPI_WORD_SET(8) | SPI_LOCK_ON | SPI_HOLD_ON_CS),  \
		RK806_IRQ_CFG(inst) RK806_PIN_CFG(inst)};                                          \
	static struct rk806_data rk806_data_##inst;                                                \
	DEVICE_DT_INST_DEFINE(inst, rk806_init, NULL, &rk806_data_##inst, &rk806_cfg_##inst,       \
			      POST_KERNEL, CONFIG_MFD_INIT_PRIORITY, NULL);

DT_INST_FOREACH_STATUS_OKAY(RK806_DEFINE)
