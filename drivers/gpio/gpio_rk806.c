/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT rockchip_rk806_gpio

#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/gpio/gpio_utils.h>
#include <zephyr/drivers/mfd/rk806.h>
#include <zephyr/kernel.h>

#define SLEEP_CONFIG0 0x62
#define SLEEP_CONFIG1 0x63
#define SLEEP_GPIO    0x71
#define FUNC_GPIO     5U
#define VALUE_SHIFT   4U

struct rk806_config {
	struct gpio_driver_config common;
	const struct device *parent;
};

struct rk806_data {
	struct gpio_driver_data common;
	struct k_mutex lock;
	uint8_t active;
	uint8_t outputs;
};

static int configure(const struct device *dev, gpio_pin_t pin, gpio_flags_t flags)
{
	const struct rk806_config *cfg = dev->config;
	struct rk806_data *data = dev->data;
	uint8_t reg = pin == 2 ? SLEEP_CONFIG1 : SLEEP_CONFIG0;
	uint8_t shift = pin == 1 ? 4 : 0;
	uint8_t mux, gpio, function;
	int ret;

	if (k_is_in_isr()) {
		return -EWOULDBLOCK;
	}
	if (pin >= 3 || !(cfg->common.port_pin_mask & BIT(pin))) {
		return -EINVAL;
	}
	if ((flags & (GPIO_PULL_UP | GPIO_PULL_DOWN | GPIO_SINGLE_ENDED)) ||
	    ((flags & GPIO_INPUT) && (flags & GPIO_OUTPUT))) {
		return -ENOTSUP;
	}

	k_mutex_lock(&data->lock, K_FOREVER);
	ret = mfd_rk806_read(cfg->parent, reg, &mux);
	if (ret != 0) {
		goto out;
	}
	/* Never override a sleep, reset, power-off or DVS assignment. */
	function = (mux >> shift) & 7U;
	if (function != 0 && function != FUNC_GPIO) {
		ret = -EBUSY;
		goto out;
	}
	if (!(flags & (GPIO_INPUT | GPIO_OUTPUT))) {
		if (function == FUNC_GPIO) {
			ret = mfd_rk806_write(cfg->parent, reg, mux & ~(7U << shift));
		}
		if (ret == 0) {
			data->active &= ~BIT(pin);
			data->outputs &= ~BIT(pin);
		}
		goto out;
	}

	/* Direction and initial value share a byte. Set both before muxing. */
	ret = mfd_rk806_read(cfg->parent, SLEEP_GPIO, &gpio);
	if (ret != 0) {
		goto out;
	}
	WRITE_BIT(gpio, pin, flags & GPIO_OUTPUT);
	if (flags & (GPIO_OUTPUT_INIT_HIGH | GPIO_OUTPUT_INIT_LOW)) {
		WRITE_BIT(gpio, pin + VALUE_SHIFT, flags & GPIO_OUTPUT_INIT_HIGH);
	}
	ret = mfd_rk806_write(cfg->parent, SLEEP_GPIO, gpio);
	if (ret == 0 && function != FUNC_GPIO) {
		ret = mfd_rk806_write(cfg->parent, reg, mux | (FUNC_GPIO << shift));
	}
	if (ret == 0) {
		data->active |= BIT(pin);
		WRITE_BIT(data->outputs, pin, flags & GPIO_OUTPUT);
	}
out:
	k_mutex_unlock(&data->lock);
	return ret;
}

static int get(const struct device *dev, gpio_port_value_t *value)
{
	const struct rk806_config *cfg = dev->config;
	struct rk806_data *data = dev->data;
	uint8_t gpio;
	int ret;

	if (k_is_in_isr()) {
		return -EWOULDBLOCK;
	}
	k_mutex_lock(&data->lock, K_FOREVER);
	ret = mfd_rk806_read(cfg->parent, SLEEP_GPIO, &gpio);
	if (ret == 0) {
		*value = (gpio >> VALUE_SHIFT) & data->active;
	}
	k_mutex_unlock(&data->lock);
	return ret;
}

static int update(const struct device *dev, gpio_port_pins_t mask, gpio_port_value_t value,
		  bool toggle)
{
	const struct rk806_config *cfg = dev->config;
	struct rk806_data *data = dev->data;
	uint8_t gpio;
	int ret;

	if (k_is_in_isr()) {
		return -EWOULDBLOCK;
	}
	k_mutex_lock(&data->lock, K_FOREVER);
	if (mask & ~data->outputs) {
		ret = -EACCES;
	} else {
		ret = mfd_rk806_read(cfg->parent, SLEEP_GPIO, &gpio);
		if (ret == 0) {
			if (toggle) {
				gpio ^= mask << VALUE_SHIFT;
			} else {
				gpio = (gpio & ~(mask << VALUE_SHIFT)) |
				       ((value & mask) << VALUE_SHIFT);
			}
			ret = mfd_rk806_write(cfg->parent, SLEEP_GPIO, gpio);
		}
	}
	k_mutex_unlock(&data->lock);
	return ret;
}

static int set_masked(const struct device *dev, gpio_port_pins_t mask, gpio_port_value_t value)
{
	return update(dev, mask, value, false);
}

static int set_bits(const struct device *dev, gpio_port_pins_t pins)
{
	return update(dev, pins, pins, false);
}

static int clear_bits(const struct device *dev, gpio_port_pins_t pins)
{
	return update(dev, pins, 0, false);
}

static int toggle_bits(const struct device *dev, gpio_port_pins_t pins)
{
	return update(dev, pins, 0, true);
}

#ifdef CONFIG_GPIO_GET_DIRECTION
static int direction(const struct device *dev, gpio_port_pins_t map, gpio_port_pins_t *inputs,
		     gpio_port_pins_t *outputs)
{
	struct rk806_data *data = dev->data;

	if (k_is_in_isr()) {
		return -EWOULDBLOCK;
	}
	k_mutex_lock(&data->lock, K_FOREVER);
	if (inputs != NULL) {
		*inputs = map & data->active & ~data->outputs;
	}
	if (outputs != NULL) {
		*outputs = map & data->outputs;
	}
	k_mutex_unlock(&data->lock);
	return 0;
}
#endif

static DEVICE_API(gpio, rk806_api) = {
	.pin_configure = configure,
	.port_get_raw = get,
	.port_set_masked_raw = set_masked,
	.port_set_bits_raw = set_bits,
	.port_clear_bits_raw = clear_bits,
	.port_toggle_bits = toggle_bits,
#ifdef CONFIG_GPIO_GET_DIRECTION
	.port_get_direction = direction,
#endif
};

static int rk806_gpio_init(const struct device *dev)
{
	const struct rk806_config *cfg = dev->config;
	struct rk806_data *data = dev->data;

	k_mutex_init(&data->lock);
	return device_is_ready(cfg->parent) ? 0 : -ENODEV;
}

#define RK806_DEFINE(n)                                                                            \
	static const struct rk806_config config_##n = {                                            \
		.common = GPIO_COMMON_CONFIG_FROM_DT_INST(n),                                      \
		.parent = DEVICE_DT_GET(DT_INST_PARENT(n)),                                        \
	};                                                                                         \
	static struct rk806_data data_##n;                                                         \
	DEVICE_DT_INST_DEFINE(n, rk806_gpio_init, NULL, &data_##n, &config_##n, POST_KERNEL,       \
			      CONFIG_GPIO_RK806_INIT_PRIORITY, &rk806_api);

DT_INST_FOREACH_STATUS_OKAY(RK806_DEFINE)
