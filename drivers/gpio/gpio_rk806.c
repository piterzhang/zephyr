/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT rockchip_rk806_gpio

#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/gpio/gpio_utils.h>
#include <zephyr/drivers/mfd/rk806.h>
#include <zephyr/kernel.h>

#include "../mfd/mfd_rk806.h"

#define VALUE_SHIFT 4U

BUILD_ASSERT(CONFIG_GPIO_RK806_INIT_PRIORITY > CONFIG_MFD_INIT_PRIORITY,
	     "RK806 GPIO must initialize after the PMIC");

#ifdef CONFIG_GPIO_HOGS
#define CHECK_HOG(node)                                                                            \
	BUILD_ASSERT(!DT_PROP(node, gpio_hog) ||                                                   \
			     CONFIG_GPIO_HOGS_INIT_PRIORITY > CONFIG_GPIO_RK806_INIT_PRIORITY,     \
		     "RK806 GPIO hogs must initialize after the GPIO controller");
#define CHECK_HOGS(inst) DT_INST_FOREACH_CHILD_STATUS_OKAY(inst, CHECK_HOG)
DT_INST_FOREACH_STATUS_OKAY(CHECK_HOGS)
#endif

struct rk806_gpio_config {
	struct gpio_driver_config common;
	const struct device *parent;
};

struct rk806_gpio_data {
	struct gpio_driver_data common;
};

/*
 * A failed SPI write may have reached the PMIC. Undo a preload only
 * while the pin is still unused. Preserve the other pins and the
 * original error even if recovery also fails.
 */
static void rk806_gpio_restore(const struct device *parent, gpio_pin_t pin, uint8_t saved)
{
	uint8_t mask = BIT(pin) | BIT(pin + VALUE_SHIFT);
	uint8_t mux, gpio;

	if (mfd_rk806_read(parent, RK806_PIN_REG(pin), &mux) != 0 ||
	    ((mux >> RK806_PIN_SHIFT(pin)) & RK806_FUNC_MASK) != RK806_PIN_NONE) {
		return;
	}
	if (mfd_rk806_read(parent, RK806_PWRCTRL_GPIO, &gpio) == 0 && ((gpio ^ saved) & mask)) {
		(void)mfd_rk806_write(parent, RK806_PWRCTRL_GPIO, (gpio & ~mask) | (saved & mask));
	}
}

static int rk806_gpio_pin_configure(const struct device *dev, gpio_pin_t pin, gpio_flags_t flags)
{
	const struct rk806_gpio_config *cfg = dev->config;
	struct rk806_mfd_data *data = cfg->parent->data;
	uint8_t mux, gpio, function, saved;
	int ret;

	if (k_is_in_isr()) {
		return -EWOULDBLOCK;
	}
	if (pin >= RK806_PIN_COUNT || !(cfg->common.port_pin_mask & BIT(pin))) {
		return -EINVAL;
	}
	if ((flags & (GPIO_PULL_UP | GPIO_PULL_DOWN | GPIO_SINGLE_ENDED)) ||
	    ((flags & GPIO_INPUT) && (flags & GPIO_OUTPUT))) {
		return -ENOTSUP;
	}

	k_mutex_lock(&data->lock, K_FOREVER);
	ret = mfd_rk806_read(cfg->parent, RK806_PIN_REG(pin), &mux);
	if (ret != 0) {
		goto out;
	}
	function = (mux >> RK806_PIN_SHIFT(pin)) & RK806_FUNC_MASK;
	if (function != RK806_PIN_GPIO) {
		data->gpio_active &= ~BIT(pin);
	}
	/* Never override a sleep, reset, power-off or DVS assignment. */
	if (function != RK806_PIN_NONE && function != RK806_PIN_GPIO) {
		ret = -EBUSY;
		goto out;
	}
	if (!(flags & (GPIO_INPUT | GPIO_OUTPUT))) {
		bool claimed = data->gpio_active & BIT(pin);

		data->gpio_active &= ~BIT(pin);
		if (function == RK806_PIN_GPIO) {
			ret = mfd_rk806_write(cfg->parent, RK806_PIN_REG(pin),
					      mux & ~(RK806_FUNC_MASK << RK806_PIN_SHIFT(pin)));
			if (ret != 0 && claimed &&
			    mfd_rk806_read(cfg->parent, RK806_PIN_REG(pin), &mux) == 0 &&
			    ((mux >> RK806_PIN_SHIFT(pin)) & RK806_FUNC_MASK) == RK806_PIN_GPIO) {
				data->gpio_active |= BIT(pin);
			}
		}
		goto out;
	}

	/* Direction and initial value share a byte. Set both before muxing. */
	ret = mfd_rk806_read(cfg->parent, RK806_PWRCTRL_GPIO, &gpio);
	if (ret != 0) {
		goto out;
	}
	saved = gpio;
	WRITE_BIT(gpio, pin, flags & GPIO_OUTPUT);
	if (flags & (GPIO_OUTPUT_INIT_HIGH | GPIO_OUTPUT_INIT_LOW)) {
		WRITE_BIT(gpio, pin + VALUE_SHIFT, flags & GPIO_OUTPUT_INIT_HIGH);
	}
	ret = mfd_rk806_write(cfg->parent, RK806_PWRCTRL_GPIO, gpio);
	if (ret == 0 && function != RK806_PIN_GPIO) {
		ret = mfd_rk806_write(cfg->parent, RK806_PIN_REG(pin),
				      mux | (RK806_PIN_GPIO << RK806_PIN_SHIFT(pin)));
	}
	if (ret == 0) {
		data->gpio_active |= BIT(pin);
	} else if (function == RK806_PIN_NONE) {
		rk806_gpio_restore(cfg->parent, pin, saved);
	}
out:
	k_mutex_unlock(&data->lock);
	return ret;
}

static int rk806_gpio_port_get_raw(const struct device *dev, gpio_port_value_t *value)
{
	const struct rk806_gpio_config *cfg = dev->config;
	struct rk806_mfd_data *data = cfg->parent->data;
	uint8_t gpio;
	int ret;

	if (k_is_in_isr()) {
		return -EWOULDBLOCK;
	}
	k_mutex_lock(&data->lock, K_FOREVER);
	ret = mfd_rk806_read(cfg->parent, RK806_PWRCTRL_GPIO, &gpio);
	if (ret == 0) {
		*value = (gpio >> VALUE_SHIFT) & data->gpio_active;
	}
	k_mutex_unlock(&data->lock);
	return ret;
}

static int rk806_gpio_port_update(const struct device *dev, gpio_port_pins_t mask,
				  gpio_port_value_t value, bool toggle)
{
	const struct rk806_gpio_config *cfg = dev->config;
	struct rk806_mfd_data *data = cfg->parent->data;
	uint8_t gpio;
	int ret;

	if (k_is_in_isr()) {
		return -EWOULDBLOCK;
	}
	k_mutex_lock(&data->lock, K_FOREVER);
	if (mask & ~data->gpio_active) {
		ret = -EACCES;
		goto out;
	}

	/* Use the actual direction even if a previous write returned an error. */
	ret = mfd_rk806_read(cfg->parent, RK806_PWRCTRL_GPIO, &gpio);
	if (ret != 0) {
		goto out;
	}
	if (mask & ~gpio) {
		ret = -EACCES;
		goto out;
	}
	if (toggle) {
		gpio ^= mask << VALUE_SHIFT;
	} else {
		gpio = (gpio & ~(mask << VALUE_SHIFT)) | ((value & mask) << VALUE_SHIFT);
	}
	ret = mfd_rk806_write(cfg->parent, RK806_PWRCTRL_GPIO, gpio);
out:
	k_mutex_unlock(&data->lock);
	return ret;
}

static int rk806_gpio_port_set_masked_raw(const struct device *dev, gpio_port_pins_t mask,
					  gpio_port_value_t value)
{
	return rk806_gpio_port_update(dev, mask, value, false);
}

static int rk806_gpio_port_set_bits_raw(const struct device *dev, gpio_port_pins_t pins)
{
	return rk806_gpio_port_update(dev, pins, pins, false);
}

static int rk806_gpio_port_clear_bits_raw(const struct device *dev, gpio_port_pins_t pins)
{
	return rk806_gpio_port_update(dev, pins, 0, false);
}

static int rk806_gpio_port_toggle_bits(const struct device *dev, gpio_port_pins_t pins)
{
	return rk806_gpio_port_update(dev, pins, 0, true);
}

#ifdef CONFIG_GPIO_GET_DIRECTION
static int rk806_gpio_port_get_direction(const struct device *dev, gpio_port_pins_t map,
					 gpio_port_pins_t *inputs, gpio_port_pins_t *outputs)
{
	const struct rk806_gpio_config *cfg = dev->config;
	struct rk806_mfd_data *data = cfg->parent->data;
	uint8_t gpio;
	int ret;

	if (k_is_in_isr()) {
		return -EWOULDBLOCK;
	}
	k_mutex_lock(&data->lock, K_FOREVER);
	ret = mfd_rk806_read(cfg->parent, RK806_PWRCTRL_GPIO, &gpio);
	if (ret == 0) {
		map &= data->gpio_active;
		if (inputs != NULL) {
			*inputs = map & ~gpio;
		}
		if (outputs != NULL) {
			*outputs = map & gpio;
		}
	}
	k_mutex_unlock(&data->lock);
	return ret;
}
#endif

static DEVICE_API(gpio, rk806_api) = {
	.pin_configure = rk806_gpio_pin_configure,
	.port_get_raw = rk806_gpio_port_get_raw,
	.port_set_masked_raw = rk806_gpio_port_set_masked_raw,
	.port_set_bits_raw = rk806_gpio_port_set_bits_raw,
	.port_clear_bits_raw = rk806_gpio_port_clear_bits_raw,
	.port_toggle_bits = rk806_gpio_port_toggle_bits,
#ifdef CONFIG_GPIO_GET_DIRECTION
	.port_get_direction = rk806_gpio_port_get_direction,
#endif
};

static int rk806_gpio_init(const struct device *dev)
{
	const struct rk806_gpio_config *cfg = dev->config;

	return device_is_ready(cfg->parent) ? 0 : -ENODEV;
}

#define RK806_DEFINE(n)                                                                            \
	static const struct rk806_gpio_config config_##n = {                                       \
		.common = GPIO_COMMON_CONFIG_FROM_DT_INST(n),                                      \
		.parent = DEVICE_DT_GET(DT_INST_PARENT(n)),                                        \
	};                                                                                         \
	static struct rk806_gpio_data data_##n;                                                    \
	DEVICE_DT_INST_DEFINE(n, rk806_gpio_init, NULL, &data_##n, &config_##n, POST_KERNEL,       \
			      CONFIG_GPIO_RK806_INIT_PRIORITY, &rk806_api);

DT_INST_FOREACH_STATUS_OKAY(RK806_DEFINE)
