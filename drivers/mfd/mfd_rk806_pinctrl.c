/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#include "mfd_rk806.h"

#define PIN_POL    BIT(3)
#define VSEL_FIRST 0x64U
#define VSEL_LAST  0x6eU
#define VSEL_NLDO5 0x6bU

/* Each rail has a two-bit VSEL source followed by an unrelated DVS_START
 * selector. The upper nibble of the NLDO5 register is reserved.
 */
static int check_dvs_users(const struct device *dev, uint8_t pin)
{
	uint8_t source = pin + 1U;

	for (uint8_t reg = VSEL_FIRST; reg <= VSEL_LAST; reg++) {
		uint8_t value;
		int ret = mfd_rk806_read(dev, reg, &value);

		if (ret != 0) {
			return ret;
		}
		if ((value & 3U) == source ||
		    (reg != VSEL_NLDO5 && ((value >> 4) & 3U) == source)) {
			return -EBUSY;
		}
	}
	return 0;
}

int mfd_rk806_pin_get(const struct device *dev, uint8_t pin, struct rk806_pin_config *config)
{
	uint8_t value;
	int ret;

	if (pin >= RK806_PIN_COUNT || config == NULL) {
		return -EINVAL;
	}
	ret = mfd_rk806_read(dev, RK806_PIN_REG(pin), &value);
	if (ret != 0) {
		return ret;
	}
	value >>= RK806_PIN_SHIFT(pin);
	if ((value & RK806_FUNC_MASK) > RK806_PIN_GPIO) {
		return -EIO;
	}
	config->function = value & RK806_FUNC_MASK;
	config->active_high = (value & PIN_POL) != 0U;
	return 0;
}

/* The caller owns the recursive MFD lock across all read-modify-writes. */
static int configure_pin(const struct device *dev, uint8_t pin,
			 const struct rk806_pin_config *config)
{
	const struct rk806_config *cfg = dev->config;
	const uint8_t shift = RK806_PIN_SHIFT(pin);
	const uint8_t reg = RK806_PIN_REG(pin);
	const uint8_t field = config->function | (config->active_high ? PIN_POL : 0U);
	uint8_t mux;
	uint8_t old;
	int ret;

	if (config->function == RK806_PIN_GPIO && (cfg->gpio_mask & BIT(pin)) == 0U) {
		return -EACCES;
	}
	ret = mfd_rk806_read(dev, reg, &mux);
	if (ret != 0) {
		return ret;
	}
	old = (mux >> shift) & (PIN_POL | RK806_FUNC_MASK);
	if (field == old) {
		return 0;
	}
#ifdef CONFIG_GPIO_RK806
	const struct rk806_mfd_data *data = dev->data;

	if ((data->gpio_active & BIT(pin)) != 0U) {
		return -EBUSY;
	}
#endif
	old &= RK806_FUNC_MASK;
	if (old > RK806_PIN_GPIO) {
		return -EIO;
	}
	if (old == RK806_PIN_DVS) {
		ret = check_dvs_users(dev, pin);
		if (ret != 0) {
			return ret;
		}
	}
	if (config->function == RK806_PIN_GPIO && old != RK806_PIN_GPIO) {
		uint8_t gpio;

		/* Do not drive a stale output latch when entering GPIO mode. */
		ret = mfd_rk806_read(dev, RK806_PWRCTRL_GPIO, &gpio);
		if (ret != 0) {
			return ret;
		}
		if ((gpio & BIT(pin)) != 0U) {
			ret = mfd_rk806_write(dev, RK806_PWRCTRL_GPIO, gpio & ~BIT(pin));
			if (ret != 0) {
				return ret;
			}
		}
	}

	/* Set function and polarity together. A failed transfer may already
	 * have taken effect. Do not replay a power action on an SPI error.
	 */
	mux &= ~((PIN_POL | RK806_FUNC_MASK) << shift);
	return mfd_rk806_write(dev, reg, mux | (field << shift));
}

int mfd_rk806_pin_configure(const struct device *dev, uint8_t pin,
			    const struct rk806_pin_config *config)
{
	struct rk806_mfd_data *data = dev->data;
	int ret;

	if (pin >= RK806_PIN_COUNT || config == NULL ||
	    (unsigned int)config->function > RK806_PIN_GPIO) {
		return -EINVAL;
	}
	if (k_is_in_isr()) {
		return -EWOULDBLOCK;
	}
	k_mutex_lock(&data->lock, K_FOREVER);
	ret = configure_pin(dev, pin, config);
	k_mutex_unlock(&data->lock);
	return ret;
}
