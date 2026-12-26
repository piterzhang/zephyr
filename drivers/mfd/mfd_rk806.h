/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_DRIVERS_MFD_MFD_RK806_H_
#define ZEPHYR_DRIVERS_MFD_MFD_RK806_H_

#include <zephyr/drivers/mfd/rk806.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/kernel.h>

struct rk806_mfd_data {
	struct k_mutex lock;
	bool release_pending;
#ifdef CONFIG_GPIO_RK806
	uint8_t gpio_active;
#endif
};

#define RK806_PWRCTRL_GPIO   0x71
#define RK806_PIN_COUNT      3U
#define RK806_PIN_REG(pin)   ((pin) == 2U ? 0x63U : 0x62U)
#define RK806_PIN_SHIFT(pin) ((pin) == 1U ? 4U : 0U)
#define RK806_FUNC_MASK      GENMASK(2, 0)

struct rk806_pin_default {
	uint8_t pin;
	uint8_t function;
	bool active_high;
};

struct rk806_config {
	struct spi_dt_spec spi;
	struct spi_config read_config;
#ifdef CONFIG_MFD_RK806_PINCTRL
	const struct rk806_pin_default *defaults;
	uint8_t count;
	uint8_t gpio_mask;
#endif
};

#endif /* ZEPHYR_DRIVERS_MFD_MFD_RK806_H_ */
