/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT rockchip_rk806_pwrkey

#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/mfd/rk806.h>
#include <zephyr/input/input.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#ifdef CONFIG_PINCTRL
#include <zephyr/drivers/pinctrl.h>
#endif

LOG_MODULE_REGISTER(input_rk806_pwrkey, CONFIG_INPUT_LOG_LEVEL);

#define INT_STS0        0x77
#define INT_MSK0        0x78
#define GPIO_INT_CONFIG 0x7b
#define INT_POL         BIT(1)
#define PWRON_FALL      BIT(0)
#define PWRON_RISE      BIT(1)
#define KEY_EVENTS      (PWRON_FALL | PWRON_RISE)

struct key_config {
	const struct device *pmic;
	struct gpio_dt_spec irq;
#ifdef CONFIG_PINCTRL
	const struct pinctrl_dev_config *pins;
#endif
};

struct key_data {
	const struct device *dev;
	struct gpio_callback cb;
	struct k_work_delayable work;
	uint8_t pending;
	bool pressed;
	atomic_t ready;
};

static int report_edges(struct key_data *data)
{
	while (data->pending != 0) {
		/* If both edges latched, start with the transition from the last state. */
		bool press =
			data->pending == KEY_EVENTS ? !data->pressed : data->pending == PWRON_FALL;
		int ret = input_report_key(data->dev, INPUT_KEY_POWER, press, true, K_NO_WAIT);

		if (ret != 0) {
			return ret;
		}
		data->pressed = press;
		data->pending &= ~(press ? PWRON_FALL : PWRON_RISE);
	}
	return 0;
}

static void process_irq(struct k_work *work)
{
	struct key_data *data =
		CONTAINER_OF(k_work_delayable_from_work(work), struct key_data, work);
	const struct key_config *cfg = data->dev->config;
	uint8_t status;
	int ret;

	/* Bound each drain so repeated events cannot monopolize the workqueue. */
	for (int i = 0; i < 8; i++) {
		ret = report_edges(data);
		if (ret != 0) {
			break;
		}
		ret = mfd_rk806_read(cfg->pmic, INT_STS0, &status);
		if (ret != 0) {
			break;
		}
		status &= KEY_EVENTS;
		if (status == 0) {
			return;
		}
		/* Write one to clear only the key bits observed in this snapshot. */
		ret = mfd_rk806_write(cfg->pmic, INT_STS0, status);
		if (ret != 0) {
			break;
		}
		data->pending = status;
	}
	/* A failed transfer can leave the interrupt asserted without a new edge. */
	k_work_reschedule(&data->work, K_MSEC(10));
}

static void irq_handler(const struct device *port, struct gpio_callback *cb, gpio_port_pins_t pins)
{
	struct key_data *data = CONTAINER_OF(cb, struct key_data, cb);

	if (atomic_get(&data->ready)) {
		k_work_reschedule(&data->work, K_NO_WAIT);
	}
}

static int key_init(const struct device *dev)
{
	const struct key_config *cfg = dev->config;
	struct key_data *data = dev->data;
	uint8_t mask, polarity;
	int ret;

	if (!device_is_ready(cfg->pmic) || !gpio_is_ready_dt(&cfg->irq)) {
		return -ENODEV;
	}
#ifdef CONFIG_PINCTRL
	if (cfg->pins != NULL) {
		ret = pinctrl_apply_state(cfg->pins, PINCTRL_STATE_DEFAULT);
		if (ret != 0) {
			return ret;
		}
	}
#endif
	data->dev = dev;
	k_work_init_delayable(&data->work, process_irq);
	ret = gpio_pin_configure_dt(&cfg->irq, GPIO_INPUT);
	if (ret != 0) {
		return ret;
	}
	ret = mfd_rk806_read(cfg->pmic, INT_MSK0, &mask);
	if (ret != 0) {
		return ret;
	}
	ret = mfd_rk806_read(cfg->pmic, GPIO_INT_CONFIG, &polarity);
	if (ret != 0) {
		return ret;
	}
	bool active_high = (cfg->irq.dt_flags & GPIO_ACTIVE_LOW) == 0;

	if (active_high != ((polarity & INT_POL) != 0)) {
		ret = mfd_rk806_write(cfg->pmic, GPIO_INT_CONFIG, polarity ^ INT_POL);
		if (ret != 0) {
			return ret;
		}
	}
	gpio_init_callback(&data->cb, irq_handler, BIT(cfg->irq.pin));
	ret = gpio_add_callback(cfg->irq.port, &data->cb);
	if (ret != 0) {
		return ret;
	}
	ret = gpio_pin_interrupt_configure_dt(&cfg->irq, GPIO_INT_EDGE_TO_ACTIVE);
	if (ret == 0) {
		ret = mfd_rk806_write(cfg->pmic, INT_MSK0, mask & ~KEY_EVENTS);
		if (ret != 0) {
			gpio_pin_interrupt_configure_dt(&cfg->irq, GPIO_INT_DISABLE);
		}
	}
	if (ret != 0) {
		gpio_remove_callback(cfg->irq.port, &data->cb);
		return ret;
	}
	atomic_set(&data->ready, 1);
	/* Catch a key transition that preceded interrupt enable. */
	k_work_reschedule(&data->work, K_NO_WAIT);
	return 0;
}

#ifdef CONFIG_PINCTRL
#define HAS_PINS(n)   DT_INST_NODE_HAS_PROP(n, pinctrl_0)
#define KEY_PINS(n)   COND_CODE_1(HAS_PINS(n), (PINCTRL_DT_INST_DEFINE(n);), ())
#define KEY_CONFIG(n) COND_CODE_1(HAS_PINS(n), (.pins = PINCTRL_DT_INST_DEV_CONFIG_GET(n),), ())
#else
#define KEY_PINS(n)
#define KEY_CONFIG(n)
#endif

#define KEY_DEFINE(n)                                                                              \
	KEY_PINS(n)                                                                                \
	static const struct key_config config_##n = {.pmic = DEVICE_DT_GET(DT_INST_PARENT(n)),     \
						     .irq = GPIO_DT_SPEC_INST_GET(n, int_gpios),   \
						     KEY_CONFIG(n)};                               \
	static struct key_data data_##n;                                                           \
	DEVICE_DT_INST_DEFINE(n, key_init, NULL, &data_##n, &config_##n, POST_KERNEL,              \
			      CONFIG_INPUT_INIT_PRIORITY, NULL);

DT_INST_FOREACH_STATUS_OKAY(KEY_DEFINE)
