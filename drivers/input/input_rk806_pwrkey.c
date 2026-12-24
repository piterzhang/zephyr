/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT rockchip_rk806_pwrkey

#include <zephyr/drivers/mfd/rk806.h>
#include <zephyr/input/input.h>

BUILD_ASSERT(CONFIG_INPUT_INIT_PRIORITY > CONFIG_MFD_INIT_PRIORITY,
	     "RK806 power key must initialize after its parent");

struct rk806_pwrkey_data {
	struct input_common_data common;
	uint8_t pending;
	bool pressed;
};

static int rk806_pwrkey_report(const struct device *dev, uint8_t events)
{
	struct rk806_pwrkey_data *data = dev->data;
	int ret;

	/* A retry resumes at the first event or sync not yet accepted. */
	if (data->pending == 0 && !data->common.sync_pending) {
		data->pending = events;
	}
	while (data->pending != 0 || data->common.sync_pending) {
		bool press;

		if (data->common.sync_pending) {
			ret = input_sync(dev);
			if (ret != 0) {
				return ret;
			}
			continue;
		}
		/* Order a pair of latched edges using the last reported state. */
		press = data->pending == (RK806_PWRON_RISE | RK806_PWRON_FALL)
				? !data->pressed
				: data->pending == RK806_PWRON_FALL;
		ret = input_report_key(dev, INPUT_KEY_POWER, press);
		if (ret != 0) {
			return ret;
		}
		data->pressed = press;
		data->pending &= ~(press ? RK806_PWRON_FALL : RK806_PWRON_RISE);
	}
	return 0;
}

static int rk806_pwrkey_init(const struct device *dev)
{
	const struct device *parent = dev->config;

	if (!device_is_ready(parent)) {
		return -ENODEV;
	}
	return mfd_rk806_register_pwrkey(parent, dev, rk806_pwrkey_report);
}

#define RK806_PWRKEY_DEFINE(n)                                                                     \
	BUILD_ASSERT(DT_NODE_HAS_PROP(DT_INST_PARENT(n), int_gpios),                               \
		     "RK806 power key requires int-gpios on the PMIC");                            \
	static struct rk806_pwrkey_data data_##n;                                                  \
	DEVICE_DT_INST_DEFINE(n, rk806_pwrkey_init, NULL, &data_##n,                               \
			      DEVICE_DT_GET(DT_INST_PARENT(n)), POST_KERNEL,                       \
			      CONFIG_INPUT_INIT_PRIORITY, NULL);

DT_INST_FOREACH_STATUS_OKAY(RK806_PWRKEY_DEFINE)
