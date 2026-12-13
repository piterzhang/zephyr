/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT rockchip_rk3588_dw_mshc

#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/clock_control/clock_control_rk3588.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/drivers/regulator.h>
#include <zephyr/irq.h>
#include <zephyr/sd/sd_spec.h>
#include <zephyr/logging/log.h>

#include "sdhc_dw_mmc.h"

LOG_MODULE_REGISTER(dw_mmc_rockchip, CONFIG_SDHC_LOG_LEVEL);

struct rk_clock {
	const struct device *dev;
	clock_control_subsys_t id;
};

struct rk_sdmmc_config {
	struct dw_mmc_config host;
	struct rk_clock biu;
	struct rk_clock ciu;
	struct rk_clock drive;
	struct rk_clock sample;
	const struct pinctrl_dev_config *pins;
	const char *vqmmc;
	void (*connect)(void);
};

static int rk_set_phase(const struct rk_clock *clk, uint8_t quadrant, uint8_t taps)
{
	struct rk3588_sdmmc_phase phase = {.quadrant = quadrant, .taps = taps};

	return clock_control_configure(clk->dev, clk->id, &phase);
}

static int rk_set_input(const struct device *dev, uint32_t target, uint32_t *input)
{
	const struct rk_sdmmc_config *cfg = dev->config;
	const struct rk_clock *clk = &cfg->ciu;
	uint32_t rate;
	int ret;

	/* The RK3588 phase generator divides the CIU source by two. Use
	 * the crystal rate for identification and let CLKDIV divide further.
	 */
	rate = MAX(MHZ(24), target * 2U);
	ret = clock_control_set_rate(clk->dev, clk->id, UINT_TO_POINTER(rate));
	if (ret != 0) {
		return ret;
	}
	ret = clock_control_get_rate(clk->dev, clk->id, &rate);
	if (ret != 0) {
		return ret;
	}
	*input = rate / 2U;
	if (*input == 0U) {
		return -EIO;
	}
	/* Keep the drive delay near a quarter cycle, or half at SDR104. */
	ret = rk_set_phase(&cfg->drive, target > SD_CLOCK_100MHZ ? 2U : 1U, 0U);
	if (ret != 0) {
		return ret;
	}
	return rk_set_phase(&cfg->sample, 0U, 0U);
}

/* Eight sample steps per quadrant, including both endpoints of [0, 270].
 * Delay elements vary with voltage and temperature (TRM 3.6.7, 36-68 ps).
 * Estimate the delay code, then qualify each point on the actual card.
 */
#define RK_STEPS      8U
#define RK_TAP_PS     52U
#define RK_MIN_WINDOW 3U
#define RK_VERIFY     3U

static int rk_sample(const struct device *dev, uint32_t step)
{
	const struct dw_mmc_data *host = dev->data;
	const struct rk_sdmmc_config *cfg = dev->config;
	uint64_t taps;

	taps = DIV_ROUND_CLOSEST((step % RK_STEPS) * 1000000000000ULL,
				 4ULL * RK_STEPS * host->actual_clock * RK_TAP_PS);
	if (taps > UINT8_MAX) {
		return -ERANGE;
	}
	return rk_set_phase(&cfg->sample, step / RK_STEPS, taps);
}

static int rk_tune(const struct device *dev)
{
	uint32_t best = 0U;
	uint32_t width = 0U;
	uint32_t run = 0U;
	uint32_t valid = 0U;
	uint32_t center;
	int ret;

	/* This is a partial period. The two endpoints are not adjacent. */
	for (uint32_t i = 0; i <= 3U * RK_STEPS; i++) {
		ret = rk_sample(dev, i);
		if (ret != 0) {
			goto restore;
		}
		ret = dw_mmc_tuning_block(dev);
		if (ret == -EILSEQ) {
			run = 0U;
			continue;
		}
		if (ret != 0) {
			goto restore;
		}
		valid |= BIT(i);
		run++;
		if (run > width) {
			best = i + 1U - run;
			width = run;
		}
	}

	if (width < RK_MIN_WINDOW) {
		ret = -EIO;
		goto restore;
	}
	center = best + (width - 1U) / 2U;
	ret = rk_sample(dev, center);
	if (ret != 0) {
		goto restore;
	}
	for (int i = 0; i < RK_VERIFY; i++) {
		ret = dw_mmc_tuning_block(dev);
		if (ret != 0) {
			goto restore;
		}
	}
	LOG_DBG("CMD19 valid 0x%x, window %u+%u, selected %u", valid, best, width, center);
	return 0;

restore:
	LOG_ERR("Tuning failed (%d), valid 0x%x", ret, valid);
	if (rk_sample(dev, 0U) != 0) {
		struct dw_mmc_data *host = dev->data;

		host->fault = true;
	}
	return ret;
}

static int rk_clock_enable(const struct rk_clock *clk, bool *acquired)
{
	enum clock_control_status status;
	int ret;

	if (!device_is_ready(clk->dev)) {
		return -ENODEV;
	}
	status = clock_control_get_status(clk->dev, clk->id);
	if (status == CLOCK_CONTROL_STATUS_ON) {
		return 0;
	}

	ret = clock_control_on(clk->dev, clk->id);
	/* An unknown initial state may represent a shared firmware clock. */
	*acquired = ret == 0 && status == CLOCK_CONTROL_STATUS_OFF;
	return ret;
}

static int rk_set_voltage(const struct device *dev, enum sd_voltage voltage)
{
	const struct rk_sdmmc_config *cfg = dev->config;

	if (cfg->vqmmc == NULL) {
		return voltage == SD_VOL_3_3_V ? 0 : -ENOTSUP;
	}

#ifdef CONFIG_REGULATOR
	/* A supply node can be enabled even when its driver is not built. */
	const struct device *supply = device_get_binding(cfg->vqmmc);
	const int32_t target = voltage == SD_VOL_1_8_V ? 1800000 : 3300000;
	int32_t uv;
	int ret;

	if (supply == NULL) {
		return -ENODEV;
	}
	ret = regulator_set_voltage(supply, target, target);
	if (ret != 0) {
		return ret;
	}
	ret = regulator_get_voltage(supply, &uv);
	if (ret != 0) {
		return ret;
	}
	LOG_DBG("VQMMC %d uV, requested %d uV", uv, target);
	return uv == target ? 0 : -EIO;
#else
	return -ENOTSUP;
#endif
}

static int rk_sdmmc_init(const struct device *dev)
{
	const struct rk_sdmmc_config *cfg = dev->config;
	bool biu = false;
	bool ciu = false;
	int ret;

	if (!device_is_ready(cfg->drive.dev) || !device_is_ready(cfg->sample.dev)) {
		return -ENODEV;
	}
	ret = rk_clock_enable(&cfg->biu, &biu);
	if (ret != 0) {
		return ret;
	}
	ret = rk_clock_enable(&cfg->ciu, &ciu);
	if (ret == 0) {
		ret = dw_mmc_init(dev);
	}
#ifdef CONFIG_REGULATOR
	if (ret == 0 && cfg->vqmmc != NULL) {
		struct dw_mmc_data *host = dev->data;
		const struct device *supply = device_get_binding(cfg->vqmmc);

		host->can_1v8 =
			supply != NULL && regulator_is_supported_voltage(supply, 1800000, 1800000);
	}
#endif
	if (ret == 0) {
		ret = pinctrl_apply_state(cfg->pins, PINCTRL_STATE_DEFAULT);
	}
	if (ret == 0) {
		cfg->connect();
		return 0;
	}

	LOG_ERR("SDMMC initialization failed (%d)", ret);
	if (ciu) {
		clock_control_off(cfg->ciu.dev, cfg->ciu.id);
	}
	if (biu) {
		clock_control_off(cfg->biu.dev, cfg->biu.id);
	}
	return ret;
}

#define RK_CLOCK(inst, key, cell)                                                                  \
	{                                                                                          \
		.dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR_BY_NAME(inst, key)),                      \
		.id = UINT_TO_POINTER(DT_INST_CLOCKS_CELL_BY_NAME(inst, key, cell)),               \
	}

#define RK_VQMMC_NAME(inst)                                                                        \
	COND_CODE_1(DT_INST_NODE_HAS_PROP(inst, vqmmc_supply), \
		(DEVICE_DT_NAME(DT_INST_PHANDLE(inst, vqmmc_supply))), (NULL))

#define RK_SDMMC_DEFINE(inst)                                                                      \
	PINCTRL_DT_INST_DEFINE(inst);                                                              \
	static void rk_connect_##inst(void)                                                        \
	{                                                                                          \
		IRQ_CONNECT(DT_INST_IRQN(inst), DT_INST_IRQ(inst, priority), dw_mmc_isr,           \
			    DEVICE_DT_INST_GET(inst), DT_INST_IRQ(inst, flags));                   \
		irq_enable(DT_INST_IRQN(inst));                                                    \
	}                                                                                          \
	static struct dw_mmc_data rk_data_##inst;                                                  \
	static const struct rk_sdmmc_config rk_cfg_##inst = {                                      \
		.host =                                                                            \
			{                                                                          \
				DEVICE_MMIO_ROM_INIT(DT_DRV_INST(inst)),                           \
				.common = SDHC_COMMON_CONFIG_DT_INST_INIT(inst),                   \
				.set_voltage = rk_set_voltage,                                     \
				.tune = rk_tune,                                                   \
				.set_input = rk_set_input,                                         \
			},                                                                         \
		.biu = RK_CLOCK(inst, biu, name),                                                  \
		.drive = RK_CLOCK(inst, ciu_drive, clkid),                                         \
		.sample = RK_CLOCK(inst, ciu_sample, clkid),                                       \
		.ciu = RK_CLOCK(inst, ciu, name),                                                  \
		.pins = PINCTRL_DT_INST_DEV_CONFIG_GET(inst),                                      \
		.vqmmc = RK_VQMMC_NAME(inst),                                                      \
		.connect = rk_connect_##inst,                                                      \
	};                                                                                         \
	DEVICE_DT_INST_DEFINE(inst, rk_sdmmc_init, NULL, &rk_data_##inst, &rk_cfg_##inst,          \
			      POST_KERNEL, CONFIG_SDHC_INIT_PRIORITY, &dw_mmc_api);

DT_INST_FOREACH_STATUS_OKAY(RK_SDMMC_DEFINE)
