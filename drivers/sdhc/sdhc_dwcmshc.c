/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-FileCopyrightText: Copyright 2026, Analog Devices Inc.
 * SPDX-License-Identifier: Apache-2.0
 *
 * Generic SD Host Controller Interface core for DesignWare Cores MSHC.
 */

#include <errno.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/cache.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sd/sd_spec.h>
#include <zephyr/sys/byteorder.h>

#include "sdhc_dwcmshc.h"

LOG_MODULE_REGISTER(sdhc_dwcmshc, CONFIG_SDHC_LOG_LEVEL);

void sdhc_dwcmshc_isr(const struct device *dev)
{
	sdhc_standard_isr(dev);
}

int sdhc_dwcmshc_reset(const struct device *dev)
{
	return sdhc_standard_reset(dev);
}

int sdhc_dwcmshc_request(const struct device *dev, struct sdhc_command *cmd, struct sdhc_data *data)
{
	return sdhc_standard_request(dev, cmd, data);
}

static int sdhc_dwcmshc_set_clock(const struct device *dev, uint32_t clock_hz)
{
	const struct sdhc_dwcmshc_host_config *config = sdhc_dwcmshc_get_config(dev);
	int ret;

	if ((config->ops != NULL) && (config->ops->set_clock != NULL)) {
		ret = config->ops->set_clock(dev, clock_hz);
	} else {
		ret = sdhc_standard_clock_set(dev, clock_hz);
	}

	return ret;
}

uint32_t sdhc_dwcmshc_vendor_area1(const struct device *dev)
{
	struct sdhc_dwcmshc_host *host = sdhc_dwcmshc_get_host(dev);

	if (host->vendor_area1 == 0U) {
		host->vendor_area1 = sdhc_standard_read16(dev, DWCMSHC_P_VENDOR_AREA1) &
				     DWCMSHC_AREA1_MASK;
		if (host->vendor_area1 == 0U) {
			host->vendor_area1 = DWCMSHC_AREA1_DEFAULT;
		}
	}

	return host->vendor_area1;
}

static int sdhc_dwcmshc_set_emmc_timing(const struct device *dev, enum sdhc_timing_mode timing)
{
	const struct sdhc_host_props *props = &DEV_DATA(dev)->props;
	uint16_t mode;
	uint16_t ctrl2;
	uint8_t ctrl1;

	switch (timing) {
	case SDHC_TIMING_LEGACY:
		mode = DWCMSHC_CTRL_EMMC_LEGACY;
		break;
	case SDHC_TIMING_HS:
		if (props->host_caps.high_spd_support == 0U) {
			return -ENOTSUP;
		}
		mode = DWCMSHC_CTRL_EMMC_HS_SDR;
		break;
	case SDHC_TIMING_HS200:
		if (!props->hs200_support) {
			return -ENOTSUP;
		}
		mode = DWCMSHC_CTRL_EMMC_HS200;
		break;
	case SDHC_TIMING_DDR52:
		if (props->host_caps.ddr50_support == 0U) {
			return -ENOTSUP;
		}
		mode = DWCMSHC_CTRL_EMMC_HS_DDR;
		break;
	case SDHC_TIMING_HS400: {
		uint32_t reg;
		uint32_t vendor;

		if (!props->hs400_support) {
			return -ENOTSUP;
		}

		/* Enable the eMMC data strobe path before selecting HS400. */
		reg = sdhc_dwcmshc_vendor_area1(dev) + DWCMSHC_EMMC_CONTROL;
		vendor = sdhc_standard_read32(dev, reg) | DWCMSHC_CARD_IS_EMMC;
		sdhc_standard_write32(dev, reg, vendor);
		mode = DWCMSHC_CTRL_EMMC_HS400;
		break;
	}
	default:
		return sdhc_standard_timing_set(dev, timing);
	}

	ctrl1 = sdhc_standard_read8(dev, SDHC_REG_HOST_CTRL1);
	if ((timing == SDHC_TIMING_HS) || (timing == SDHC_TIMING_HS400)) {
		ctrl1 |= SDHC_REG_HOST_CTRL1_HIGH_SPEED;
	} else {
		ctrl1 &= ~SDHC_REG_HOST_CTRL1_HIGH_SPEED;
	}

	ctrl2 = sdhc_standard_read16(dev, SDHC_REG_HOST_CTRL2);
	ctrl2 = (ctrl2 & ~SDHC_REG_HOST_CTRL2_UHS_MASK) | mode;
	sdhc_standard_write8(dev, SDHC_REG_HOST_CTRL1, ctrl1);
	sdhc_standard_write16(dev, SDHC_REG_HOST_CTRL2, ctrl2);

	return 0;
}

static int sdhc_dwcmshc_set_enhanced_strobe(const struct device *dev, bool enable)
{
	uint32_t reg = sdhc_dwcmshc_vendor_area1(dev) + DWCMSHC_EMMC_CONTROL;
	uint32_t vendor = sdhc_standard_read32(dev, reg);

	if (enable) {
		vendor |= DWCMSHC_ENHANCED_STROBE;
	} else {
		vendor &= ~DWCMSHC_ENHANCED_STROBE;
	}
	sdhc_standard_write32(dev, reg, vendor);
	if (enable) {
		k_busy_wait(100U);
	}

	return 0;
}

int sdhc_dwcmshc_set_io(const struct device *dev, struct sdhc_io *ios)
{
	struct sdhc_standard_host_common_data *data = DEV_DATA(dev);
	struct sdhc_io *io = &data->io;
	int ret = 0;

	LOG_DBG("clock %u, bus mode %d, power %d, width %d, timing %s, driver %d, signal %s",
		(uint32_t)ios->clock, ios->bus_mode, ios->power_mode, ios->bus_width,
		sdhc_timing_mode_str(ios->timing), ios->driver_type,
		sd_voltage_str(ios->signal_voltage));

	if ((ios->bus_mode == SDHC_BUSMODE_OPENDRAIN) ||
	    ((ios->timing == SDHC_TIMING_HS400) && !data->props.hs400_support) ||
	    (ios->enhanced_strobe &&
	     ((ios->timing != SDHC_TIMING_HS400) || !data->props.hs400_enhanced_strobe_support))) {
		return -ENOTSUP;
	}

	if ((ios->clock != 0) &&
	    (((uint32_t)ios->clock > data->props.f_max) ||
	     ((uint32_t)ios->clock < data->props.f_min))) {
		return -ENOTSUP;
	}

	(void)k_mutex_lock(&data->lock, K_FOREVER);

	if ((ios->power_mode != 0) && (ios->power_mode != io->power_mode)) {
		if (ios->power_mode == SDHC_POWER_OFF) {
			sdhc_standard_power_off(dev);
			io->clock = 0;
		} else {
			data->init_clocks_needed = true;
			ret = sdhc_standard_power_on(dev);
			if (ret != 0) {
				goto out;
			}
		}
		io->power_mode = ios->power_mode;
	}

	if ((ios->signal_voltage != 0) && (ios->signal_voltage != io->signal_voltage)) {
		ret = sdhc_standard_signal_voltage_set(dev, ios->signal_voltage);
		if (ret != 0) {
			goto out;
		}
		io->signal_voltage = ios->signal_voltage;
	}

	if ((ios->driver_type != 0) && (ios->driver_type != io->driver_type)) {
		ret = sdhc_standard_driver_type_set(dev, ios->driver_type);
		if (ret != 0) {
			goto out;
		}
		io->driver_type = ios->driver_type;
	}

	if ((ios->timing != 0) && (ios->timing != io->timing)) {
		/* Stop the SD clock while the bus speed mode changes to avoid glitches */
		ret = sdhc_standard_sd_clock_stop(dev);
		if (ret != 0) {
			goto out;
		}
		io->clock = 0;

		ret = sdhc_dwcmshc_set_emmc_timing(dev, ios->timing);
		if (ret != 0) {
			goto out;
		}
		io->timing = ios->timing;
	}

	if (ios->clock != io->clock) {
		ret = sdhc_dwcmshc_set_clock(dev, ios->clock);
		if (ret != 0) {
			io->clock = 0;
			goto out;
		}
		io->clock = ios->clock;
	}

	if ((ios->bus_width != 0) && (ios->bus_width != io->bus_width)) {
		ret = sdhc_standard_bus_width_set(dev, ios->bus_width);
		if (ret != 0) {
			goto out;
		}
		io->bus_width = ios->bus_width;
	}

	if (ios->clock != 0 && data->init_clocks_needed) {
		/* Delay 74 clock cycles for SD card initialization */
		uint32_t delay_us =
			MAX(DIV_ROUND_UP(SDHC_STANDARD_INIT_CLOCK_CYCLES * USEC_PER_SEC,
			    ios->clock), SDHC_STANDARD_MIN_INIT_DELAY_US);

		k_usleep(delay_us);
		data->init_clocks_needed = false;
	}

	ret = sdhc_dwcmshc_set_enhanced_strobe(dev, ios->enhanced_strobe);
	if (ret == 0) {
		io->enhanced_strobe = ios->enhanced_strobe;
	}

out:
	k_mutex_unlock(&data->lock);

	return ret;
}

int sdhc_dwcmshc_get_card_present(const struct device *dev)
{
	const struct sdhc_dwcmshc_host_config *config = sdhc_dwcmshc_get_config(dev);

	if (config->non_removable) {
		return 1;
	}

	if ((config->ops != NULL) && (config->ops->get_card_present != NULL)) {
		return config->ops->get_card_present(dev);
	}

	return sdhc_standard_get_card_present(dev);
}

int sdhc_dwcmshc_execute_tuning(const struct device *dev)
{
	return sdhc_standard_execute_tuning(dev);
}

int sdhc_dwcmshc_card_busy(const struct device *dev)
{
	return sdhc_standard_card_busy(dev);
}

int sdhc_dwcmshc_get_host_props(const struct device *dev, struct sdhc_host_props *props)
{
	int ret = sdhc_standard_get_host_props(dev, props);

	/* VDD1 capabilities alone do not describe the board's eMMC signaling voltage. */
	if ((ret == 0) && (props->hs200_support || props->hs400_support)) {
		props->host_caps.vol_180_support = 1U;
	}

	return ret;
}

int sdhc_dwcmshc_init(const struct device *dev)
{
	const struct sdhc_dwcmshc_host_config *config = sdhc_dwcmshc_get_config(dev);
	struct sdhc_dwcmshc_host *data = sdhc_dwcmshc_get_host(dev);
	int ret;

#ifdef CONFIG_SDHC_DWCMSHC_ADMA2
	data->standard.adma2_boundary = DWCMSHC_ADMA2_BOUNDARY;
	data->standard.adma2_table = (uint8_t *)data->adma_desc;
	data->standard.adma2_table_size = sizeof(data->adma_desc);
#endif

	if ((config->ops != NULL) && (config->ops->init != NULL)) {
		ret = config->ops->init(dev);
		if (ret != 0) {
			return ret;
		}
	}

	sdhc_standard_host_init(dev);

	config->irq_config_func(dev);

	if (config->ops != NULL) {
		data->standard.reset = config->ops->reset;
	}

	ret = sdhc_standard_init(dev);
	if (ret != 0) {
		return ret;
	}

	(void)sdhc_dwcmshc_vendor_area1(dev);

	return 0;
}
