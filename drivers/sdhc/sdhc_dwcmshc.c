/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-FileCopyrightText: Copyright 2026, Analog Devices Inc.
 * SPDX-License-Identifier: Apache-2.0
 *
 * Generic SD Host Controller Interface core for DesignWare Cores MSHC.
 */

#include <errno.h>
#include <stdint.h>

#include <zephyr/kernel.h>

#include "sdhc_dwcmshc.h"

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

int sdhc_dwcmshc_set_emmc_timing(const struct device *dev, enum sdhc_timing_mode timing)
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

int sdhc_dwcmshc_set_enhanced_strobe(const struct device *dev, bool enable)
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
	int ret;

#ifdef CONFIG_SDHC_DWCMSHC_ADMA2
	struct sdhc_dwcmshc_host *data = sdhc_dwcmshc_get_host(dev);

	data->standard.adma2_boundary = DWCMSHC_ADMA2_BOUNDARY;
	data->standard.adma2_table = (uint8_t *)data->adma_desc;
	data->standard.adma2_table_size = sizeof(data->adma_desc);
#endif

	if (config->platform_init != NULL) {
		ret = config->platform_init(dev);
		if (ret != 0) {
			return ret;
		}
	}

	sdhc_standard_host_init(dev);

	config->irq_config_func(dev);

	ret = sdhc_standard_init(dev);
	if (ret != 0) {
		return ret;
	}

	(void)sdhc_dwcmshc_vendor_area1(dev);

	return 0;
}
