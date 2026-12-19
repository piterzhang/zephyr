/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_DRIVERS_SDHC_SDHC_DWCMSHC_H_
#define ZEPHYR_DRIVERS_SDHC_SDHC_DWCMSHC_H_

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/drivers/sdhc.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>

#include "sdhc_standard_core.h"

/* DWC MSHC HOST_CTRL2[2:0] encodings in eMMC mode. */
#define DWCMSHC_CTRL_EMMC_LEGACY 0x0000U
#define DWCMSHC_CTRL_EMMC_HS_SDR 0x0001U
#define DWCMSHC_CTRL_EMMC_HS200  0x0003U
#define DWCMSHC_CTRL_EMMC_HS_DDR 0x0004U
#define DWCMSHC_CTRL_EMMC_HS400  0x0007U

/* DWC MSHC Vendor Specific Area 1 pointer and register offsets. */
#define DWCMSHC_P_VENDOR_AREA1     0xe8U
#define DWCMSHC_AREA1_MASK         GENMASK(11, 0)
#define DWCMSHC_AREA1_DEFAULT      0x500U
#define DWCMSHC_HOST_CTRL3         0x08U
#define DWCMSHC_CMD_CONFLICT_CHECK BIT(0)
#define DWCMSHC_EMMC_CONTROL       0x2cU
#define DWCMSHC_CARD_IS_EMMC       BIT(0)
#define DWCMSHC_ENHANCED_STROBE    BIT(8)
#define DWCMSHC_EMMC_ATCTRL        0x40U
#define DWCMSHC_ATCTRL_TUNE_STOP   BIT(16)
#define DWCMSHC_ATCTRL_PRE_DELAY   (0x2U << 17U)
#define DWCMSHC_ATCTRL_POST_DELAY  (0x3U << 19U)

/* DWC MSHC ADMA2 descriptors must not cross a 128 MiB address boundary. */
#define DWCMSHC_ADMA2_BOUNDARY (128U * 1024U * 1024U)
#define DWCMSHC_ADMA2_NUM_DESC 128U

#if defined(CONFIG_DCACHE_LINE_SIZE) && (CONFIG_DCACHE_LINE_SIZE > 4)
#define DWCMSHC_ADMA2_DESC_ALIGN CONFIG_DCACHE_LINE_SIZE
#else
#define DWCMSHC_ADMA2_DESC_ALIGN SDHC_STANDARD_ADMA2_ALIGN
#endif

struct sdhc_dwcmshc_host_config {
	struct sdhc_standard_host_common_config standard;
	const void *platform_config;
	int (*platform_init)(const struct device *dev);
	/* Connect and enable the controller interrupt, which runs sdhc_standard_isr(). */
	void (*irq_config_func)(const struct device *dev);
};

struct sdhc_dwcmshc_host {
	struct sdhc_standard_host_common_data standard;
	uint32_t vendor_area1;
#ifdef CONFIG_SDHC_DWCMSHC_ADMA2
	struct sdhc_standard_adma2_desc32 adma_desc[DWCMSHC_ADMA2_NUM_DESC]
		__aligned(DWCMSHC_ADMA2_DESC_ALIGN);
#endif
};

/* Zephyr device data and configuration point directly to these common host structures. */
static inline struct sdhc_dwcmshc_host *sdhc_dwcmshc_get_host(const struct device *dev)
{
	return (struct sdhc_dwcmshc_host *)dev->data;
}

static inline const struct sdhc_dwcmshc_host_config *
sdhc_dwcmshc_get_config(const struct device *dev)
{
	return (const struct sdhc_dwcmshc_host_config *)dev->config;
}

uint32_t sdhc_dwcmshc_vendor_area1(const struct device *dev);
int sdhc_dwcmshc_init(const struct device *dev);
/* For eMMC hosts only: SDHC_TIMING_HS selects High Speed SDR. */
int sdhc_dwcmshc_set_emmc_timing(const struct device *dev, enum sdhc_timing_mode timing);
int sdhc_dwcmshc_set_enhanced_strobe(const struct device *dev, bool enable);
int sdhc_dwcmshc_get_host_props(const struct device *dev, struct sdhc_host_props *props);

#endif /* ZEPHYR_DRIVERS_SDHC_SDHC_DWCMSHC_H_ */
