/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_DRIVERS_SDHC_SDHC_DW_MMC_H_
#define ZEPHYR_DRIVERS_SDHC_SDHC_DW_MMC_H_

#include <zephyr/kernel.h>
#include <zephyr/sys/device_mmio.h>

#include "sdhc_common.h"

struct dw_mmc_config {
	DEVICE_MMIO_ROM;
	struct sdhc_common_config common;
	/* Set the source with SDCLK gated and return the effective divider input. */
	int (*set_input)(const struct device *dev, uint32_t target, uint32_t *input);
	int (*set_voltage)(const struct device *dev, enum sd_voltage voltage);
	int (*tune)(const struct device *dev);
};

#ifdef CONFIG_SDHC_DW_MMC_IDMAC
#define DW_DESC_BYTES 4096U
#define DW_DESC_COUNT 64U
#define DW_DMA_BYTES  (DW_DESC_COUNT * DW_DESC_BYTES)

struct dw_mmc_desc {
	uint32_t control;
	uint32_t size;
	uint32_t buffer;
	uint32_t next;
};
#endif

struct dw_mmc_data {
	DEVICE_MMIO_RAM;
	struct k_mutex lock;
	struct k_spinlock irq_lock;
	struct k_sem wake;
	uint32_t actual_clock;
	uint32_t requested_clock;
	/* Nonzero only between CMD11 and completion of the voltage switch. */
	uint32_t switch_clock;
	enum sd_voltage voltage;
	enum sdhc_timing_mode timing;
	bool can_1v8;
	bool needs_tuning;
	bool fault;
#ifdef CONFIG_SDHC_DW_MMC_IDMAC
	struct dw_mmc_desc desc[DW_DESC_COUNT] __aligned(CONFIG_DCACHE_LINE_SIZE);
#endif
};

#ifdef CONFIG_SDHC_DW_MMC_IDMAC
bool dw_mmc_dma_map(struct dw_mmc_data *host, const struct sdhc_data *data, bool write,
		    uint32_t *base);
int dw_mmc_dma_unmap(struct dw_mmc_data *host, const struct sdhc_data *data, bool write,
		     int result);
#endif

extern const struct sdhc_driver_api dw_mmc_api;

/* Called with the host mutex held throughout tuning. */
int dw_mmc_tuning_block(const struct device *dev);
int dw_mmc_init(const struct device *dev);
void dw_mmc_isr(const struct device *dev);

#endif /* ZEPHYR_DRIVERS_SDHC_SDHC_DW_MMC_H_ */
