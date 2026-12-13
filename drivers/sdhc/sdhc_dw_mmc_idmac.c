/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/cache.h>
#include <zephyr/sys/barrier.h>

#include "sdhc_dw_mmc.h"

/* RK3588 TRM, Part 2, tables 3-4 to 3-7. Use a single buffer per descriptor. */
#define DESC_OWN    BIT(31)
#define DESC_CES    BIT(30)
#define DESC_CHAIN  BIT(4)
#define DESC_FIRST  BIT(3)
#define DESC_LAST   BIT(2)
#define DESC_NO_IRQ BIT(1)

BUILD_ASSERT(sizeof(struct dw_mmc_desc) == 16);
BUILD_ASSERT(CONFIG_DCACHE_LINE_SIZE > 0);
#define DESC_SPAN sizeof(((struct dw_mmc_data *)0)->desc)
BUILD_ASSERT(IS_ALIGNED(DESC_SPAN, CONFIG_DCACHE_LINE_SIZE));

/* RK3588 uses physical addresses on this bus. Only accept contiguous pages
 * in the board's RAM window and check the entire range before narrowing.
 */
static bool dma_range(void *buf, size_t len, uint32_t *addr)
{
	const uintptr_t start = (uintptr_t)buf;
	const uintptr_t offset = start % CONFIG_MMU_PAGE_SIZE;
	const uintptr_t ram = CONFIG_SRAM_BASE_ADDRESS;
	const size_t size = CONFIG_SRAM_SIZE * 1024UL;
	uintptr_t page = start - offset;
	uintptr_t phys;
	uintptr_t first;

	if (!IS_ALIGNED(start, CONFIG_DCACHE_LINE_SIZE) ||
	    !IS_ALIGNED(len, CONFIG_DCACHE_LINE_SIZE) || len == 0U || start > UINTPTR_MAX - len ||
	    arch_page_phys_get((void *)page, &phys) != 0) {
		return false;
	}
	first = phys + offset;
	if (first < ram || len > size || first - ram > size - len ||
	    first > UINT32_MAX - (len - 1U)) {
		return false;
	}
	for (size_t i = CONFIG_MMU_PAGE_SIZE; i < len + offset; i += CONFIG_MMU_PAGE_SIZE) {
		uintptr_t next;

		if (arch_page_phys_get((void *)(page + i), &next) != 0 || next != phys + i) {
			return false;
		}
	}
	*addr = (uint32_t)first;
	return true;
}

bool dw_mmc_dma_map(struct dw_mmc_data *host, const struct sdhc_data *data, bool write,
		    uint32_t *base)
{
	const size_t len = data->block_size * data->blocks;
	uint32_t addr;
	int ret;

	if (data->block_size != 512U || len > DW_DMA_BYTES ||
	    !dma_range(host->desc, DESC_SPAN, base) || !dma_range(data->data, len, &addr)) {
		return false;
	}

	for (size_t offset = 0; offset < len; offset += DW_DESC_BYTES) {
		struct dw_mmc_desc *desc = &host->desc[offset / DW_DESC_BYTES];
		bool last = len - offset <= DW_DESC_BYTES;

		desc->control = DESC_OWN | (offset == 0U ? DESC_FIRST : 0U) |
				(last ? DESC_LAST : DESC_CHAIN | DESC_NO_IRQ);
		desc->size = MIN(len - offset, DW_DESC_BYTES);
		desc->buffer = addr + offset;
		desc->next = last ? 0U : *base + (offset / DW_DESC_BYTES + 1U) * sizeof(*desc);
	}

	ret = write ? sys_cache_data_flush_range(data->data, len)
		    : sys_cache_data_flush_and_invd_range(data->data, len);
	if (ret != 0 || sys_cache_data_flush_range(host->desc, DESC_SPAN) != 0) {
		return false;
	}
	barrier_dmem_fence_full();
	return true;
}

int dw_mmc_dma_unmap(struct dw_mmc_data *host, const struct sdhc_data *data, bool write, int result)
{
	const size_t len = data->block_size * data->blocks;

	/* Even a failed read may have written part of the destination. */
	barrier_dmem_fence_full();
	if (!write && sys_cache_data_invd_range(data->data, len) != 0) {
		return -EIO;
	}
	if (result != 0) {
		return result;
	}
	if (sys_cache_data_invd_range(host->desc, DESC_SPAN) != 0) {
		return -EIO;
	}
	for (size_t i = 0; i < DIV_ROUND_UP(len, DW_DESC_BYTES); i++) {
		if ((host->desc[i].control & (DESC_OWN | DESC_CES)) != 0U) {
			return -EIO;
		}
	}
	return 0;
}
