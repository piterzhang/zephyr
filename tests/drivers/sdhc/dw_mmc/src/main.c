/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/cache.h>
#include <zephyr/sd/sd_spec.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/ztest.h>

/* Provide the MMU and cache operations of a 32-bit DMA target on native_sim. */
#undef CONFIG_SRAM_BASE_ADDRESS
#undef CONFIG_SRAM_SIZE
#undef CONFIG_DCACHE_LINE_SIZE
#undef CONFIG_MMU_PAGE_SIZE
#define CONFIG_SDHC_DW_MMC_IDMAC 1
#define CONFIG_DCACHE_LINE_SIZE  64
#define CONFIG_MMU_PAGE_SIZE     4096
#define CONFIG_SRAM_BASE_ADDRESS 0x10000000U
#define CONFIG_SRAM_SIZE         32768
#include "sdhc_dw_mmc.h"
#include "sdhc_dw_mmc_regs.h"
#include "sdhc_dw_mmc_tuning.h"

static struct dw_mmc_data host;
static uint32_t regs[DW_FIFO / 4 + 1];
static bool stuck;
static bool fifo_reset;
static bool dma_reset;
static bool swr_after_dma_reset;
static uintptr_t unmapped_page;
static void *invalidated;
static unsigned int active_reads;
static bool reset_while_active;
static bool abort_transfer;
static unsigned int invalidations;
static unsigned int clock_changes;

#define REG(offset) regs[(offset) / 4]

static int translate(void *addr, uintptr_t *phys)
{
	if ((uintptr_t)addr == unmapped_page) {
		return -EFAULT;
	}
	*phys = CONFIG_SRAM_BASE_ADDRESS + ((uintptr_t)addr & 0xffffffU);
	return 0;
}

static uint32_t model_read(uint32_t offset)
{
	if (offset == DW_STATUS && active_reads != 0U) {
		active_reads--;
		return DW_DATA_ACTIVE;
	}
	return REG(offset);
}

static void model_write(uint32_t value, uint32_t offset)
{
	if (offset == DW_CTRL && value == DW_FIFO_RESET) {
		fifo_reset = true;
	}
	if (offset == DW_CTRL && value == (DW_CTRL_IRQ | DW_DMA_RESET)) {
		dma_reset = true;
	}
	if (offset == DW_BMOD && value == DW_BMOD_SWR && dma_reset) {
		swr_after_dma_reset = true;
	}
	if (offset == DW_RINTSTS || offset == DW_IDSTS) {
		REG(offset) &= ~value;
		return;
	}
	if (offset == DW_CMD) {
		value &= ~DW_START;
		if (abort_transfer && (value & DW_DATA) != 0U) {
			stuck = true;
		}
	} else if (offset == DW_CTRL && !stuck) {
		if ((value & DW_RESET) != 0U) {
			reset_while_active = active_reads != 0U;
			active_reads = 0U;
		}
		value &= ~DW_RESET;
	} else if (offset == DW_BMOD && !stuck) {
		value &= ~DW_BMOD_SWR;
	}
	REG(offset) = value;
}

#undef sys_cache_data_flush_range
#undef sys_cache_data_invd_range
#undef sys_cache_data_flush_and_invd_range
#define sys_cache_data_flush_range(addr, size)          0
#define sys_cache_data_invd_range(addr, size)           (invalidated = (addr), invalidations++, 0)
#define sys_cache_data_flush_and_invd_range(addr, size) 0
#define arch_page_phys_get                              translate
#include "sdhc_dw_mmc_idmac.c"

#undef DEVICE_MMIO_MAP
#undef DEVICE_MMIO_GET
#undef sys_read32
#undef sys_write32
#define DEVICE_MMIO_MAP(dev, flags) ((void)0)
#define DEVICE_MMIO_GET(dev)        0U
#define sys_read32                  model_read
#define sys_write32                 model_write
#include "sdhc_dw_mmc.c"

static int set_input(const struct device *dev, uint32_t hz, uint32_t *rate)
{
	clock_changes++;
	*rate = hz;
	return 0;
}

static int tune(const struct device *dev)
{
	return 0;
}

static const struct dw_mmc_config cfg = {
	.common.min_bus_freq = 400000,
	.common.max_bus_freq = 200000000,
	.common.bus_width = 4,
	.common.sd_uhs_modes = SDHC_COMMON_SD_UHS_SDR104,
	.set_input = set_input,
	.tune = tune,
};
DEVICE_DEFINE(mock_mshc, "mock_mshc", NULL, NULL, &host, &cfg, POST_KERNEL,
	      CONFIG_SDHC_INIT_PRIORITY, &dw_mmc_api);

static const struct device *const dev = DEVICE_GET(mock_mshc);
static uint8_t buf[DW_DMA_BYTES + 512] __aligned(CONFIG_DCACHE_LINE_SIZE);
static struct sdhc_io io;
static struct sdhc_data data;

static void before(void *fixture)
{
	memset(regs, 0, sizeof(regs));
	memset(buf, 0xa5, sizeof(buf));
	stuck = false;
	abort_transfer = false;
	invalidations = 0;
	clock_changes = 0;
	host.can_1v8 = true;
	io = (struct sdhc_io){
		.clock = 400000,
		.power_mode = SDHC_POWER_ON,
		.signal_voltage = SD_VOL_3_3_V,
		.bus_width = SDHC_BUS_WIDTH1BIT,
		.bus_mode = SDHC_BUSMODE_PUSHPULL,
		.timing = SDHC_TIMING_LEGACY,
	};
	data = (struct sdhc_data){.data = buf, .block_size = 512, .blocks = 1, .timeout_ms = 1};
	unmapped_page = UINTPTR_MAX;
	zassert_ok(dw_mmc_init(dev));
	fifo_reset = false;
	dma_reset = false;
	swr_after_dma_reset = false;
	zassert_ok(sdhc_set_io(dev, &io));
}

ZTEST(dw_mmc, test_descriptor_chain)
{
	uint32_t base;

	data.blocks = 9;
	zassert_true(dw_mmc_dma_map(&host, &data, false, &base));
	zassert_equal(host.desc[0].size, 4096);
	zassert_equal(host.desc[0].next, base + sizeof(host.desc[0]));
	zassert_equal(host.desc[0].control, DESC_OWN | DESC_FIRST | DESC_CHAIN | DESC_NO_IRQ);
	zassert_equal(host.desc[1].control, DESC_OWN | DESC_LAST);
	zassert_equal(host.desc[1].size, 512);
	zassert_equal(host.desc[1].buffer, host.desc[0].buffer + 4096);
	zassert_equal(host.desc[1].next, 0);
	data.blocks = 512;
	zassert_true(dw_mmc_dma_map(&host, &data, false, &base));
	zassert_equal(host.desc[63].next, 0);
	data.blocks++;
	zassert_false(dw_mmc_dma_map(&host, &data, false, &base));
	data.blocks = 1;
	data.data = buf + 1;
	zassert_false(dw_mmc_dma_map(&host, &data, false, &base));
}

ZTEST(dw_mmc, test_direct_mapping)
{
	uint32_t base;
	uintptr_t phys = 0;

	zassert_ok(translate(buf, &phys));
	zassert_true(dw_mmc_dma_map(&host, &data, true, &base));
	zassert_equal(host.desc[0].buffer, phys);
	host.desc[0].control &= ~DESC_OWN;
	zassert_ok(dw_mmc_dma_unmap(&host, &data, true, 0));
	zassert_equal(invalidations, 1);

	zassert_true(dw_mmc_dma_map(&host, &data, false, &base));
	zassert_equal(host.desc[0].buffer, phys);
	zassert_equal(dw_mmc_dma_unmap(&host, &data, false, 0), -EIO);
	host.desc[0].control = DESC_CES;
	zassert_equal(dw_mmc_dma_unmap(&host, &data, false, 0), -EIO);

	data.blocks = 16;
	unmapped_page = ROUND_DOWN((uintptr_t)buf, CONFIG_MMU_PAGE_SIZE) + CONFIG_MMU_PAGE_SIZE;
	zassert_false(dw_mmc_dma_map(&host, &data, false, &base));
}

ZTEST(dw_mmc, test_pending_dma_request)
{
	REG(DW_STATUS) = DW_DMA_REQ;
	zassert_equal(sdhc_hw_reset(dev), -ETIMEDOUT);
	zassert_true(host.fault);
	zassert_false(fifo_reset);
	REG(DW_STATUS) = 0;
	zassert_ok(sdhc_hw_reset(dev));
	zassert_true(fifo_reset);
	zassert_false(host.fault);
}

ZTEST(dw_mmc, test_dma_abort_and_reuse)
{
	struct sdhc_command cmd = {
		.opcode = SD_READ_SINGLE_BLOCK,
		.response_type = SD_RSP_TYPE_R1,
		.timeout_ms = 1,
	};
	struct dw_request req = {0};

	zassert_ok(dw_prepare(&req, &cmd, &data));
	zassert_ok(dw_dma_start(dev, &req, &cmd, &data));
	zassert_equal(req.dma_event, DW_ID_RI);
	zassert_equal(dw_dma_stop(dev, &req, &data, -ETIMEDOUT), -ETIMEDOUT);
	zassert_false(host.fault);
	zassert_equal(REG(DW_IDINTEN), 0);
	zassert_equal(REG(DW_BMOD), 0);
	zassert_true(swr_after_dma_reset);
	zassert_ok(dw_recover(dev, &req));
	zassert_true(fifo_reset);
	zassert_equal_ptr(invalidated, buf);
	zassert_equal(invalidations, 1);

	/* A successful abort permits the next transfer to reuse the descriptors. */
	zassert_ok(dw_dma_start(dev, &req, &cmd, &data));
	host.desc[0].control &= ~DESC_OWN;
	zassert_ok(dw_dma_stop(dev, &req, &data, 0));
	zassert_equal(invalidations, 3);
}

ZTEST(dw_mmc, test_abort_and_reset_timeout)
{
	struct sdhc_command cmd = {
		.opcode = SD_READ_SINGLE_BLOCK,
		.response_type = SD_RSP_TYPE_R1,
		.timeout_ms = 1,
	};
	uintptr_t phys = 0;

	abort_transfer = true;
	zassert_equal(sdhc_request(dev, &cmd, &data), -ETIMEDOUT);
	zassert_true(host.fault);
	zassert_not_equal(REG(DW_CTRL) & DW_RESET, 0);
	zassert_equal(data.bytes_xfered, 0);
	zassert_equal(invalidations, 1);
	zassert_equal_ptr(invalidated, buf);
	zassert_ok(translate(buf, &phys));
	zassert_equal(host.desc[0].buffer, phys);
	zassert_equal(sdhc_request(dev, &cmd, &data), -EIO);
	io.power_mode = SDHC_POWER_OFF;
	zassert_equal(sdhc_set_io(dev, &io), -ETIMEDOUT);
	stuck = false;
	REG(DW_IDSTS) = DW_ID_FSM;
	zassert_equal(sdhc_set_io(dev, &io), -ETIMEDOUT);
	zassert_true(host.fault);
	REG(DW_IDSTS) = 0;
	zassert_ok(sdhc_set_io(dev, &io));
	zassert_false(host.fault);
	io.power_mode = SDHC_POWER_ON;
	zassert_ok(sdhc_set_io(dev, &io));
}

ZTEST(dw_mmc, test_fifo_tail)
{
	struct dw_request req = {.cursor = buf + 1, .remaining = 3};

	REG(DW_STATUS) = FIELD_PREP(DW_COUNT, 1);
	REG(DW_FIFO) = 0x44332211;
	zassert_ok(dw_service(dev, &req, DW_DTO));
	zassert_equal(req.remaining, 0);
	zassert_equal(buf[0], 0xa5);
	zassert_equal(buf[1], 0x11);
	zassert_equal(buf[3], 0x33);
	zassert_equal(buf[4], 0xa5);
	REG(DW_STATUS) = FIELD_PREP(DW_COUNT, DW_FIFO_WORDS + 1);
	zassert_equal(dw_pio(dev, &req), -EIO);
}

ZTEST(dw_mmc, test_invalid_request)
{
	struct dw_request req = {0};
	struct sdhc_command cmd = {.opcode = 64, .response_type = SD_RSP_TYPE_R1};

	zassert_equal(dw_prepare(&req, &cmd, NULL), -EINVAL);
	cmd.opcode = SD_READ_SINGLE_BLOCK;
	zassert_equal(dw_prepare(&req, &cmd, NULL), -EINVAL);
	data.blocks = 2;
	zassert_equal(dw_prepare(&req, &cmd, &data), -EINVAL);
	cmd.opcode = SD_READ_MULTIPLE_BLOCK;
	data.blocks = UINT32_MAX;
	zassert_equal(dw_prepare(&req, &cmd, &data), -EINVAL);
}

ZTEST(dw_mmc, test_cmd11)
{
	struct dw_request req = {0};
	struct sdhc_command cmd = {.opcode = SD_VOL_SWITCH, .response_type = SD_RSP_TYPE_R1};

	zassert_equal(dw_prepare(&req, &cmd, &data), -EINVAL);
	zassert_ok(dw_prepare(&req, &cmd, NULL));
	zassert_ok(dw_service(dev, &req, DW_VOLT_EVENT));
	zassert_true(dw_complete(&req));
	host.switch_clock = io.clock;
	zassert_equal(sdhc_request(dev, &cmd, NULL), -EBUSY);
	zassert_equal(sdhc_set_io(dev, &io), -EINVAL);
	io.clock = 0;
	zassert_ok(sdhc_set_io(dev, &io));
	io.signal_voltage = SD_VOL_1_8_V;
	zassert_ok(sdhc_set_io(dev, &io));
	io.clock = 400000;
	REG(DW_RINTSTS) = DW_VOLT_EVENT | DW_DONE;
	zassert_ok(sdhc_set_io(dev, &io));
	zassert_equal(host.switch_clock, 0);
	zassert_equal(host.actual_clock, io.clock);
}

ZTEST(dw_mmc, test_repeated_io)
{
	io.signal_voltage = SD_VOL_1_8_V;
	io.bus_width = SDHC_BUS_WIDTH4BIT;
	io.timing = SDHC_TIMING_SDR104;
	io.clock = 200000000;
	zassert_ok(sdhc_set_io(dev, &io));
	zassert_true(host.needs_tuning);
	zassert_ok(sdhc_execute_tuning(dev));
	zassert_ok(sdhc_set_io(dev, &io));
	zassert_false(host.needs_tuning);
	zassert_equal(clock_changes, 2);
	io.clock /= 2;
	zassert_ok(sdhc_set_io(dev, &io));
	zassert_true(host.needs_tuning);
	zassert_equal(clock_changes, 3);
}

ZTEST(dw_mmc, test_tuning_recovery)
{
	struct dw_request req = {.command = SD_SEND_TUNING_BLOCK, .seen = DW_RCRC};

	/* The data phase can outlast the response CRC interrupt. */
	active_reads = 3U;
	zassert_ok(dw_recover(dev, &req));
	zassert_false(reset_while_active);

	/* A missing start bit must not delay recovery. */
	req.seen = DW_SBE;
	active_reads = 3U;
	zassert_ok(dw_recover(dev, &req));
	zassert_true(reset_while_active);

	/* A stuck data phase still needs a reset after the bounded wait. */
	req.seen = DW_RCRC;
	active_reads = UINT_MAX;
	zassert_ok(dw_recover(dev, &req));
	zassert_true(reset_while_active);
	zassert_equal(active_reads, 0);
}

ZTEST(dw_mmc, test_tuning_windows)
{
	uint32_t center;

	zassert_equal(dw_mmc_tuning_center(0, &center), -EIO);
	zassert_equal(dw_mmc_tuning_center(GENMASK(24, 23) | 3U, &center), -EIO);
	zassert_ok(dw_mmc_tuning_center(GENMASK(24, 22) | 7U, &center));
	zassert_equal(center, 1);
	zassert_ok(dw_mmc_tuning_center(GENMASK(24, 21) | 7U, &center));
	zassert_equal(center, 22);
	zassert_ok(dw_mmc_tuning_center(GENMASK(24, 0) & ~BIT(10), &center));
	zassert_equal(center, 17);
}

ZTEST_SUITE(dw_mmc, NULL, NULL, before, NULL, NULL);
