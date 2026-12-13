/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

/* RK3588 TRM, Part 2, chapter 3: Mobile Storage Host Controller. */
#include <zephyr/logging/log.h>
#include <zephyr/sd/sd_spec.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/sys_io.h>

#include "sdhc_dw_mmc.h"

LOG_MODULE_REGISTER(dw_mmc, CONFIG_SDHC_LOG_LEVEL);

/* Register map and fields, sections 3.4.1 and 3.4.2. */
#define DW_CTRL        0x00
#define DW_CTRL_IDMAC  BIT(25)
#define DW_CTRL_DMA    BIT(5)
#define DW_CTRL_IRQ    BIT(4)
#define DW_RESET       GENMASK(2, 0)
#define DW_PWREN       0x04
#define DW_CLKDIV      0x08
#define DW_CLKENA      0x10
#define DW_TMOUT       0x14
#define DW_CTYPE       0x18
#define DW_BLKSIZ      0x1c
#define DW_BYTCNT      0x20
#define DW_INTMASK     0x24
#define DW_CMDARG      0x28
#define DW_CMD         0x2c
#define DW_START       BIT(31)
#define DW_SWITCH      BIT(28)
#define DW_HOLD        BIT(29)
#define DW_UPDATE      BIT(21)
#define DW_INIT        BIT(15)
#define DW_STOP        BIT(14)
#define DW_WAIT        BIT(13)
#define DW_AUTO_STOP   BIT(12)
#define DW_WRITE       BIT(10)
#define DW_DATA        BIT(9)
#define DW_CRC         BIT(8)
#define DW_LONG        BIT(7)
#define DW_RESP        BIT(6)
#define DW_RESP_REG(i) (0x30 + 4U * (i))
#define DW_MINTSTS     0x40
#define DW_RINTSTS     0x44
#define DW_STATUS      0x48
#define DW_COUNT       GENMASK(29, 17)
#define DW_DATA_ACTIVE BIT(10)
#define DW_BUSY        BIT(9)
#define DW_FIFOTH      0x4c
#define DW_CDETECT     0x50
#define DW_UHS         0x74
#define DW_BMOD        0x80
#define DW_BMOD_DE     BIT(7)
#define DW_BMOD_FB     BIT(1)
#define DW_BMOD_SWR    BIT(0)
#define DW_DBADDR      0x88
#define DW_IDSTS       0x8c
#define DW_ID_FSM      GENMASK(16, 13)
#define DW_ID_AIS      BIT(9)
#define DW_ID_NIS      BIT(8)
#define DW_ID_CES      BIT(5)
#define DW_ID_DU       BIT(4)
#define DW_ID_FBE      BIT(2)
#define DW_ID_RI       BIT(1)
#define DW_ID_TI       BIT(0)
#define DW_ID_ERRORS   (DW_ID_CES | DW_ID_DU | DW_ID_FBE)
#define DW_ID_EVENTS   (DW_ID_ERRORS | DW_ID_RI | DW_ID_TI | DW_ID_AIS | DW_ID_NIS)
#define DW_IDINTEN     0x90
#define DW_CARDTHRCTL  0x100
#define DW_FIFO        0x200
#define DW_FIFO_WORDS  256U

/* Table 3-1. The error bits are independent of command/data completion. */
#define DW_EBE         BIT(15)
#define DW_ACD         BIT(14)
#define DW_SBE         BIT(13)
#define DW_HLE         BIT(12)
#define DW_FRUN        BIT(11)
#define DW_VOLT_EVENT  BIT(10) /* HTO during ordinary commands */
#define DW_HTO         BIT(10)
#define DW_DRTO        BIT(9)
#define DW_RTO         BIT(8)
#define DW_DCRC        BIT(7)
#define DW_RCRC        BIT(6)
#define DW_RXDR        BIT(5)
#define DW_TXDR        BIT(4)
#define DW_DTO         BIT(3)
#define DW_DONE        BIT(2)
#define DW_RE          BIT(1)
#define DW_CD          BIT(0)
#define DW_TIMEOUTS    (DW_HTO | DW_DRTO | DW_RTO)
#define DW_ERRORS      (DW_TIMEOUTS | DW_EBE | DW_SBE | DW_FRUN | DW_HLE | DW_DCRC | DW_RE)
#define DW_RESET_US    10000U
#define DW_RECOVERY_MS 100U

/* Request storage stays on the caller's stack. The ISR never borrows it. */
struct dw_request {
	uint32_t command;
	uint32_t mask;
	uint32_t needed;
	uint32_t seen;
	uint32_t remaining;
	uint8_t *cursor;
	bool stalled;
	uint32_t dma_event;
	bool dma_done;
};

static inline uint32_t dw_read(const struct device *dev, uint32_t reg)
{
	return sys_read32(DEVICE_MMIO_GET(dev) + reg);
}

static inline void dw_write(const struct device *dev, uint32_t reg, uint32_t value)
{
	sys_write32(value, DEVICE_MMIO_GET(dev) + reg);
}

static int dw_present(const struct device *dev)
{
	return (dw_read(dev, DW_CDETECT) & BIT(0)) == 0U;
}

static int dw_busy(const struct device *dev)
{
	return (dw_read(dev, DW_STATUS) & DW_BUSY) != 0U;
}

static int dw_wait_idle(const struct device *dev, k_timepoint_t limit)
{
	while ((dw_read(dev, DW_STATUS) & (DW_BUSY | DW_DATA_ACTIVE)) != 0U) {
		if (!dw_present(dev)) {
			return -ENODEV;
		}
		if (sys_timepoint_expired(limit)) {
			return -ETIMEDOUT;
		}
		k_usleep(50);
	}
	return 0;
}

/* Clock-only commands clear START without raising command done (3.6.2.3). */
static int dw_update(const struct device *dev)
{
	struct dw_mmc_data *host = dev->data;
	uint32_t flags = host->switch_clock != 0U ? DW_SWITCH : DW_WAIT;

	for (int i = 0; i < 2; i++) {
		dw_write(dev, DW_RINTSTS, DW_HLE);
		dw_write(dev, DW_CMD, DW_START | DW_UPDATE | flags);
		if (!WAIT_FOR((dw_read(dev, DW_CMD) & DW_START) == 0U ||
				      (dw_read(dev, DW_RINTSTS) & DW_HLE) != 0U,
			      DW_RESET_US, k_busy_wait(1))) {
			return -ETIMEDOUT;
		}
		if ((dw_read(dev, DW_RINTSTS) & DW_HLE) == 0U) {
			return 0;
		}
	}
	return -EIO;
}

static int dw_gate(const struct device *dev)
{
	struct dw_mmc_data *host = dev->data;
	int ret;

	dw_write(dev, DW_CLKENA, 0);
	ret = dw_update(dev);
	if (ret == 0) {
		host->actual_clock = 0;
	}
	return ret;
}

static int dw_set_clock(const struct device *dev, uint32_t target)
{
	const struct dw_mmc_config *cfg = dev->config;
	struct dw_mmc_data *host = dev->data;
	uint32_t input;
	uint32_t divider;
	int ret;

	ret = cfg->set_input(dev, target, &input);
	if (ret != 0) {
		return ret;
	}
	/* CLKDIV = 0 bypasses the divider. Other values divide by 2*n. */
	divider = input <= target ? 0U : DIV_ROUND_UP((uint64_t)input, 2U * target);
	if (input == 0U || divider > UINT8_MAX) {
		return -ERANGE;
	}
	dw_write(dev, DW_CLKDIV, divider);
	ret = dw_update(dev);
	if (ret != 0) {
		return ret;
	}
	dw_write(dev, DW_CLKENA, BIT(0));
	ret = dw_update(dev);
	if (ret == 0) {
		host->requested_clock = target;
		host->actual_clock = divider == 0U ? input : input / (2U * divider);
		LOG_DBG("Requested %u Hz, SDCLK %u Hz", target, host->actual_clock);
	}
	return ret;
}

static uint32_t dw_uhs_modes(const struct device *dev)
{
	const struct dw_mmc_config *cfg = dev->config;
	const struct dw_mmc_data *host = dev->data;
	uint32_t modes =
		cfg->common.sd_uhs_modes & (SDHC_COMMON_SD_UHS_SDR50 | SDHC_COMMON_SD_UHS_SDR104);

	if (!host->can_1v8 || cfg->common.bus_width != 4U || cfg->tune == NULL ||
	    cfg->common.max_bus_freq <= SD_CLOCK_50MHZ) {
		return 0;
	}
	if (cfg->common.max_bus_freq <= SD_CLOCK_100MHZ) {
		modes &= ~SDHC_COMMON_SD_UHS_SDR104;
	}
	return modes;
}

static uint32_t dw_max_clock(const struct device *dev, const struct sdhc_io *io)
{
	uint32_t modes = dw_uhs_modes(dev);

	if (io->signal_voltage == SD_VOL_3_3_V) {
		return io->timing == SDHC_TIMING_LEGACY || io->timing == SDHC_TIMING_HS
			       ? SD_CLOCK_50MHZ
			       : 0U;
	}
	if (io->signal_voltage != SD_VOL_1_8_V || modes == 0U ||
	    ((io->timing == SDHC_TIMING_SDR50 || io->timing == SDHC_TIMING_SDR104) &&
	     io->bus_width != SDHC_BUS_WIDTH4BIT)) {
		return 0U;
	}
	switch (io->timing) {
	case SDHC_TIMING_LEGACY:
	case SDHC_TIMING_SDR12:
		return SD_CLOCK_25MHZ;
	case SDHC_TIMING_SDR25:
		return SD_CLOCK_50MHZ;
	case SDHC_TIMING_SDR50:
		return (modes & SDHC_COMMON_SD_UHS_SDR50) != 0U ? SD_CLOCK_100MHZ : 0U;
	case SDHC_TIMING_SDR104:
		return (modes & SDHC_COMMON_SD_UHS_SDR104) != 0U ? SD_CLOCK_208MHZ : 0U;
	default:
		return 0U;
	}
}

static int dw_voltage(const struct device *dev, enum sd_voltage voltage)
{
	const struct dw_mmc_config *cfg = dev->config;
	struct dw_mmc_data *host = dev->data;
	int ret = 0;

	if (cfg->set_voltage != NULL) {
		ret = cfg->set_voltage(dev, voltage);
	}
	if (ret == 0) {
		host->voltage = voltage;
	}
	return ret;
}

/* The SD stack has already held SDCLK low during the regulator ramp.
 * Restart at the identification rate without changing the divider.
 */
static int dw_switch_finish(const struct device *dev)
{
	struct dw_mmc_data *host = dev->data;
	const uint32_t done = DW_VOLT_EVENT | DW_DONE;
	const uint32_t errors = (DW_ERRORS & ~DW_HTO) | DW_RCRC;
	uint32_t status;
	int ret;

	dw_write(dev, DW_CLKENA, BIT(0));
	ret = dw_update(dev);
	if (ret != 0) {
		return ret;
	}
	WAIT_FOR((dw_read(dev, DW_RINTSTS) & done) == done ||
			 (dw_read(dev, DW_RINTSTS) & errors) != 0U,
		 1000U, k_busy_wait(1));
	status = dw_read(dev, DW_RINTSTS);
	dw_write(dev, DW_RINTSTS, status & (done | errors));
	LOG_DBG("CMD11 restart status 0x%x", status);
	if (!dw_present(dev)) {
		return -ENODEV;
	}
	if ((status & (errors & ~DW_TIMEOUTS)) != 0U) {
		return -EIO;
	}
	if ((status & (DW_DRTO | DW_RTO)) != 0U || (status & done) != done) {
		return -ETIMEDOUT;
	}
	host->actual_clock = host->switch_clock;
	host->switch_clock = 0U;
	return 0;
}

static int dw_reset_locked(const struct device *dev);

static int dw_set_io(const struct device *dev, struct sdhc_io *io)
{
	const struct dw_mmc_config *cfg = dev->config;
	struct dw_mmc_data *host = dev->data;
	uint32_t max_clock;
	int ret;

	if (io == NULL) {
		return -EINVAL;
	}
	max_clock = dw_max_clock(dev, io);
	if (max_clock == 0U || io->bus_mode != SDHC_BUSMODE_PUSHPULL ||
	    (io->bus_width != SDHC_BUS_WIDTH1BIT && io->bus_width != SDHC_BUS_WIDTH4BIT) ||
	    io->bus_width > cfg->common.bus_width || io->enhanced_strobe) {
		return -ENOTSUP;
	}
	if (io->power_mode != SDHC_POWER_ON && io->power_mode != SDHC_POWER_OFF) {
		return -EINVAL;
	}
	if (io->clock != 0U && io->power_mode == SDHC_POWER_ON &&
	    (io->clock < cfg->common.min_bus_freq || io->clock > cfg->common.max_bus_freq ||
	     io->clock > max_clock)) {
		return -ERANGE;
	}

	k_mutex_lock(&host->lock, K_FOREVER);
	if (host->fault) {
		ret = -EIO;
		goto out;
	}
	if (host->switch_clock != 0U) {
		if (io->power_mode == SDHC_POWER_OFF) {
			ret = dw_reset_locked(dev);
			goto out;
		}
		if (io->clock != 0U &&
		    (host->voltage != SD_VOL_1_8_V || io->signal_voltage != SD_VOL_1_8_V ||
		     io->clock != host->requested_clock)) {
			ret = -EINVAL;
			goto out;
		}
	} else if (host->actual_clock != 0U) {
		/* CMD11 intentionally holds DAT low. Only wait during normal I/O. */
		ret = dw_wait_idle(dev, sys_timepoint_calc(K_MSEC(DW_RECOVERY_MS)));
		if (ret != 0 && ret != -ENODEV) {
			goto out;
		}
	}
	if (host->actual_clock != 0U) {
		ret = dw_gate(dev);
		if (ret != 0) {
			host->fault = true;
			goto out;
		}
	}

	dw_write(dev, DW_CTYPE, io->bus_width == SDHC_BUS_WIDTH4BIT ? BIT(0) : 0U);
	dw_write(dev, DW_PWREN, io->power_mode == SDHC_POWER_ON ? BIT(0) : 0U);
	if (io->signal_voltage != host->voltage) {
		ret = dw_voltage(dev, io->signal_voltage);
		if (ret != 0) {
			/* A failed readback leaves the physical voltage unknown. */
			host->voltage = 0;
			goto out;
		}
	}
	host->timing = io->timing;
	host->needs_tuning = io->timing == SDHC_TIMING_SDR50 || io->timing == SDHC_TIMING_SDR104;
	ret = 0;
	if (host->switch_clock != 0U && io->clock != 0U) {
		ret = dw_switch_finish(dev);
		if (ret != 0) {
			host->fault = dw_gate(dev) != 0;
		}
	} else if (io->power_mode == SDHC_POWER_ON && io->clock != 0U) {
		ret = dw_set_clock(dev, io->clock);
		if (ret != 0 && dw_gate(dev) != 0) {
			host->fault = true;
		}
	}
out:
	k_mutex_unlock(&host->lock);
	return ret;
}

/* The raw status register latches edges while masked. Mask the line before
 * waking the caller, which will service the level sources before W1C.
 */
void dw_mmc_isr(const struct device *dev)
{
	struct dw_mmc_data *host = dev->data;
	k_spinlock_key_t key = k_spin_lock(&host->irq_lock);

	/* Unlike RINTSTS, RI/TI can be lost if IDINTEN is cleared on an
	 * unrelated command interrupt. Mask IDMAC only on its own event.
	 */
	bool dma = IS_ENABLED(CONFIG_SDHC_DW_MMC_IDMAC) &&
		   (dw_read(dev, DW_IDSTS) & dw_read(dev, DW_IDINTEN)) != 0U;

	if (dma || dw_read(dev, DW_MINTSTS) != 0U) {
		dw_write(dev, DW_INTMASK, 0);
		if (dma) {
			dw_write(dev, DW_IDINTEN, 0);
		}
		k_sem_give(&host->wake);
	}
	k_spin_unlock(&host->irq_lock, key);
}

static void dw_mask(const struct device *dev, uint32_t mask)
{
	struct dw_mmc_data *host = dev->data;
	k_spinlock_key_t key = k_spin_lock(&host->irq_lock);

	dw_write(dev, DW_INTMASK, mask);
	k_spin_unlock(&host->irq_lock, key);
}

static int dw_reset_engine(const struct device *dev)
{
	struct dw_mmc_data *host = dev->data;

	dw_mask(dev, 0);
	k_sem_reset(&host->wake);
	dw_write(dev, DW_IDINTEN, 0);
	dw_write(dev, DW_BMOD, 0);
	dw_write(dev, DW_CTRL, DW_RESET);
	if (!WAIT_FOR((dw_read(dev, DW_CTRL) & DW_RESET) == 0U, DW_RESET_US, k_busy_wait(1))) {
		return -ETIMEDOUT;
	}
	dw_write(dev, DW_RINTSTS, UINT32_MAX);
	dw_write(dev, DW_CTRL, DW_CTRL_IRQ);
	return 0;
}

static int dw_reset_locked(const struct device *dev)
{
	struct dw_mmc_data *host = dev->data;
	int ret;

	host->switch_clock = 0U;
	host->needs_tuning = false;
	host->timing = SDHC_TIMING_LEGACY;
	ret = dw_reset_engine(dev);
	if (ret == 0) {
		ret = dw_gate(dev);
	}
	if (ret == 0) {
		dw_write(dev, DW_PWREN, 0);
		dw_write(dev, DW_CTYPE, 0);
		dw_write(dev, DW_UHS, 0);
		dw_write(dev, DW_CARDTHRCTL, 0);
		dw_write(dev, DW_TMOUT, UINT32_MAX);
		/* Eight-word bursts divide both FIFO watermarks evenly. */
		dw_write(dev, DW_FIFOTH,
			 (IS_ENABLED(CONFIG_SDHC_DW_MMC_IDMAC) ? 2U << 28 : 0U) |
				 ((DW_FIFO_WORDS / 2U - 1U) << 16) | (DW_FIFO_WORDS / 2U));
		ret = dw_voltage(dev, SD_VOL_3_3_V);
	}
	host->fault = ret != 0;
	return ret;
}

static int dw_reset(const struct device *dev)
{
	struct dw_mmc_data *host = dev->data;
	int ret;

	k_mutex_lock(&host->lock, K_FOREVER);
	ret = dw_reset_locked(dev);
	k_mutex_unlock(&host->lock);
	return ret;
}

static int dw_prepare(struct dw_request *req, const struct sdhc_command *cmd,
		      const struct sdhc_data *data)
{
	uint32_t flags = DW_START | DW_HOLD | cmd->opcode;

	if (cmd->opcode > 63U || cmd->timeout_ms < SDHC_TIMEOUT_FOREVER) {
		return -EINVAL;
	}
	if (data == NULL &&
	    (cmd->opcode == SD_READ_SINGLE_BLOCK || cmd->opcode == SD_READ_MULTIPLE_BLOCK ||
	     cmd->opcode == SD_WRITE_SINGLE_BLOCK || cmd->opcode == SD_WRITE_MULTIPLE_BLOCK)) {
		return -EINVAL;
	}

	switch (cmd->response_type & SDHC_NATIVE_RESPONSE_MASK) {
	case SD_RSP_TYPE_NONE:
		break;
	case SD_RSP_TYPE_R3:
	case SD_RSP_TYPE_R4:
		flags |= DW_RESP;
		break;
	case SD_RSP_TYPE_R2:
		flags |= DW_LONG | DW_RESP | DW_CRC;
		break;
	case SD_RSP_TYPE_R1:
	case SD_RSP_TYPE_R1b:
	case SD_RSP_TYPE_R5:
	case SD_RSP_TYPE_R5b:
	case SD_RSP_TYPE_R6:
	case SD_RSP_TYPE_R7:
		flags |= DW_RESP | DW_CRC;
		break;
	default:
		return -EINVAL;
	}

	if (cmd->opcode == SD_GO_IDLE_STATE) {
		flags |= DW_INIT;
	} else if (cmd->opcode == SD_STOP_TRANSMISSION) {
		flags |= DW_STOP;
	} else if (cmd->opcode != SD_SEND_STATUS || data != NULL) {
		flags |= DW_WAIT;
	}

	if (cmd->opcode == SD_VOL_SWITCH) {
		if (data != NULL ||
		    (cmd->response_type & SDHC_NATIVE_RESPONSE_MASK) != SD_RSP_TYPE_R1) {
			return -EINVAL;
		}
		flags |= DW_SWITCH;
		req->needed = DW_VOLT_EVENT;
	} else {
		req->needed = DW_DONE;
	}
	req->mask = DW_CD | DW_ERRORS | ((flags & DW_CRC) != 0U ? DW_RCRC : 0U);
	if (data != NULL) {
#ifdef CONFIG_SDHC_SCATTER_GATHER_TRANSFER
		if (data->is_sg_data) {
			return -ENOTSUP;
		}
#endif
		if ((cmd->response_type & SDHC_NATIVE_RESPONSE_MASK) != SD_RSP_TYPE_R1) {
			return -EINVAL;
		}
		if (data->data == NULL || data->blocks == 0U || data->block_size == 0U ||
		    data->block_size > 512U || data->blocks > UINT32_MAX / data->block_size ||
		    data->timeout_ms < SDHC_TIMEOUT_FOREVER) {
			return -EINVAL;
		}

		switch (cmd->opcode) {
		case SD_WRITE_SINGLE_BLOCK:
		case SD_WRITE_MULTIPLE_BLOCK:
			flags |= DW_WRITE;
			break;
		case SD_SWITCH:
		case SD_APP_SEND_STATUS:
		case SD_APP_SEND_NUM_WRITTEN_BLK:
		case SD_APP_SEND_SCR:
		case SD_SEND_TUNING_BLOCK:
		case SD_READ_SINGLE_BLOCK:
		case SD_READ_MULTIPLE_BLOCK:
			break;
		default:
			return -ENOTSUP;
		}
		if (cmd->opcode == SD_READ_MULTIPLE_BLOCK ||
		    cmd->opcode == SD_WRITE_MULTIPLE_BLOCK) {
			flags |= DW_AUTO_STOP;
			req->needed |= DW_ACD;
		} else if (data->blocks != 1U) {
			return -EINVAL;
		}

		flags |= DW_DATA;
		req->needed |= DW_DTO;
		req->mask |= (flags & DW_WRITE) != 0U ? DW_TXDR : DW_RXDR;
		req->remaining = data->blocks * data->block_size;
		req->cursor = data->data;
	}
	req->command = flags;
	req->mask |= req->needed;
	return 0;
}

/* A single occupancy snapshot bounds the work even if the card stalls.
 * BYTCNT is exact, but the FIFO port always takes complete 32-bit words.
 */
static int dw_pio(const struct device *dev, struct dw_request *req)
{
	uint32_t count = FIELD_GET(DW_COUNT, dw_read(dev, DW_STATUS));
	bool write = (req->command & DW_WRITE) != 0U;
	uint32_t available;

	if (count > DW_FIFO_WORDS) {
		return -EIO;
	}
	available = write ? DW_FIFO_WORDS - count : count;
	while (available != 0U && req->remaining != 0U) {
		uint32_t word = 0;
		uint32_t len = MIN(req->remaining, sizeof(word));

		if (write) {
			memcpy(&word, req->cursor, len);
			dw_write(dev, DW_FIFO, sys_le32_to_cpu(word));
		} else {
			word = sys_cpu_to_le32(dw_read(dev, DW_FIFO));
			memcpy(req->cursor, &word, len);
		}
		req->cursor += len;
		req->remaining -= len;
		available--;
	}
	if (req->remaining == 0U) {
		req->mask &= ~(DW_TXDR | DW_RXDR);
	}
	return 0;
}

static k_timeout_t dw_timeout(int ms)
{
	return ms == SDHC_TIMEOUT_FOREVER ? K_FOREVER : K_MSEC(ms);
}

static int dw_service(const struct device *dev, struct dw_request *req, uint32_t pending)
{
	int ret;

	req->seen |= pending;
	if ((pending & DW_CD) != 0U && !dw_present(dev)) {
		return -ENODEV;
	}
	/* CMD11 returns R1 when the lines fall. CDONE comes on restart. */
	if ((req->command & DW_SWITCH) != 0U) {
		dw_write(dev, DW_RINTSTS, pending & DW_VOLT_EVENT);
		pending &= ~DW_VOLT_EVENT;
	}
	if ((pending & DW_TIMEOUTS) != 0U) {
		return -ETIMEDOUT;
	}
	if ((pending & (DW_ERRORS | DW_RCRC)) != 0U) {
		return -EIO;
	}
	if (req->dma_event != 0U) {
		uint32_t idsts = dw_read(dev, DW_IDSTS) & DW_ID_EVENTS;

		dw_write(dev, DW_IDSTS, idsts);
		dw_write(dev, DW_RINTSTS, pending);
		if ((idsts & DW_ID_ERRORS) != 0U) {
			LOG_DBG("IDMAC error 0x%x", idsts);
			return -EIO;
		}
		req->dma_done |= (idsts & req->dma_event) != 0U;
		return 0;
	}
	/* Once DTO has arrived there is no opportunity to supply more data. */
	if ((pending & DW_DTO) != 0U && (req->command & DW_WRITE) != 0U && req->remaining != 0U) {
		return -EIO;
	}
	/* A short read can finish below the RX watermark, with DTO alone. */
	if ((pending & (DW_RXDR | DW_TXDR)) != 0U ||
	    ((pending & DW_DTO) != 0U && (req->command & DW_WRITE) == 0U)) {
		uint32_t before = req->remaining;

		ret = dw_pio(dev, req);
		if (ret != 0) {
			return ret;
		}
		/* Two successive watermark requests without any available
		 * words indicate inconsistent FIFO state, even with no timeout.
		 */
		if (req->stalled && before == req->remaining) {
			return -EIO;
		}
		req->stalled = before == req->remaining && before != 0U;
	}
	dw_write(dev, DW_RINTSTS, pending);
	if ((pending & DW_DTO) != 0U && req->remaining != 0U) {
		return -EIO;
	}
	return 0;
}

static bool dw_complete(const struct dw_request *req)
{
	return (req->seen & req->needed) == req->needed && (req->dma_event == 0U || req->dma_done);
}

static int dw_issue(const struct device *dev, struct dw_request *req, struct sdhc_command *cmd,
		    struct sdhc_data *data, k_timepoint_t limit)
{
	struct dw_mmc_data *host = dev->data;
	uint32_t type = cmd->response_type & SDHC_NATIVE_RESPONSE_MASK;
	int ret;

	k_sem_reset(&host->wake);
	dw_write(dev, DW_RINTSTS, UINT32_MAX);
	if (data != NULL) {
		dw_write(dev, DW_BLKSIZ, data->block_size);
		dw_write(dev, DW_BYTCNT, req->remaining);
		if (req->dma_event != 0U) {
			dw_write(dev, DW_CARDTHRCTL, 0);
		} else if ((req->command & DW_WRITE) != 0U) {
			dw_write(dev, DW_CARDTHRCTL, 0);
			ret = dw_pio(dev, req);
			if (ret != 0) {
				return ret;
			}
		} else {
			dw_write(dev, DW_CARDTHRCTL, (data->block_size << 16) | BIT(0));
		}
	}

	dw_write(dev, DW_CMDARG, cmd->arg);
	dw_write(dev, DW_CMD, req->command);

	while (!dw_complete(req)) {
		bool got_cmd = (req->seen & DW_DONE) != 0U;
		uint32_t status;

		dw_mask(dev, req->mask);
		ret = k_sem_take(&host->wake, sys_timepoint_timeout(limit));
		dw_mask(dev, 0);
		status = dw_read(dev, DW_RINTSTS) & req->mask;
		if (ret != 0 && status == 0U &&
		    (req->dma_event == 0U || (dw_read(dev, DW_IDSTS) & DW_ID_EVENTS) == 0U)) {
			return -ETIMEDOUT;
		}
		ret = dw_service(dev, req, status);
		if (ret != 0) {
			return ret;
		}
		if (!got_cmd && (status & DW_DONE) != 0U && data != NULL) {
			/* A rejected data command need not produce DTO. */
			cmd->response[0] = dw_read(dev, DW_RESP_REG(0));
			if ((cmd->response[0] & SD_R1_ERR_FLAGS) != 0U) {
				return -EIO;
			}
			limit = sys_timepoint_calc(dw_timeout(data->timeout_ms));
		}
		if (sys_timepoint_expired(limit) && !dw_complete(req)) {
			return -ETIMEDOUT;
		}
	}

	if (data == NULL && (req->command & DW_RESP) != 0U) {
		cmd->response[0] = dw_read(dev, DW_RESP_REG(0));
		if ((req->command & DW_LONG) != 0U) {
			for (int i = 1; i < 4; i++) {
				cmd->response[i] = dw_read(dev, DW_RESP_REG(i));
			}
		}
	}
	if ((req->command & DW_AUTO_STOP) != 0U &&
	    (dw_read(dev, DW_RESP_REG(1)) & SD_R1_ERR_FLAGS) != 0U) {
		return -EIO;
	}
	if (type == SD_RSP_TYPE_R1b || type == SD_RSP_TYPE_R5b ||
	    (req->command & (DW_AUTO_STOP | DW_WRITE)) != 0U) {
		ret = dw_wait_idle(dev, limit);
		if (ret != 0) {
			return ret;
		}
	}
	return 0;
}

#ifdef CONFIG_SDHC_DW_MMC_IDMAC
static int dw_dma_reset(const struct device *dev)
{
	dw_write(dev, DW_BMOD, DW_BMOD_SWR);
	return WAIT_FOR((dw_read(dev, DW_BMOD) & DW_BMOD_SWR) == 0U, DW_RESET_US, k_busy_wait(1))
		       ? 0
		       : -ETIMEDOUT;
}

static int dw_dma_start(const struct device *dev, struct dw_request *req,
			const struct sdhc_command *cmd, const struct sdhc_data *data)
{
	bool write = (req->command & DW_WRITE) != 0U;
	uint32_t base;
	int ret;

	if (!write && cmd->opcode != SD_READ_SINGLE_BLOCK &&
	    cmd->opcode != SD_READ_MULTIPLE_BLOCK) {
		return 0;
	}
	if (!dw_mmc_dma_map(dev->data, data, write, &base)) {
		return 0;
	}
	ret = dw_dma_reset(dev);
	if (ret != 0) {
		struct dw_mmc_data *host = dev->data;

		/* No card command has been issued. Do not send a stop or retry. */
		host->fault = true;
		return ret;
	}
	req->mask &= ~(DW_RXDR | DW_TXDR);
	req->dma_event = write ? DW_ID_TI : DW_ID_RI;
	dw_write(dev, DW_IDSTS, DW_ID_EVENTS);
	dw_write(dev, DW_IDINTEN, req->dma_event | DW_ID_ERRORS | DW_ID_AIS | DW_ID_NIS);
	dw_write(dev, DW_DBADDR, base);
	dw_write(dev, DW_CTRL, DW_CTRL_IRQ | DW_CTRL_IDMAC | DW_CTRL_DMA);
	dw_write(dev, DW_BMOD, DW_BMOD_DE | DW_BMOD_FB);
	LOG_DBG("IDMAC CMD%u blocks %u", cmd->opcode, data->blocks);
	return 0;
}

static int dw_dma_stop(const struct device *dev, const struct dw_request *req,
		       const struct sdhc_data *data, int result)
{
	int ret;

	dw_write(dev, DW_IDINTEN, 0);
	dw_write(dev, DW_BMOD, 0);
	dw_write(dev, DW_CTRL, DW_CTRL_IRQ);
	if (result == 0 &&
	    !WAIT_FOR((dw_read(dev, DW_IDSTS) & DW_ID_FSM) == 0U, DW_RESET_US, k_busy_wait(1))) {
		result = -ETIMEDOUT;
	}
	if (result == 0 && (dw_read(dev, DW_IDSTS) & DW_ID_ERRORS) != 0U) {
		result = -EIO;
	}
	if (result != 0 && dw_dma_reset(dev) != 0) {
		struct dw_mmc_data *host = dev->data;

		/* Stop the controller before returning the buffer to the CPU. */
		if (dw_reset_engine(dev) != 0) {
			LOG_ERR("Controller reset timed out during DMA abort");
		}
		host->fault = true;
	}
	dw_write(dev, DW_IDSTS, DW_ID_EVENTS);
	ret = dw_mmc_dma_unmap(dev->data, data, (req->command & DW_WRITE) != 0U);
	return result == 0 ? ret : result;
}
#endif

static int dw_run(const struct device *dev, struct dw_request *req, struct sdhc_command *cmd,
		  struct sdhc_data *data, k_timepoint_t limit)
{
	int ret;

#ifdef CONFIG_SDHC_DW_MMC_IDMAC
	if (data != NULL) {
		ret = dw_dma_start(dev, req, cmd, data);
		if (ret != 0) {
			return ret;
		}
	}
#endif
	ret = dw_issue(dev, req, cmd, data, limit);
#ifdef CONFIG_SDHC_DW_MMC_IDMAC
	if (req->dma_event != 0U) {
		ret = dw_dma_stop(dev, req, data, ret);
	}
#endif
	if (ret != 0) {
		return ret;
	}
	if (data != NULL) {
		data->bytes_xfered = data->blocks * data->block_size;
	}
	return 0;
}

/* Clear the controller and FIFO before sending a manual stop. Otherwise a
 * starved FIFO can hold SDCLK low indefinitely (TRM table 3-1, HTO).
 */
static int dw_recover(const struct device *dev, const struct dw_request *req)
{
	struct sdhc_command stop = {
		.opcode = SD_STOP_TRANSMISSION,
		.response_type = SD_RSP_TYPE_R1b,
		.timeout_ms = DW_RECOVERY_MS,
	};
	struct dw_request stop_req = {0};
	bool active = (dw_read(dev, DW_STATUS) & DW_DATA_ACTIVE) != 0U;
	int ret;

	ret = dw_reset_engine(dev);
	if (ret != 0) {
		return ret;
	}
	ret = dw_update(dev);
	if (ret != 0) {
		return ret;
	}
	/* CMD19 always ends after one tuning block. A stop at the rejected
	 * sampling point could itself return a corrupt response.
	 */
	if ((req->command & GENMASK(5, 0)) == SD_SEND_TUNING_BLOCK) {
		return 0;
	}
	if ((req->command & DW_DATA) == 0U || (req->seen & (DW_RTO | DW_ACD | DW_HLE)) != 0U ||
	    !dw_present(dev) || (!active && (req->command & DW_AUTO_STOP) == 0U)) {
		return 0;
	}

	ret = dw_prepare(&stop_req, &stop, NULL);
	if (ret == 0) {
		ret = dw_run(dev, &stop_req, &stop, NULL,
			     sys_timepoint_calc(K_MSEC(DW_RECOVERY_MS)));
	}
	if (ret == 0 && (stop.response[0] & SD_R1_ERR_FLAGS) != 0U) {
		ret = -EIO;
	}
	return ret;
}

static int dw_request(const struct device *dev, struct sdhc_command *cmd, struct sdhc_data *data)
{
	struct dw_mmc_data *host = dev->data;
	struct dw_request req = {0};
	k_timepoint_t limit;
	unsigned int retries = 0;
	int ret;

	if (cmd == NULL) {
		return -EINVAL;
	}
	if (data != NULL) {
		data->bytes_xfered = 0;
	}
	ret = dw_prepare(&req, cmd, data);
	if (ret != 0) {
		return ret;
	}
	limit = sys_timepoint_calc(dw_timeout(cmd->timeout_ms));
	if (k_mutex_lock(&host->lock, sys_timepoint_timeout(limit)) != 0) {
		return -ETIMEDOUT;
	}

	if (host->switch_clock != 0U) {
		ret = -EBUSY;
		goto out;
	}
	if (cmd->opcode == SD_VOL_SWITCH) {
		if (dw_uhs_modes(dev) == 0U || host->voltage != SD_VOL_3_3_V) {
			ret = -ENOTSUP;
			goto out;
		}
		if (cmd->timeout_ms == SDHC_TIMEOUT_FOREVER || cmd->timeout_ms > 2) {
			limit = sys_timepoint_calc(K_MSEC(2));
		}
	}
	if (host->needs_tuning && data != NULL && data->block_size == 512U) {
		ret = -EIO;
		goto out;
	}

	/* Never replay writes or the second half of an application command. */
	if (cmd->opcode == SD_READ_SINGLE_BLOCK || cmd->opcode == SD_READ_MULTIPLE_BLOCK ||
	    (cmd->opcode == SD_SEND_STATUS && data == NULL)) {
		retries = cmd->retries;
	}
	for (;;) {
		struct dw_request attempt = req;

		if (host->fault || host->actual_clock == 0U) {
			ret = -EIO;
			break;
		}
		if (!dw_present(dev)) {
			ret = -ENODEV;
			break;
		}
		if (data != NULL) {
			ret = dw_wait_idle(dev, limit);
			if (ret != 0) {
				break;
			}
		}
		ret = dw_run(dev, &attempt, cmd, data, limit);
		if (cmd->opcode == SD_VOL_SWITCH && ret == 0) {
			host->switch_clock = host->actual_clock;
			LOG_DBG("CMD11 status 0x%x, R1 0x%x", attempt.seen, cmd->response[0]);
		}
		if (ret == 0) {
			break;
		}
		LOG_DBG("CMD%u failed (%d), interrupts 0x%x", cmd->opcode, ret, attempt.seen);
		if (host->fault || dw_recover(dev, &attempt) != 0) {
			host->fault = true;
			LOG_ERR("SDMMC recovery failed, host reset required");
			break;
		}
		if (retries == 0U || ret == -ENODEV) {
			break;
		}
		retries--;
		limit = sys_timepoint_calc(dw_timeout(cmd->timeout_ms));
	}
out:
	k_mutex_unlock(&host->lock);
	return ret;
}

int dw_mmc_tuning_block(const struct device *dev)
{
	/* SD physical layer, CMD19 tuning pattern for the four-bit bus. */
	static const uint8_t pattern[] = {
		0xff, 0x0f, 0xff, 0x00, 0xff, 0xcc, 0xc3, 0xcc, 0xc3, 0x3c, 0xcc, 0xff, 0xfe,
		0xff, 0xfe, 0xef, 0xff, 0xdf, 0xff, 0xdd, 0xff, 0xfb, 0xff, 0xfb, 0xbf, 0xff,
		0x7f, 0xff, 0x77, 0xf7, 0xbd, 0xef, 0xff, 0xf0, 0xff, 0xf0, 0x0f, 0xfc, 0xcc,
		0x3c, 0xcc, 0x33, 0xcc, 0xcf, 0xff, 0xef, 0xff, 0xee, 0xff, 0xfd, 0xff, 0xfd,
		0xdf, 0xff, 0xbf, 0xff, 0xbb, 0xff, 0xf7, 0xff, 0xf7, 0x7f, 0x7b, 0xde,
	};
	uint8_t buf[sizeof(pattern)];
	struct sdhc_command cmd = {
		.opcode = SD_SEND_TUNING_BLOCK,
		.response_type = SD_RSP_TYPE_R1,
		.timeout_ms = 20,
	};
	struct sdhc_data data = {
		.data = buf,
		.blocks = 1,
		.block_size = sizeof(buf),
		.timeout_ms = 20,
	};
	struct dw_mmc_data *host = dev->data;
	struct dw_request req = {0};
	k_timepoint_t limit = sys_timepoint_calc(K_MSEC(cmd.timeout_ms));
	int ret;

	if (!dw_present(dev)) {
		return -ENODEV;
	}
	ret = dw_wait_idle(dev, limit);
	if (ret != 0) {
		return ret;
	}
	ret = dw_prepare(&req, &cmd, &data);
	if (ret != 0) {
		return ret;
	}
	ret = dw_run(dev, &req, &cmd, &data, limit);
	if (ret != 0) {
		LOG_DBG("CMD19 failed (%d), interrupts 0x%x", ret, req.seen);
		if (dw_recover(dev, &req) != 0) {
			LOG_ERR("CMD19 recovery failed");
			host->fault = true;
			return -EIO;
		}
		if (!dw_present(dev)) {
			return -ENODEV;
		}
		/* Only sample-dependent errors disqualify a single tap. */
		if ((req.seen & (DW_SBE | DW_EBE | DW_DCRC | DW_DRTO | DW_RCRC | DW_RE | DW_RTO)) !=
			    0U &&
		    (req.seen & (DW_HLE | DW_FRUN | DW_HTO)) == 0U) {
			return -EILSEQ;
		}
		return ret;
	}
	return memcmp(pattern, buf, sizeof(pattern)) == 0 ? 0 : -EILSEQ;
}

static int dw_tune(const struct device *dev)
{
	const struct dw_mmc_config *cfg = dev->config;
	struct dw_mmc_data *host = dev->data;
	int ret;

	k_mutex_lock(&host->lock, K_FOREVER);
	if (host->fault || host->actual_clock == 0U || host->switch_clock != 0U) {
		ret = -EIO;
	} else if (cfg->tune == NULL || host->voltage != SD_VOL_1_8_V ||
		   (host->timing != SDHC_TIMING_SDR50 && host->timing != SDHC_TIMING_SDR104) ||
		   (dw_read(dev, DW_CTYPE) & BIT(0)) == 0U) {
		ret = -ENOTSUP;
	} else {
		ret = cfg->tune(dev);
		host->needs_tuning = ret != 0;
	}
	k_mutex_unlock(&host->lock);
	return ret;
}

static int dw_props(const struct device *dev, struct sdhc_host_props *props)
{
	const struct dw_mmc_config *cfg = dev->config;
	uint32_t modes = dw_uhs_modes(dev);
	uint32_t max_clock = SD_CLOCK_50MHZ;

	*props = (struct sdhc_host_props){0};
	sdhc_common_dt_props_init(props, &cfg->common);

	props->host_caps.vol_180_support = modes != 0U;
	props->host_caps.sdr50_support = (modes & SDHC_COMMON_SD_UHS_SDR50) != 0U;
	props->host_caps.sdr50_needs_tuning = props->host_caps.sdr50_support;
	props->host_caps.sdr104_support = (modes & SDHC_COMMON_SD_UHS_SDR104) != 0U;
	if (props->host_caps.sdr104_support) {
		max_clock = SD_CLOCK_208MHZ;
	} else if (props->host_caps.sdr50_support) {
		max_clock = SD_CLOCK_100MHZ;
	}
	props->f_max = MIN(props->f_max, max_clock);
	props->host_caps.high_spd_support = props->f_max > SD_CLOCK_25MHZ;
	props->host_caps.vol_330_support = true;
	props->hs200_support = false;
	props->hs400_support = false;
	props->hs400_enhanced_strobe_support = false;
	sdhc_common_dt_caps_restrict(&props->host_caps, &cfg->common);
	return 0;
}

int dw_mmc_init(const struct device *dev)
{
	struct dw_mmc_data *host = dev->data;

	DEVICE_MMIO_MAP(dev, K_MEM_CACHE_NONE | K_MEM_DIRECT_MAP);
	k_mutex_init(&host->lock);
	k_sem_init(&host->wake, 0, 1);
	return dw_reset(dev);
}

DEVICE_API(sdhc, dw_mmc_api) = {
	.reset = dw_reset,
	.request = dw_request,
	.execute_tuning = dw_tune,
	.set_io = dw_set_io,
	.get_card_present = dw_present,
	.card_busy = dw_busy,
	.get_host_props = dw_props,
};
