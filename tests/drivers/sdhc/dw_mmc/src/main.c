/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */
#include <zephyr/ztest.h>
#include <zephyr/sys/sys_io.h>
/* Exercise the optional paths against the register model without a DT host. */
#define CONFIG_SDHC_DW_MMC_IDMAC     1
#define CONFIG_SDHC_DW_MMC_IDMAC_IRQ 1
#include "dw_mmc.h"
#include "dw_mmc_tuning.h"

static uint32_t regs[0x204 / 4];
static void model_write(uint32_t val, uint32_t addr);

#undef DEVICE_MMIO_MAP
#undef DEVICE_MMIO_GET
#undef sys_read32
#undef sys_write32
#define DEVICE_MMIO_MAP(dev, flags) ((void)0)
#define DEVICE_MMIO_GET(dev)        0U
#define sys_read32(addr)            regs[(addr) / 4]
#define sys_write32                 model_write
#include "dw_mmc.c"

static struct dw_mmc_data host;
static bool fail_restart;
static bool gate_stuck;
static int voltage_calls;
static bool fail_voltage;
static bool complete_on_arm;
static bool fifo_reset;
static struct dw_mmc_idmac_desc desc;
static unsigned int switches;

static void model_write(uint32_t val, uint32_t addr)
{
	if (addr == MSHC_CTRL) {
		fifo_reset |= (val & CTRL_FIFO_RESET) != 0U;
		val &= ~(CTRL_CONTROLLER_RESET | CTRL_DMA_RESET | CTRL_FIFO_RESET);
	}
	if (addr == MSHC_BMOD) {
		val &= ~BMOD_SOFT_RESET;
	}
	if (addr == MSHC_INTMASK && val && complete_on_arm) {
		regs[MSHC_RINTSTS / 4] |= INT_DTO;
		desc.des0 = 0;
	}
	if (addr == MSHC_RINTSTS || addr == MSHC_IDSTS) {
		regs[addr / 4] &= ~val;
		return;
	}
	if (addr == MSHC_CMD && !gate_stuck) {
		if (val & CMD_VOLT_SWITCH) {
			switches++;
			if (!(val & CMD_UPDATE_CLOCK)) {
				regs[MSHC_RINTSTS / 4] |= INT_VOLT_SWITCH;
			} else if (regs[MSHC_CLKENA / 4] && !fail_restart) {
				regs[MSHC_RINTSTS / 4] |= INT_VOLT_SWITCH | INT_CD;
			}
		} else if (!(val & CMD_UPDATE_CLOCK)) {
			regs[MSHC_RINTSTS / 4] |= INT_CD;
		}
		val &= ~CMD_START;
	}
	regs[addr / 4] = val;
}

static int voltage(const struct device *dev, enum sd_voltage v)
{
	voltage_calls++;
	if (fail_voltage) {
		return -EIO;
	}
	return regs[MSHC_CLKENA / 4] == 0 ? 0 : -EBUSY;
}

static int tune(const struct device *dev)
{
	return 0;
}

static const struct dw_mmc_platform_ops ops = {.set_voltage = voltage, .tune = tune};
static struct dw_mmc_config cfg;
static const struct device dev = {.data = &host, .config = &cfg};

static void before(void *fixture)
{
	memset(regs, 0, sizeof(regs));
	memset(&host, 0, sizeof(host));
	k_mutex_init(&host.lock);
	k_sem_init(&host.data_ready, 0, 1);
	gate_stuck = false;
	voltage_calls = 0;
	fail_voltage = false;
	complete_on_arm = false;
	fifo_reset = false;
	host.voltage = SD_VOL_3_3_V;
	host.can_1v8 = true;
	host.card_clock_req = 400000;
	host.init_clocks_sent = true;
	regs[MSHC_CLKENA / 4] = CLKENA_ENABLE;
	cfg = (struct dw_mmc_config){.ops = &ops,
				     .max_freq = 200000000,
				     .bus_width = 4,
				     .sd_uhs_modes = SDHC_COMMON_SD_UHS_ALL};
	switches = 0;
	fail_restart = false;
}

ZTEST(dw_mmc, test_caps)
{
	struct sdhc_host_props props;

	zassert_ok(dw_mmc_get_host_props(&dev, &props));
	zassert_true(props.host_caps.sdr104_support);
	cfg.max_freq = 100000000;
	zassert_ok(dw_mmc_get_host_props(&dev, &props));
	zassert_true(props.host_caps.sdr50_support);
	zassert_false(props.host_caps.sdr104_support);
	host.can_1v8 = false;
	zassert_ok(dw_mmc_get_host_props(&dev, &props));
	zassert_false(props.host_caps.vol_180_support);
	zassert_equal(props.f_max, SD_CLOCK_50MHZ);
}

static int switch_voltage(void)
{
	struct sdhc_command cmd = {
		.opcode = SD_VOL_SWITCH, .timeout_ms = 10, .response_type = SD_RSP_TYPE_R1};
	struct sdhc_io io = {.power_mode = SDHC_POWER_ON,
			     .timing = SDHC_TIMING_LEGACY,
			     .bus_width = SDHC_BUS_WIDTH1BIT,
			     .signal_voltage = SD_VOL_3_3_V};

	zassert_ok(dw_mmc_request(&dev, &cmd, NULL));
	zassert_equal(host.switch_clock, 400000);
	zassert_ok(dw_mmc_set_io(&dev, &io));
	io.signal_voltage = SD_VOL_1_8_V;
	zassert_ok(dw_mmc_set_io(&dev, &io));
	io.clock = 400000;
	return dw_mmc_set_io(&dev, &io);
}

ZTEST(dw_mmc, test_gate_timeout_blocks_voltage)
{
	struct sdhc_io io = {.power_mode = SDHC_POWER_ON,
			     .bus_width = SDHC_BUS_WIDTH1BIT,
			     .signal_voltage = SD_VOL_1_8_V};

	gate_stuck = true;
	zassert_equal(dw_mmc_set_io(&dev, &io), -ETIMEDOUT);
	zassert_equal(host.card_clock_req, 400000);
	zassert_true(host.clock_fault);
	zassert_equal(dw_mmc_set_io(&dev, &io), -EBUSY);
	zassert_equal(voltage_calls, 0);
	gate_stuck = false;
	regs[MSHC_CMD / 4] = 0;
	io.power_mode = SDHC_POWER_OFF;
	io.signal_voltage = SD_VOL_3_3_V;
	zassert_ok(dw_mmc_set_io(&dev, &io));
	zassert_false(host.clock_fault);
}

ZTEST(dw_mmc, test_dma_fault_requires_idle)
{
	struct sdhc_io io = {.power_mode = SDHC_POWER_ON,
			     .bus_width = SDHC_BUS_WIDTH1BIT,
			     .signal_voltage = SD_VOL_1_8_V};

	host.dma_fault = true;
	regs[MSHC_STATUS / 4] = STATUS_DMA_REQ;
	zassert_equal(dw_mmc_set_io(&dev, &io), -EBUSY);
	zassert_equal(dw_mmc_execute_tuning(&dev), -EBUSY);
	io.power_mode = SDHC_POWER_OFF;
	io.signal_voltage = SD_VOL_3_3_V;
	zassert_equal(dw_mmc_set_io(&dev, &io), -ETIMEDOUT);
	zassert_true(host.dma_fault);
	zassert_equal(voltage_calls, 0);
	regs[MSHC_STATUS / 4] = 0;
	fail_voltage = true;
	zassert_equal(dw_mmc_set_io(&dev, &io), -EIO);
	zassert_true(host.dma_fault);
	fail_voltage = false;
	zassert_ok(dw_mmc_set_io(&dev, &io));
	zassert_false(host.dma_fault);
}

ZTEST(dw_mmc, test_cmd11_requires_gate)
{
	struct sdhc_command cmd = {.opcode = SD_VOL_SWITCH, .timeout_ms = 10};
	struct sdhc_io io = {.power_mode = SDHC_POWER_ON,
			     .bus_width = SDHC_BUS_WIDTH1BIT,
			     .signal_voltage = SD_VOL_1_8_V};

	zassert_ok(dw_mmc_request(&dev, &cmd, NULL));
	zassert_equal(dw_mmc_set_io(&dev, &io), -EINVAL);
	zassert_equal(voltage_calls, 0);
	zassert_equal(host.card_clock_req, 400000);
}

ZTEST(dw_mmc, test_cmd11)
{
	zassert_ok(switch_voltage());
	zassert_equal(switches, 3);
	zassert_equal(host.voltage, SD_VOL_1_8_V);
	zassert_equal(host.switch_clock, 0);
}

ZTEST(dw_mmc, test_restart_timeout)
{
	fail_restart = true;
	zassert_equal(switch_voltage(), -ETIMEDOUT);
	zassert_equal(host.card_clock_req, 0);
}

static uint32_t input_rate;
static uint32_t phase_rate;

static int set_clock(const struct device *device, uint32_t freq, uint32_t *input_hz)
{
	*input_hz = input_rate;
	return 0;
}

static int set_phase(const struct device *device, uint32_t freq)
{
	phase_rate = freq;
	return 0;
}

ZTEST(dw_mmc, test_divider_and_phase)
{
	static const struct dw_mmc_platform_ops clocks = {
		.set_clock = set_clock,
		.set_phase = set_phase,
	};

	cfg.ops = &clocks;
	input_rate = 12000000;
	zassert_ok(dw_card_clock_set(&dev, 410000));
	zassert_equal(regs[MSHC_CLKDIV / 4], 15);
	zassert_equal(host.actual_clock, 400000);
	zassert_equal(phase_rate, 400000);
	zassert_ok(dw_card_clock_set(&dev, input_rate));
	zassert_equal(regs[MSHC_CLKDIV / 4], 0);
	zassert_equal(phase_rate, input_rate);
	zassert_equal(dw_card_clock_set(&dev, 1000), -ERANGE);
	zassert_equal(regs[MSHC_CLKENA / 4], 0);
	input_rate = 0;
	zassert_equal(dw_card_clock_set(&dev, 400000), -EIO);
	zassert_equal(host.card_clock_req, 0);
}

ZTEST(dw_mmc, test_tuning_window)
{
	uint32_t center;

	zassert_equal(dw_mmc_tuning_center(0, &center), -EIO);
	zassert_equal(dw_mmc_tuning_center(BIT(24) | 3U, &center), -EIO);
	zassert_ok(dw_mmc_tuning_center(GENMASK(24, 22) | 7U, &center));
	zassert_equal(center, 1);
	zassert_ok(dw_mmc_tuning_center(GENMASK(24, 0), &center));
	zassert_equal(center, 12);
	zassert_equal(dw_mmc_tuning_center(3, &center), -EIO);
	zassert_ok(dw_mmc_tuning_center(0x1f07, &center));
	zassert_equal(center, 10);
}

ZTEST(dw_mmc, test_high_speed_only)
{
	struct sdhc_io io = {
		.timing = SDHC_TIMING_SDR104,
		.bus_width = SDHC_BUS_WIDTH4BIT,
		.signal_voltage = SD_VOL_1_8_V,
		.power_mode = SDHC_POWER_ON,
		.clock = 200000000,
	};

	host.can_1v8 = false;
	zassert_equal(dw_mmc_set_io(&dev, &io), -ENOTSUP);
	zassert_equal(dw_mmc_execute_tuning(&dev), -ENOTSUP);
	zassert_equal(host.voltage, SD_VOL_3_3_V);
}

ZTEST(dw_mmc, test_repeated_io_preserves_tuning)
{
	struct sdhc_io io = {
		.timing = SDHC_TIMING_SDR104,
		.bus_width = SDHC_BUS_WIDTH4BIT,
		.signal_voltage = SD_VOL_1_8_V,
		.power_mode = SDHC_POWER_ON,
		.clock = 200000000,
	};

	host.voltage = SD_VOL_1_8_V;
	host.card_clock_req = io.clock;
	zassert_ok(dw_mmc_set_io(&dev, &io));
	zassert_true(host.needs_tuning);
	zassert_ok(dw_mmc_execute_tuning(&dev));
	zassert_ok(dw_mmc_set_io(&dev, &io));
	zassert_false(host.needs_tuning);
}

ZTEST(dw_mmc, test_dma_fault_blocks_io)
{
	struct sdhc_command cmd = {.opcode = SD_SEND_STATUS, .timeout_ms = 10};

	host.dma_fault = true;
	zassert_equal(dw_mmc_request(&dev, &cmd, NULL), -EBUSY);
	zassert_equal(regs[MSHC_CMD / 4], 0);
}

ZTEST(dw_mmc, test_unsupported_voltage_while_gated)
{
	struct sdhc_io io = {.power_mode = SDHC_POWER_ON, .clock = 0};

	io.signal_voltage = SD_VOL_1_2_V;
	zassert_equal(dw_mmc_set_io(&dev, &io), -ENOTSUP);
	io.signal_voltage = SD_VOL_3_0_V;
	zassert_equal(dw_mmc_set_io(&dev, &io), -ENOTSUP);
	host.can_1v8 = false;
	io.signal_voltage = SD_VOL_1_8_V;
	zassert_equal(dw_mmc_set_io(&dev, &io), -ENOTSUP);
	zassert_equal(host.voltage, SD_VOL_3_3_V);
	zassert_equal(host.card_clock_req, 400000);
}

ZTEST(dw_mmc, test_invalid_restart_preserves_io)
{
	struct sdhc_command cmd = {
		.opcode = SD_VOL_SWITCH, .timeout_ms = 10, .response_type = SD_RSP_TYPE_R1};
	struct sdhc_io io = {.power_mode = SDHC_POWER_ON,
			     .clock = 300000,
			     .signal_voltage = SD_VOL_1_8_V,
			     .timing = SDHC_TIMING_LEGACY,
			     .bus_width = SDHC_BUS_WIDTH4BIT};

	zassert_ok(dw_mmc_request(&dev, &cmd, NULL));
	zassert_equal(dw_mmc_set_io(&dev, &io), -EINVAL);
	zassert_equal(host.voltage, SD_VOL_3_3_V);
	zassert_equal(host.card_clock_req, 400000);
	zassert_equal(regs[MSHC_CTYPE / 4], 0);
	zassert_equal(regs[MSHC_CLKENA / 4], CLKENA_ENABLE);
}

ZTEST(dw_mmc, test_reset_requires_voltage_recovery)
{
	host.dma_fault = true;
	fail_voltage = true;
	zassert_equal(dw_mmc_reset(&dev), -EIO);
	zassert_true(host.dma_fault);
	fail_voltage = false;
	zassert_ok(dw_mmc_reset(&dev));
	zassert_false(host.dma_fault);
	zassert_equal(host.voltage, SD_VOL_3_3_V);
}

ZTEST(dw_mmc, test_dma_request_stuck)
{
	regs[MSHC_STATUS / 4] = STATUS_DMA_REQ;
	zassert_equal(dw_idmac_stop(&dev, true), -EIO);
	zassert_false(fifo_reset);
	regs[MSHC_STATUS / 4] = 0;
	zassert_ok(dw_idmac_stop(&dev, true));
	zassert_true(fifo_reset);
}

ZTEST(dw_mmc, test_payload_selection)
{
	zassert_true(dw_payload_command(SDIO_RW_EXTENDED));
	zassert_true(dw_payload_command(SD_READ_MULTIPLE_BLOCK));
	zassert_false(dw_payload_command(SD_SEND_TUNING_BLOCK));
	zassert_false(dw_payload_command(SD_SWITCH));
}

static void irq_config(void)
{
}

ZTEST(dw_mmc, test_completion_during_arm)
{
	struct sdhc_data data = {.blocks = 1, .block_size = 64, .timeout_ms = 10};

	cfg.irq_config = irq_config;
	cfg.desc = &desc;
	desc.des0 = DES0_OWN;
	complete_on_arm = true;
	zassert_ok(dw_idmac_wait(&dev, &data, true));
	zassert_equal(regs[MSHC_INTMASK / 4], 0);
	zassert_true(regs[MSHC_RINTSTS / 4] & INT_DTO);
}

ZTEST(dw_mmc, test_isr_leaves_status_latched)
{
	regs[MSHC_INTMASK / 4] = DW_DATA_EVENTS;
	regs[MSHC_MINTSTS / 4] = INT_CD;
	dw_mmc_isr(&dev);
	zassert_equal(k_sem_count_get(&host.data_ready), 0);
	regs[MSHC_MINTSTS / 4] = INT_DCRC;
	regs[MSHC_RINTSTS / 4] = INT_DCRC;
	dw_mmc_isr(&dev);
	zassert_equal(k_sem_count_get(&host.data_ready), 1);
	zassert_equal(regs[MSHC_INTMASK / 4], 0);
	zassert_equal(regs[MSHC_RINTSTS / 4], INT_DCRC);
}

static void complete_without_irq(struct k_timer *timer)
{
	regs[MSHC_RINTSTS / 4] = INT_DTO;
	desc.des0 = 0;
}

ZTEST(dw_mmc, test_missed_irq)
{
	struct sdhc_data data = {.blocks = 1, .block_size = 64, .timeout_ms = 50};
	struct k_timer timer;

	cfg.irq_config = irq_config;
	cfg.desc = &desc;
	desc.des0 = DES0_OWN;
	k_timer_init(&timer, complete_without_irq, NULL);
	k_timer_start(&timer, K_MSEC(2), K_NO_WAIT);
	zassert_ok(dw_idmac_wait(&dev, &data, true));
	k_timer_stop(&timer);
	zassert_equal(regs[MSHC_INTMASK / 4], 0);
}

ZTEST(dw_mmc, test_idmac_error)
{
	struct sdhc_data data = {.blocks = 1, .block_size = 64, .timeout_ms = 10};

	cfg.irq_config = irq_config;
	cfg.desc = &desc;
	regs[MSHC_IDSTS / 4] = IDSTS_DU;
	zassert_equal(dw_idmac_wait(&dev, &data, true), -EIO);
	zassert_equal(regs[MSHC_INTMASK / 4], 0);
}

ZTEST_SUITE(dw_mmc, NULL, NULL, before, NULL, NULL);
