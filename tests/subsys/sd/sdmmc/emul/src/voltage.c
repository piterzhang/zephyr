/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/device.h>
#include <zephyr/drivers/sdhc.h>
#include <zephyr/sd/sdmmc.h>
#include <zephyr/ztest.h>

/* Delegate ordinary card traffic to the emulator. Model VQMMC separately
 * from the card, which can retain 1.8 V signaling across a host reset.
 */
static const struct device *const backend = DEVICE_DT_GET(DT_ALIAS(sdhc0));
static struct sd_card card;
static struct {
	struct sdhc_io io;
	uint8_t modes;
	bool accept;
	bool busy;
	bool reject_speed;
	bool fail_cmd11;
	bool sdr50;
	bool power_cycle;
	bool fixed_sampling;
	bool fail_gate;
	bool fail_resume;
	bool fail_timing;
	bool fail_width;
	bool type_c;
	bool one_bit;
	bool old_card;
	bool no_uhs;
	bool bad_r1;
	bool bad_switch;
	bool bad_dat;
	bool sdio;
	bool ungated;
	int mmc_probes;
	int voltage_failures;
	int s18r;
	int cmd11;
	int changes;
	int tuning;
	int starts;
} slot;

static int host_props(const struct device *dev, struct sdhc_host_props *props)
{
	int ret = sdhc_get_host_props(backend, props);

	if (ret != 0) {
		return ret;
	}
	props->vmmc_always_on = !slot.power_cycle;
	props->host_caps.sdr50_needs_tuning = !slot.fixed_sampling;
	props->bus_4_bit_support = !slot.one_bit;
	props->host_caps.sdr50_support = slot.sdr50;
	props->host_caps.vol_180_support = true;
	props->host_caps.drv_type_c_support = slot.type_c;
	props->host_caps.sdr104_support = !slot.no_uhs;
	props->host_caps.high_spd_support = true;
	props->power_delay = 1;
	props->f_max = 200000000;
	return 0;
}

static int request(const struct device *dev, struct sdhc_command *cmd, struct sdhc_data *data)
{
	int ret;

	if (cmd->opcode == SDIO_SEND_OP_COND && slot.sdio && slot.starts == 1) {
		/* Simulate an SDIO card only until the first I/O reset. */
		cmd->response[0] = BIT(SDIO_OCR_IO_NUMBER_SHIFT) | SD_OCR_VDD32_33FLAG |
				   SD_OCR_PWR_BUSY_FLAG | SD_OCR_SWITCH_18_ACCEPT_FLAG;
		return 0;
	}
	if (cmd->opcode == MMC_SEND_OP_COND) {
		slot.mmc_probes++;
	}
	if (cmd->opcode == SD_VOL_SWITCH) {
		slot.cmd11++;
		if (slot.fail_cmd11) {
			return -EIO;
		}
		slot.busy = true;
		cmd->response[0] = 0;
		return 0;
	}

	/* A rejected CMD55 must not put the emulator in application command mode. */
	if (cmd->opcode == SD_APP_CMD && slot.bad_r1) {
		cmd->response[0] = SD_R1_APP_CMD | SD_R1_ILLEGAL_CMD;
		return 0;
	}

	ret = sdhc_request(backend, cmd, data);
	if (ret != 0) {
		return ret;
	}

	if (cmd->opcode == SD_APP_SEND_OP_COND && (cmd->arg & SD_OCR_SWITCH_18_REQ_FLAG) != 0U) {
		slot.s18r++;
		if (slot.accept) {
			cmd->response[0] |= SD_OCR_SWITCH_18_ACCEPT_FLAG;
		}
	} else if (cmd->opcode == SD_APP_SEND_SCR) {
		uint8_t *scr = data->data;

		if (slot.old_card) {
			scr[0] = 0;
		} else {
			scr[2] |= BIT(7); /* SD_SPEC3 */
		}
	} else if (cmd->opcode == SD_SWITCH && data != NULL) {
		uint8_t *status = data->data;

		if (slot.bad_switch) {
			cmd->response[0] |= SD_R1_ILLEGAL_CMD;
		}
		status[13] = slot.modes;
		if (slot.type_c) {
			status[9] |= SD_DRIVER_TYPE_C;
			status[15] = (status[15] & 0xf0) | ((cmd->arg >> 8) & 0xf);
		}
		if ((cmd->arg & BIT(31)) != 0U) {
			status[16] = slot.reject_speed ? 0xf : (cmd->arg & 0xf);
		}
	}
	return 0;
}

static int set_io(const struct device *dev, struct sdhc_io *io)
{
	if (io->power_mode == SDHC_POWER_OFF) {
		slot.starts++;
		slot.busy = false;
	}
	if (slot.fail_gate && io->power_mode == SDHC_POWER_ON && io->clock == 0U &&
	    slot.io.clock != 0U) {
		return -EIO;
	}
	if (slot.fail_resume && io->signal_voltage == SD_VOL_1_8_V && io->clock != 0U) {
		return -EIO;
	}
	if (slot.fail_width && io->bus_width == SDHC_BUS_WIDTH4BIT) {
		return -EIO;
	}
	if (slot.fail_timing && io->timing == SDHC_TIMING_SDR104) {
		return -EIO;
	}
	if (io->signal_voltage == SD_VOL_1_8_V && slot.io.signal_voltage != SD_VOL_1_8_V) {
		slot.ungated |= slot.io.clock != 0U || io->clock != 0U;
		slot.changes++;
		if (slot.changes <= slot.voltage_failures) {
			return -EIO;
		}
		slot.busy = false;
	}
	slot.io = *io;
	return sdhc_set_io(backend, io);
}

static int card_busy(const struct device *dev)
{
	return slot.bad_dat && slot.busy ? -EIO : slot.busy;
}

static int tune(const struct device *dev)
{
	slot.tuning++;
	return 0;
}

static int present(const struct device *dev)
{
	return sdhc_card_present(backend);
}

static DEVICE_API(sdhc, host_api) = {
	.request = request,
	.get_host_props = host_props,
	.get_card_present = present,
	.set_io = set_io,
	.card_busy = card_busy,
	.execute_tuning = tune,
};

DEVICE_DEFINE(test_host, "test_host", NULL, NULL, NULL, NULL, POST_KERNEL,
	      CONFIG_SDHC_INIT_PRIORITY, &host_api);

static const struct device *const host = DEVICE_GET(test_host);

static void before(void *fixture)
{
	memset(&slot, 0, sizeof(slot));
	slot.modes = UHS_SDR12_BUS_SPEED | UHS_SDR25_BUS_SPEED | UHS_SDR50_BUS_SPEED |
		     UHS_SDR104_BUS_SPEED | UHS_DDR50_BUS_SPEED;
}

ZTEST(sd_voltage, test_legacy_signaling)
{
	slot.modes = DEFAULT_BUS_SPEED | HIGH_SPEED_BUS_SPEED;
	zassert_ok(sd_init(host, &card));
	zassert_equal(slot.s18r, IS_ENABLED(CONFIG_SD_UHS_PROTOCOL));
	zassert_equal(slot.changes, 0);
	zassert_equal(slot.cmd11, 0);
	zassert_equal(slot.io.timing, SDHC_TIMING_HS);
}

ZTEST(sd_voltage, test_retained_without_host_support)
{
	slot.no_uhs = true;
	zassert_equal(sd_init(host, &card), -EIO);
	zassert_equal(slot.changes, 0);
	zassert_equal(slot.s18r, 0);
	zassert_equal(slot.cmd11, 0);
	zassert_equal(slot.tuning, 0);
}

ZTEST(sd_voltage, test_one_bit)
{
	slot.one_bit = true;
	zassert_equal(sd_init(host, &card), -EIO);
	zassert_equal(slot.s18r, 0);
	zassert_equal(slot.changes, 0);
	slot.modes = DEFAULT_BUS_SPEED | HIGH_SPEED_BUS_SPEED;
	zassert_ok(sd_init(host, &card));
	zassert_equal(card.bus_io.bus_width, SDHC_BUS_WIDTH1BIT);
}

ZTEST(sd_voltage, test_width_failure)
{
	slot.fail_width = true;
	slot.modes = DEFAULT_BUS_SPEED | HIGH_SPEED_BUS_SPEED;
	zassert_equal(sd_init(host, &card), -EIO);
	zassert_equal(card.bus_io.bus_width, SDHC_BUS_WIDTH1BIT);
	zassert_equal(card.status, CARD_ERROR);
	slot.fail_width = false;
	zassert_ok(sd_init(host, &card));
	zassert_equal(card.bus_io.bus_width, SDHC_BUS_WIDTH4BIT);
}

ZTEST(sd_voltage, test_native_r1_error)
{
	slot.bad_r1 = true;
	zassert_true(sd_init(host, &card) < 0);
}

#ifdef CONFIG_SD_UHS_PROTOCOL
ZTEST(sd_voltage, test_switch_response_error)
{
	slot.bad_switch = true;
	zassert_equal(sd_init(host, &card), -EIO);
	zassert_equal(slot.changes, 0);
	zassert_equal(slot.tuning, 0);
	zassert_equal(slot.mmc_probes, 0);
}

#ifdef CONFIG_SDIO_STACK
ZTEST(sd_voltage, test_sdio_restart)
{
	slot.sdio = true;
	slot.fail_cmd11 = true;
	slot.modes = DEFAULT_BUS_SPEED | HIGH_SPEED_BUS_SPEED;
	zassert_ok(sd_init(host, &card));
	zassert_equal(slot.cmd11, 1);
	zassert_equal(slot.starts, 2);
	zassert_equal(slot.s18r, 0);
	zassert_equal(slot.io.timing, SDHC_TIMING_HS);
}
#endif

ZTEST(sd_voltage, test_cmd11)
{
	slot.accept = true;
	zassert_ok(sd_init(host, &card));
	zassert_equal(slot.cmd11, 1);
	zassert_equal(slot.changes, 1);
	zassert_equal(slot.tuning, 1);
	zassert_false(slot.ungated);
	zassert_equal(slot.io.signal_voltage, SD_VOL_1_8_V);
	zassert_equal(slot.io.timing, SDHC_TIMING_SDR104);
	zassert_equal(card.card_voltage, SD_VOL_1_8_V);
}

ZTEST(sd_voltage, test_retained_voltage)
{
	uint8_t buf[512] __aligned(CONFIG_SDHC_BUFFER_ALIGNMENT);

	zassert_ok(sd_init(host, &card));
	zassert_equal(slot.cmd11, 0);
	zassert_equal(slot.changes, 1);
	zassert_equal(slot.tuning, 1);
	zassert_false(slot.ungated);
	zassert_equal(slot.io.signal_voltage, SD_VOL_1_8_V);
	zassert_equal(slot.io.timing, SDHC_TIMING_SDR104);
	zassert_equal(card.ocr & SD_OCR_SWITCH_18_ACCEPT_FLAG, 0);
	zassert_equal(card.card_voltage, SD_VOL_1_8_V);
	zassert_equal(card.bus_io.signal_voltage, SD_VOL_1_8_V);
	zassert_equal(card.bus_io.clock, 200000000);
	zassert_ok(sdmmc_read_blocks(&card, buf, 0, 1));

	/* A different card may not support CMD6 at all. */
	slot.old_card = true;
	zassert_ok(sd_init(host, &card));
	zassert_equal(slot.changes, 1);
	zassert_equal(card.card_voltage, SD_VOL_3_3_V);
	zassert_equal(card.switch_caps.bus_speed, 0);
}

ZTEST(sd_voltage, test_cmd11_restart)
{
	slot.accept = true;
	slot.fail_cmd11 = true;
	slot.modes = DEFAULT_BUS_SPEED | HIGH_SPEED_BUS_SPEED;
	zassert_ok(sd_init(host, &card));
	zassert_equal(slot.starts, 2);
	zassert_equal(slot.s18r, 1);
	zassert_equal(slot.cmd11, 1);
	zassert_equal(slot.io.timing, SDHC_TIMING_HS);
}

ZTEST(sd_voltage, test_cmd11_dat_error)
{
	slot.accept = true;
	slot.bad_dat = true;
	slot.modes = DEFAULT_BUS_SPEED | HIGH_SPEED_BUS_SPEED;
	zassert_ok(sd_init(host, &card));
	zassert_equal(slot.starts, 2);
	zassert_equal(slot.changes, 0);
	zassert_equal(slot.io.timing, SDHC_TIMING_HS);
}

ZTEST(sd_voltage, test_cmd11_unsafe_fallback)
{
	slot.accept = true;
	slot.fail_cmd11 = true;
	zassert_equal(sd_init(host, &card), -EIO);
	zassert_equal(slot.starts, 2);
	zassert_equal(slot.cmd11, 1);
	zassert_equal(slot.changes, 0);
	zassert_equal(slot.tuning, 0);
}

ZTEST(sd_voltage, test_power_cycled_slot_ignores_uhs_functions)
{
	slot.power_cycle = true;
	zassert_ok(sd_init(host, &card));
	zassert_equal(slot.cmd11, 0);
	zassert_equal(slot.changes, 0);
	zassert_equal(slot.tuning, 0);
	zassert_equal(card.card_voltage, SD_VOL_3_3_V);
}

ZTEST(sd_voltage, test_sdr50_fixed_sampling)
{
	slot.sdr50 = true;
	slot.fixed_sampling = true;
	slot.modes = UHS_SDR12_BUS_SPEED | UHS_SDR25_BUS_SPEED | UHS_SDR50_BUS_SPEED;
	zassert_ok(sd_init(host, &card));
	zassert_equal(slot.io.timing, SDHC_TIMING_SDR50);
	zassert_equal(slot.tuning, 0);
}

ZTEST(sd_voltage, test_retained_sdr50_retry)
{
	slot.sdr50 = true;
	slot.modes = UHS_SDR12_BUS_SPEED | UHS_SDR25_BUS_SPEED | UHS_SDR50_BUS_SPEED;
	slot.voltage_failures = 1;
	zassert_ok(sd_init(host, &card));
	zassert_equal(slot.starts, 2);
	zassert_equal(slot.changes, 2);
	zassert_equal(slot.cmd11, 0);
	zassert_equal(slot.io.timing, SDHC_TIMING_SDR50);
	zassert_equal(slot.tuning, 1);
	zassert_equal(slot.io.clock, 100000000);
}

ZTEST(sd_voltage, test_recovery_failure)
{
	slot.voltage_failures = 2;
	zassert_equal(sd_init(host, &card), -EIO);
	zassert_equal(slot.starts, 2);
	zassert_equal(slot.changes, 2);
	zassert_equal(slot.cmd11, 0);
	zassert_equal(slot.tuning, 0);
	zassert_equal(card.status, CARD_ERROR);
}

ZTEST(sd_voltage, test_gate_failure)
{
	slot.fail_gate = true;
	zassert_equal(sd_init(host, &card), -EIO);
	zassert_equal(slot.starts, 2);
	zassert_equal(slot.changes, 0);
	zassert_equal(card.bus_io.clock, slot.io.clock);
	zassert_not_equal(card.bus_io.clock, 0);
}

ZTEST(sd_voltage, test_resume_failure)
{
	slot.fail_resume = true;
	zassert_equal(sd_init(host, &card), -EIO);
	zassert_equal(slot.starts, 2);
	zassert_equal(slot.changes, 2);
	zassert_equal(card.bus_io.clock, 0);
	zassert_equal(card.bus_io.signal_voltage, SD_VOL_1_8_V);
	zassert_equal(card.status, CARD_ERROR);
}

ZTEST(sd_voltage, test_timing_failure)
{
	slot.type_c = true;
	slot.fail_timing = true;
	zassert_equal(sd_init(host, &card), -EIO);
	zassert_equal(card.card_speed, SD_TIMING_DEFAULT);
	zassert_equal(card.bus_io.driver_type, SD_DRIVER_TYPE_B);
	zassert_equal(slot.tuning, 0);
	zassert_equal(card.bus_io.timing, slot.io.timing);
	zassert_equal(card.bus_io.clock, slot.io.clock);
}

ZTEST(sd_voltage, test_driver_type_reset)
{
	slot.type_c = true;
	zassert_ok(sd_init(host, &card));
	zassert_equal(card.bus_io.driver_type, SD_DRIVER_TYPE_C);
	slot.type_c = false;
	zassert_ok(sd_init(host, &card));
	zassert_equal(card.bus_io.driver_type, SD_DRIVER_TYPE_B);
}

ZTEST(sd_voltage, test_rejected_speed)
{
	slot.accept = true;
	slot.reject_speed = true;
	zassert_equal(sd_init(host, &card), -EIO);
	zassert_equal(card.card_speed, SD_TIMING_DEFAULT);
	zassert_equal(slot.mmc_probes, 0);
	zassert_equal(slot.tuning, 0);
}

ZTEST(sd_voltage, test_sdr12_only)
{
	slot.accept = true;
	slot.modes = UHS_SDR12_BUS_SPEED;
	zassert_ok(sd_init(host, &card));
	zassert_equal(slot.io.timing, SDHC_TIMING_SDR12);
}

ZTEST(sd_voltage, test_no_uhs_modes)
{
	slot.no_uhs = true;
	slot.modes = DEFAULT_BUS_SPEED | HIGH_SPEED_BUS_SPEED;
	zassert_ok(sd_init(host, &card));
	zassert_equal(slot.s18r, 0);
	zassert_equal(slot.changes, 0);
}
#endif

ZTEST_SUITE(sd_voltage, NULL, NULL, before, NULL, NULL);
