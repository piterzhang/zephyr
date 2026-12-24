/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/drivers/gpio/gpio_emul.h>
#include <zephyr/drivers/mfd/rk806.h>
#include <zephyr/drivers/regulator.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/input/input.h>
#include <zephyr/ztest.h>

static const struct device *const pmic = DEVICE_DT_GET(DT_NODELABEL(pmic));
static const struct device *const buck = DEVICE_DT_GET(DT_NODELABEL(buck));
static const struct device *const sd_io = DEVICE_DT_GET(DT_NODELABEL(sd_io));

/* A test controller lets us inject errors in spi_release() as well as transfers. */
static const struct spi_config *owner;
static uint8_t regs[256] = {[0x5a] = 0x80, [0x5b] = 0x62, [0x52] = 0xe0, [0x78] = 0xff};
static uint8_t aux_regs[256] = {[0x5a] = 0x80, [0x5b] = 0x62};
static uint8_t addr;
static unsigned int releases;
static unsigned int writes;
static int tx_error;
static int command_error;
static int rx_error;
static int release_error;
static int non_owner_error = -EINVAL;
static unsigned int probe_releases;
static const struct device *const gpio = DEVICE_DT_GET(DT_NODELABEL(gpio0));
static uint8_t fail_write;
static bool write_applied;
static uint8_t edges_after_ack;
static K_SEM_DEFINE(irq_reads, 0, 2);

#define INT_STS0        0x77
#define INT_MSK0        0x78
#define GPIO_INT_CONFIG 0x7b

static int transfer(const struct device *dev, const struct spi_config *config,
		    const struct spi_buf_set *tx, const struct spi_buf_set *rx)
{
	const uint8_t *cmd;
	uint8_t *bank = config->peripheral == 0 ? regs : aux_regs;

	if (rx != NULL) {
		bool bad_id = config->peripheral == DT_REG_ADDR(DT_NODELABEL(bad_id));

		if (tx != NULL || config != owner || rx->count != 1 || rx->buffers->len != 1) {
			return -EINVAL;
		}
		*(uint8_t *)rx->buffers->buf = bad_id ? 0xff : bank[addr];
		return rx_error;
	}

	if (tx_error != 0) {
		return tx_error;
	}
	if (owner != NULL || tx == NULL || tx->count != 1 || tx->buffers->len < 3) {
		return -EINVAL;
	}
	cmd = tx->buffers->buf;
	if (cmd[2] != 0) {
		return -EINVAL;
	}
	if (cmd[0] == 0 && tx->buffers->len == 3 && (config->operation & SPI_LOCK_ON) != 0 &&
	    (config->operation & SPI_HOLD_ON_CS) != 0) {
		owner = config;
		addr = cmd[1];
		if (addr == INT_STS0 && bank == regs) {
			k_sem_give(&irq_reads);
		}
		return command_error;
	}
	if (config->peripheral < 2 && cmd[0] == 0x80 && tx->buffers->len == 4 &&
	    (config->operation & (SPI_LOCK_ON | SPI_HOLD_ON_CS)) == 0) {
		bool fail = fail_write != 0 && cmd[1] == fail_write;

		if (fail) {
			fail_write = 0;
			if (!write_applied) {
				return -EIO;
			}
		}
		if (cmd[1] == INT_STS0) {
			bank[cmd[1]] &= ~cmd[3];
			if (fail) {
				/* A new edge latches after the write, before the retry. */
				bank[cmd[1]] |= edges_after_ack;
				edges_after_ack = 0;
			}
		} else {
			bank[cmd[1]] = cmd[3];
		}
		writes++;
		return fail ? -EIO : 0;
	}
	return -EINVAL;
}

static int release(const struct device *dev, const struct spi_config *config)
{
	releases++;
	if (config != owner) {
		return non_owner_error;
	}
	/* Fail the first release after reading CHIP_VER, retaining the bus. */
	if (config->peripheral == DT_REG_ADDR(DT_NODELABEL(probe_fault)) && addr == 0x5b) {
		probe_releases++;
		if (probe_releases == 1) {
			return -EIO;
		}
	}
	if (release_error == 0) {
		owner = NULL;
	}
	return release_error;
}

static DEVICE_API(spi, test_api) = {
	.transceive = transfer,
	.release = release,
};

SPI_DEVICE_DT_DEFINE(DT_NODELABEL(spi0), NULL, NULL, NULL, NULL, POST_KERNEL,
		     CONFIG_SPI_INIT_PRIORITY, &test_api);

static void *setup(void)
{
	static bool first_setup = true;

	zassert_true(device_is_ready(pmic));
	zassert_false(device_is_ready(DEVICE_DT_GET(DT_NODELABEL(bad_id))));
	zassert_true(device_is_ready(buck));
	zassert_true(device_is_ready(sd_io));
	zassert_true(device_is_ready(DEVICE_DT_GET(DT_NODELABEL(power_key))));
	zassert_ok(gpio_emul_input_set(gpio, 7, 1));
	/* Drain any work queued while the emulated active-low line was low. */
	k_msleep(60);
	if (first_setup) {
		zassert_equal(writes, 1);
		first_setup = false;
	}
	zassert_equal(regs[INT_MSK0], 0xfc);
	return NULL;
}

ZTEST(rk806, test_probe_release_failure)
{
	uint8_t value;

	zassert_false(device_is_ready(DEVICE_DT_GET(DT_NODELABEL(probe_fault))));
	zassert_equal(probe_releases, 2);
	zassert_is_null(owner);
	zassert_ok(mfd_rk806_read(pmic, 0x5a, &value));
	zassert_equal(value, 0x80);
}

ZTEST(rk806, test_non_owner_release)
{
	const int errors[] = {-EINVAL, -EPERM};

	for (size_t i = 0; i < ARRAY_SIZE(errors); i++) {
		uint8_t value = 0x55;
		unsigned int count = releases;

		non_owner_error = errors[i];
		tx_error = -EBUSY;
		zassert_equal(mfd_rk806_read(pmic, 0x5a, &value), -EBUSY);
		tx_error = 0;
		zassert_equal(value, 0x55);
		zassert_ok(mfd_rk806_read(pmic, 0x5a, &value));
		zassert_equal(value, 0x80);
		zassert_equal(releases, count + 2);

		/* The controller drops ownership before the recovery attempt. */
		release_error = -EIO;
		zassert_equal(mfd_rk806_read(pmic, 0x5b, &value), -EIO);
		zassert_equal(value, 0x80);
		zassert_not_null(owner);
		owner = NULL;
		release_error = 0;
		zassert_ok(mfd_rk806_write(pmic, 0x52, 0xe0));
		zassert_equal(releases, count + 4);
	}
	non_owner_error = -EINVAL;
}

K_MSGQ_DEFINE(events, sizeof(struct input_event), 8, 4);
#if defined(CONFIG_INPUT_MODE_THREAD) && CONFIG_INPUT_QUEUE_MAX_MSGS == 1
K_SEM_DEFINE(callback_entered, 0, 1);
K_SEM_DEFINE(callback_resume, 0, 1);
static bool block_callback;
#endif

static void key_event(struct input_event *evt, void *user_data)
{
#if defined(CONFIG_INPUT_MODE_THREAD) && CONFIG_INPUT_QUEUE_MAX_MSGS == 1
	if (block_callback) {
		block_callback = false;
		k_sem_give(&callback_entered);
		k_sem_take(&callback_resume, K_SECONDS(1));
	}
#endif
	k_msgq_put(&events, evt, K_NO_WAIT);
}

static void check_key_event(int32_t value)
{
	struct input_event evt;

	zassert_ok(k_msgq_get(&events, &evt, K_MSEC(500)));
	zassert_equal(evt.type, INPUT_EV_KEY);
	zassert_equal(evt.code, INPUT_KEY_POWER);
	zassert_equal(evt.value, value);
	if (IS_ENABLED(CONFIG_INPUT_SYNC)) {
		zassert_ok(k_msgq_get(&events, &evt, K_MSEC(500)));
		zassert_equal(evt.type, INPUT_EV_SYN);
		zassert_equal(evt.code, INPUT_SYN_REPORT);
	}
}

INPUT_CALLBACK_DEFINE(DEVICE_DT_GET(DT_NODELABEL(power_key)), key_event, NULL);

static void trigger_key(uint8_t status)
{
	zassert_ok(gpio_emul_input_set(gpio, 7, 1));
	regs[INT_STS0] = status;
	zassert_ok(gpio_emul_input_set(gpio, 7, 0));
}

static void finish_key(void)
{
	zassert_ok(gpio_emul_input_set(gpio, 7, 1));
	k_msleep(60);
	zassert_equal(k_msgq_num_used_get(&events), 0);
}

ZTEST(rk806, test_key_edges)
{
	trigger_key(RK806_PWRON_FALL);
	check_key_event(1);
	trigger_key(RK806_PWRON_RISE);
	check_key_event(0);
	finish_key();
}

ZTEST(rk806, test_key_read_retry)
{
	k_sem_reset(&irq_reads);
	rx_error = -EIO;
	trigger_key(0x83);
	zassert_ok(k_sem_take(&irq_reads, K_MSEC(500)));
	zassert_ok(k_sem_take(&irq_reads, K_MSEC(500)));
	zassert_equal(regs[INT_STS0], 0x83);
	rx_error = 0;
	check_key_event(1);
	check_key_event(0);
	zassert_equal(regs[INT_STS0], 0x80);
	finish_key();
}

static void check_ack_retry(bool applied)
{
	fail_write = INT_STS0;
	write_applied = applied;
	trigger_key(0x83);
	check_key_event(1);
	check_key_event(0);
	finish_key();
	zassert_equal(regs[INT_STS0], 0x80);
}

ZTEST(rk806, test_key_ack_rejected)
{
	check_ack_retry(false);
}

ZTEST(rk806, test_key_ack_applied)
{
	check_ack_retry(true);
}

static void check_new_edge_after_ack(uint8_t edge)
{
	fail_write = INT_STS0;
	write_applied = true;
	edges_after_ack = edge;
	trigger_key(RK806_PWRON_FALL | RK806_PWRON_RISE);
	check_key_event(edge == RK806_PWRON_FALL);
	check_key_event(edge == RK806_PWRON_RISE);
	check_key_event(edge == RK806_PWRON_FALL);
	finish_key();
}

ZTEST(rk806, test_key_press_after_ack_error)
{
	check_new_edge_after_ack(RK806_PWRON_FALL);
	trigger_key(RK806_PWRON_RISE);
	check_key_event(0);
	finish_key();
}

ZTEST(rk806, test_key_release_after_ack_error)
{
	trigger_key(RK806_PWRON_FALL);
	check_key_event(1);
	finish_key();
	check_new_edge_after_ack(RK806_PWRON_RISE);
}

ZTEST(rk806, test_key_held_irq)
{
	/* An unrelated pending source holds INT low through both transitions. */
	k_sem_reset(&irq_reads);
	trigger_key(BIT(2));
	zassert_ok(k_sem_take(&irq_reads, K_MSEC(500)));
	regs[INT_STS0] |= RK806_PWRON_FALL;
	check_key_event(1);
	regs[INT_STS0] |= RK806_PWRON_RISE;
	check_key_event(0);
	zassert_equal(regs[INT_STS0], BIT(2));
	finish_key();
}

static K_SEM_DEFINE(aux_seen, 0, 1);

static int aux_handler(const struct device *child, uint8_t status)
{
	if (status == RK806_PWRON_FALL) {
		k_sem_give(&aux_seen);
	}
	return 0;
}

ZTEST(rk806, test_irq_init_recovery)
{
	const struct device *aux = DEVICE_DT_GET(DT_NODELABEL(pmic_b));
	static bool registered;

	/* The handler stays registered across suite iterations. */
	if (!registered) {
		aux_regs[INT_MSK0] = 0xf7;
		aux_regs[GPIO_INT_CONFIG] = 0x01;
		fail_write = INT_MSK0;
		write_applied = true;
		zassert_equal(mfd_rk806_register_pwrkey(aux, aux, aux_handler), -EIO);
		zassert_equal(aux_regs[INT_MSK0], 0xf7);
		zassert_equal(aux_regs[GPIO_INT_CONFIG], 0x01);
		zassert_ok(mfd_rk806_register_pwrkey(aux, aux, aux_handler));
		registered = true;
	} else {
		zassert_equal(mfd_rk806_register_pwrkey(aux, aux, aux_handler), -EBUSY);
	}
	zassert_equal(aux_regs[INT_MSK0], 0xf4);
	zassert_equal(aux_regs[GPIO_INT_CONFIG], 0x03);
	zassert_equal(regs[INT_MSK0], 0xfc);
	aux_regs[INT_STS0] = RK806_PWRON_FALL;
	zassert_ok(gpio_emul_input_set(gpio, 6, 1));
	zassert_ok(k_sem_take(&aux_seen, K_MSEC(100)));
	zassert_ok(gpio_emul_input_set(gpio, 6, 0));
	k_msleep(60);
	zassert_equal(k_msgq_num_used_get(&events), 0);
}

#if defined(CONFIG_INPUT_MODE_THREAD) && CONFIG_INPUT_QUEUE_MAX_MSGS == 1
ZTEST(rk806, test_key_backpressure)
{
	/* Stop the consumer with one in-flight event and one queue slot. */
	block_callback = true;
	trigger_key(RK806_PWRON_FALL | RK806_PWRON_RISE);
	zassert_ok(k_sem_take(&callback_entered, K_MSEC(100)));
	k_msleep(40);
	k_sem_give(&callback_resume);
	check_key_event(1);
	check_key_event(0);
	finish_key();
}
#endif

ZTEST(rk806, test_failed_command)
{
	uint8_t value = 0x55;
	unsigned int count = releases;

	/* The controller acquired the lock before the command failed. */
	command_error = -ETIMEDOUT;
	zassert_equal(mfd_rk806_read(pmic, 0x5a, &value), -ETIMEDOUT);
	zassert_equal(releases, count + 1);
	zassert_is_null(owner);

	release_error = -EIO;
	zassert_equal(mfd_rk806_read(pmic, 0x5a, &value), -ETIMEDOUT);
	zassert_equal(value, 0x55);
	zassert_not_null(owner);
	command_error = 0;
	zassert_equal(mfd_rk806_write(pmic, 0x52, 0xe0), -EIO);
	release_error = 0;
	zassert_ok(mfd_rk806_write(pmic, 0x52, 0xe0));
	zassert_is_null(owner);
}

ZTEST(rk806, test_failed_read)
{
	uint8_t value = 0x55;
	unsigned int count = releases;

	rx_error = -ETIMEDOUT;
	zassert_equal(mfd_rk806_read(pmic, 0x5a, &value), -ETIMEDOUT);
	zassert_equal(releases, count + 1);
	zassert_equal(value, 0x55);

	release_error = -EIO;
	zassert_equal(mfd_rk806_read(pmic, 0x5a, &value), -ETIMEDOUT);
	rx_error = 0;
	zassert_equal(mfd_rk806_write(pmic, 0x52, 0xe0), -EIO);
	/* The controller dropped ownership before the next retry. */
	owner = NULL;
	release_error = 0;
	zassert_ok(mfd_rk806_read(pmic, 0x5a, &value));
	zassert_equal(value, 0x80);

	release_error = -EIO;
	zassert_equal(mfd_rk806_read(pmic, 0x5b, &value), -EIO);
	zassert_equal(value, 0x80);
	release_error = 0;
	zassert_ok(mfd_rk806_write(pmic, 0x52, 0xe0));
}

ZTEST(rk806, test_buck_ranges)
{
	int32_t uv;

	zassert_equal(regulator_count_voltages(buck), 256);
	zassert_ok(regulator_set_voltage(buck, 1000000, 1600000));
	zassert_equal(regs[0x1a], 80);
	zassert_ok(regulator_set_voltage(buck, 1499000, 1500000));
	zassert_equal(regs[0x1a], 160);
	zassert_ok(regulator_set_voltage(buck, 3400000, 3400000));
	zassert_equal(regs[0x1a], 236);
	zassert_ok(regulator_list_voltage(buck, 255, &uv));
	zassert_equal(uv, 3400000);
	zassert_equal(regulator_list_voltage(buck, 65536, &uv), -EINVAL);
}

ZTEST(rk806, test_independent_outputs)
{
	const struct device *aux = DEVICE_DT_GET(DT_NODELABEL(aux_io));
	int32_t uv;

	/* Both PMICs use the same PLDO5 register address on different chip selects. */
	zassert_true(device_is_ready(aux));
	zassert_ok(regulator_set_voltage(sd_io, 1800000, 1800000));
	zassert_ok(regulator_set_voltage(aux, 3300000, 3300000));
	zassert_equal(regs[0x52], 0x68);
	zassert_equal(aux_regs[0x52], 0xe0);
	zassert_ok(regulator_get_voltage(sd_io, &uv));
	zassert_equal(uv, 1800000);
	zassert_ok(regulator_get_voltage(aux, &uv));
	zassert_equal(uv, 3300000);
}

ZTEST(rk806, test_pldo5)
{
	int32_t uv;

	zassert_ok(regulator_enable(sd_io));
	zassert_equal(regs[5], 0x22);
	zassert_ok(regulator_set_voltage(sd_io, 1800000, 1800000));
	zassert_equal(regs[0x52], 0x68);
	zassert_ok(regulator_get_voltage(sd_io, &uv));
	zassert_equal(uv, 1800000);
	zassert_equal(regulator_set_voltage(sd_io, 1800001, 1800002), -EINVAL);
	zassert_equal(regulator_set_voltage(sd_io, 3400000, 3400000), -EINVAL);
	tx_error = -EIO;
	zassert_equal(regulator_set_voltage(sd_io, 3300000, 3300000), -EIO);
	tx_error = 0;
	zassert_equal(regs[0x52], 0x68);
	zassert_ok(regulator_set_voltage(sd_io, 3300000, 3300000));
	zassert_equal(regs[0x52], 0xe0);
	zassert_ok(regulator_disable(sd_io));
	zassert_equal(regs[5], 0x20);
}

ZTEST_SUITE(rk806, NULL, setup, NULL, NULL, NULL);
