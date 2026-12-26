/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/mfd/rk806.h>
#include <zephyr/drivers/regulator.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/ztest.h>

static const struct device *const pmic = DEVICE_DT_GET(DT_NODELABEL(pmic));
static const struct device *const buck = DEVICE_DT_GET(DT_NODELABEL(buck));
static const struct device *const sd_io = DEVICE_DT_GET(DT_NODELABEL(sd_io));

/* A test controller lets us inject errors in spi_release() as well as transfers. */
static const struct spi_config *owner;
static uint8_t regs[256] = {[0x5a] = 0x80, [0x5b] = 0x62, [0x52] = 0xe0};
static uint8_t aux_regs[256] = {[0x5a] = 0x80, [0x5b] = 0x62};
static uint8_t addr;
static unsigned int releases;
static unsigned int primary_writes;
static uint8_t fail_reg;
static bool apply_write;
static bool fail_readback;
static int tx_error;
static int command_error;
static int rx_error;
static int release_error;

static int transfer(const struct device *dev, const struct spi_config *config,
		    const struct spi_buf_set *tx, const struct spi_buf_set *rx)
{
	const uint8_t *cmd;
	uint8_t *bank = config->peripheral == 0 ? regs : aux_regs;

	if (rx != NULL) {
		if (tx != NULL || config != owner || rx->count != 1 || rx->buffers->len != 1) {
			return -EINVAL;
		}
		*(uint8_t *)rx->buffers->buf = config->peripheral < 2 ? bank[addr] : 0xff;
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
		return command_error;
	}
	if (config->peripheral < 2 && cmd[0] == 0x80 && tx->buffers->len == 4 &&
	    (config->operation & (SPI_LOCK_ON | SPI_HOLD_ON_CS)) == 0) {
		if (fail_reg != 0 && cmd[1] == fail_reg) {
			fail_reg = 0;
			if (apply_write) {
				bank[cmd[1]] = cmd[3];
			}
			if (fail_readback) {
				rx_error = -ETIMEDOUT;
			}
			return -EIO;
		}
		bank[cmd[1]] = cmd[3];
		if (bank == regs) {
			primary_writes++;
		}
		return 0;
	}
	return -EINVAL;
}

static int release(const struct device *dev, const struct spi_config *config)
{
	releases++;
	if (config != owner) {
		return -EINVAL;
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
	zassert_true(device_is_ready(pmic));
	zassert_false(device_is_ready(DEVICE_DT_GET(DT_NODELABEL(bad_id))));
	zassert_true(device_is_ready(buck));
	zassert_true(device_is_ready(sd_io));
	zassert_equal(primary_writes, 0);
	return NULL;
}

ZTEST(rk806, test_failed_command)
{
	uint8_t value = 0x55;
	unsigned int count = releases;

	/* No lock acquired. The release returns -EINVAL. */
	tx_error = -EBUSY;
	zassert_equal(mfd_rk806_read(pmic, 0x5a, &value), -EBUSY);
	tx_error = 0;
	zassert_equal(releases, count + 1);
	zassert_equal(value, 0x55);

	/* The controller acquired the lock before the command failed. */
	command_error = -ETIMEDOUT;
	zassert_equal(mfd_rk806_read(pmic, 0x5a, &value), -ETIMEDOUT);
	zassert_equal(releases, count + 2);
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

#define MUX12     0x62
#define MUX3      0x63
#define GPIO_CTRL 0x71
#define PWRCTRL2  BIT(1)
#define PWRCTRL3  BIT(2)

static const struct device *const port = DEVICE_DT_GET(DT_NODELABEL(rk806_gpio));

static void gpio_before(void *fixture)
{
	zassert_true(device_is_ready(port));
	fail_reg = 0;
	apply_write = false;
	fail_readback = false;
	rx_error = 0;
	regs[MUX12] = 0x82;
	regs[MUX3] = 0xa0;
	regs[GPIO_CTRL] = 0x11;
	zassert_ok(gpio_pin_configure(port, 1, GPIO_DISCONNECTED));
	zassert_ok(gpio_pin_configure(port, 2, GPIO_DISCONNECTED));
}

ZTEST(rk806_gpio, test_hog)
{
	const struct device *aux = DEVICE_DT_GET(DT_NODELABEL(aux_gpio));

	zassert_true(device_is_ready(aux));
	zassert_equal(aux_regs[MUX12], 0x95);
	zassert_equal(aux_regs[MUX3], 4);
	zassert_equal(aux_regs[GPIO_CTRL], 0x11);
	zassert_equal(gpio_pin_get_raw(aux, 0), 1);
}

ZTEST(rk806_gpio, test_reserved_and_busy)
{
	const struct gpio_driver_config *cfg = port->config;

	zassert_equal(cfg->port_pin_mask, PWRCTRL2 | PWRCTRL3);
	zassert_equal(gpio_port_clear_bits_raw(port, BIT(0)), -EACCES);
	for (uint8_t func = 1; func <= 4; func++) {
		regs[MUX3] = 0xa0 | func;
		zassert_equal(gpio_pin_configure(port, 2, GPIO_OUTPUT), -EBUSY);
		zassert_equal(gpio_pin_configure(port, 2, GPIO_DISCONNECTED), -EBUSY);
		zassert_equal(regs[MUX3], 0xa0 | func);
		zassert_equal(regs[GPIO_CTRL], 0x11);
	}
}

ZTEST(rk806_gpio, test_unsupported_flags)
{
	zassert_equal(gpio_pin_configure(port, 1, GPIO_INPUT | GPIO_PULL_UP), -ENOTSUP);
	zassert_equal(gpio_pin_configure(port, 1, GPIO_INPUT | GPIO_PULL_DOWN), -ENOTSUP);
	zassert_equal(gpio_pin_configure(port, 1, GPIO_OUTPUT | GPIO_OPEN_DRAIN), -ENOTSUP);
	zassert_equal(gpio_pin_configure(port, 1, GPIO_INPUT | GPIO_OUTPUT), -ENOTSUP);
	zassert_equal(regs[MUX12], 0x82);
	zassert_equal(regs[GPIO_CTRL], 0x11);
}

ZTEST(rk806_gpio, test_direction)
{
	gpio_port_pins_t in, out;
	gpio_port_value_t val;

	zassert_ok(gpio_pin_configure(port, 1, GPIO_OUTPUT_HIGH));
	zassert_equal(regs[MUX12], 0xd2);
	zassert_equal(regs[GPIO_CTRL], 0x33);
	zassert_ok(gpio_pin_configure(port, 2, GPIO_INPUT));
	zassert_equal(regs[MUX3], 0xa5);
	zassert_ok(gpio_port_get_direction(port, PWRCTRL2 | PWRCTRL3, &in, &out));
	zassert_equal(in, PWRCTRL3);
	zassert_equal(out, PWRCTRL2);
	zassert_equal(gpio_port_clear_bits_raw(port, PWRCTRL2 | PWRCTRL3), -EACCES);
	zassert_ok(gpio_port_get_raw(port, &val));
	zassert_equal(val, PWRCTRL2);
	regs[GPIO_CTRL] |= BIT(6);
	zassert_equal(gpio_pin_get_raw(port, 2), 1);
}

ZTEST(rk806_gpio, test_port_operations)
{
	zassert_ok(gpio_pin_configure(port, 1, GPIO_OUTPUT_LOW));
	zassert_ok(gpio_pin_configure(port, 2, GPIO_OUTPUT_LOW));
	zassert_ok(gpio_port_set_bits_raw(port, PWRCTRL2 | PWRCTRL3));
	zassert_equal(regs[GPIO_CTRL], 0x77);
	zassert_ok(gpio_port_clear_bits_raw(port, PWRCTRL2));
	zassert_equal(regs[GPIO_CTRL], 0x57);
	zassert_ok(gpio_port_set_masked_raw(port, PWRCTRL2 | PWRCTRL3, PWRCTRL2));
	zassert_equal(regs[GPIO_CTRL], 0x37);
	zassert_ok(gpio_port_toggle_bits(port, PWRCTRL2));
	zassert_equal(regs[GPIO_CTRL], 0x17);
}

ZTEST(rk806_gpio, test_preload_failure)
{
	apply_write = true;
	fail_reg = GPIO_CTRL;
	zassert_equal(gpio_pin_configure(port, 1, GPIO_OUTPUT_HIGH), -EIO);
	zassert_equal(regs[GPIO_CTRL], 0x11);
	zassert_equal(regs[MUX12], 0x82);
	zassert_equal(gpio_port_toggle_bits(port, PWRCTRL2), -EACCES);
}

ZTEST(rk806_gpio, test_mux_failure)
{
	fail_reg = MUX12;
	zassert_equal(gpio_pin_configure(port, 1, GPIO_OUTPUT_HIGH), -EIO);
	zassert_equal(regs[GPIO_CTRL], 0x11);
	zassert_equal(regs[MUX12], 0x82);
	zassert_ok(gpio_pin_configure(port, 1, GPIO_OUTPUT));
	zassert_equal(regs[GPIO_CTRL], 0x13);
}

ZTEST(rk806_gpio, test_mux_write_applied)
{
	/* A late SPI error must not roll back an already muxed output. */
	apply_write = true;
	fail_reg = MUX12;
	zassert_equal(gpio_pin_configure(port, 1, GPIO_OUTPUT_HIGH), -EIO);
	zassert_equal(regs[MUX12], 0xd2);
	zassert_equal(regs[GPIO_CTRL], 0x33);
	zassert_equal(gpio_port_toggle_bits(port, PWRCTRL2), -EACCES);
	zassert_ok(gpio_pin_configure(port, 1, GPIO_OUTPUT));
	zassert_ok(gpio_port_toggle_bits(port, PWRCTRL2));
	zassert_equal(regs[GPIO_CTRL], 0x13);
}

ZTEST(rk806_gpio, test_direction_after_error)
{
	zassert_ok(gpio_pin_configure(port, 1, GPIO_OUTPUT_HIGH));
	apply_write = true;
	fail_reg = GPIO_CTRL;
	zassert_equal(gpio_pin_configure(port, 1, GPIO_INPUT), -EIO);
	zassert_equal(gpio_pin_is_input(port, 1), 1);
	zassert_equal(gpio_pin_is_output(port, 1), 0);
	zassert_equal(gpio_port_clear_bits_raw(port, PWRCTRL2), -EACCES);
	zassert_ok(gpio_pin_configure(port, 1, GPIO_OUTPUT_LOW));
	zassert_ok(gpio_port_toggle_bits(port, PWRCTRL2));
}

ZTEST(rk806_gpio, test_disconnect)
{
	zassert_ok(gpio_pin_configure(port, 1, GPIO_OUTPUT_HIGH));
	fail_reg = MUX12;
	zassert_equal(gpio_pin_configure(port, 1, GPIO_DISCONNECTED), -EIO);
	zassert_equal(gpio_pin_is_output(port, 1), 1);
	apply_write = true;
	fail_reg = MUX12;
	zassert_equal(gpio_pin_configure(port, 1, GPIO_DISCONNECTED), -EIO);
	zassert_equal(regs[MUX12], 0x82);
	zassert_equal(gpio_port_toggle_bits(port, PWRCTRL2), -EACCES);
	zassert_ok(gpio_pin_configure(port, 2, GPIO_INPUT));
	zassert_ok(gpio_pin_configure(port, 2, GPIO_DISCONNECTED));
	zassert_equal(regs[MUX3], 0xa0);
}

ZTEST(rk806_gpio, test_failed_readback)
{
	zassert_ok(gpio_pin_configure(port, 1, GPIO_OUTPUT_HIGH));
	fail_reg = MUX12;
	fail_readback = true;
	zassert_equal(gpio_pin_configure(port, 1, GPIO_DISCONNECTED), -EIO);
	rx_error = 0;
	zassert_equal(gpio_port_toggle_bits(port, PWRCTRL2), -EACCES);
	zassert_ok(gpio_pin_configure(port, 1, GPIO_OUTPUT_LOW));
	zassert_ok(gpio_port_toggle_bits(port, PWRCTRL2));
}

static K_THREAD_STACK_DEFINE(worker_stack, 2048);
static struct k_thread worker;
static int worker_result;

static int toggle_pin(gpio_port_pins_t mask)
{
	for (int i = 0; i < 101; i++) {
		int ret = gpio_port_toggle_bits(port, mask);

		if (ret != 0) {
			return ret;
		}
		k_yield();
	}
	return 0;
}

static void toggle_worker(void *a, void *b, void *c)
{
	worker_result = toggle_pin(PWRCTRL3);
}

ZTEST(rk806_gpio, test_concurrent_toggle)
{
	int ret;

	zassert_ok(gpio_pin_configure(port, 1, GPIO_OUTPUT_LOW));
	zassert_ok(gpio_pin_configure(port, 2, GPIO_OUTPUT_LOW));
	k_thread_create(&worker, worker_stack, K_THREAD_STACK_SIZEOF(worker_stack), toggle_worker,
			NULL, NULL, NULL, k_thread_priority_get(k_current_get()), 0, K_NO_WAIT);
	ret = toggle_pin(PWRCTRL2);
	zassert_ok(k_thread_join(&worker, K_SECONDS(2)));
	zassert_ok(ret);
	zassert_ok(worker_result);
	zassert_equal(regs[GPIO_CTRL], 0x77);
}

static int set_pin(uint8_t pin, enum rk806_pin_function function, bool high)
{
	const struct rk806_pin_config state = {.function = function, .active_high = high};

	return mfd_rk806_pin_configure(pmic, pin, &state);
}

ZTEST(rk806_gpio, test_pin_functions)
{
	struct rk806_pin_config state;

	for (uint8_t pin = 0; pin < 3; pin++) {
		uint8_t reg = pin == 2 ? MUX3 : MUX12;
		uint8_t shift = pin == 1 ? 4 : 0;
		uint8_t other = regs[reg] & ~(0xfU << shift);

		for (uint8_t func = 0; func <= RK806_PIN_GPIO; func++) {
			for (uint8_t pol = 0; pol < 2; pol++) {
				if (pin == 0 && func == RK806_PIN_GPIO) {
					zassert_equal(set_pin(pin, func, pol), -EACCES);
					continue;
				}
				zassert_ok(set_pin(pin, func, pol));
				zassert_equal(regs[reg], other | ((func | (pol << 3)) << shift));
				zassert_ok(mfd_rk806_pin_get(pmic, pin, &state));
				zassert_equal(state.function, func);
				zassert_equal(state.active_high, pol);
			}
		}
		zassert_ok(set_pin(pin, RK806_PIN_NONE, false));
	}
}

ZTEST(rk806_gpio, test_dvs_sources)
{
	zassert_ok(set_pin(1, RK806_PIN_DVS, true));
	for (uint8_t reg = 0x64; reg <= 0x6e; reg++) {
		regs[reg] = 0x02;
		zassert_equal(set_pin(1, RK806_PIN_NONE, true), -EBUSY);
		regs[reg] = 0x20;
		if (reg != 0x6b) {
			zassert_equal(set_pin(1, RK806_PIN_DVS, false), -EBUSY);
		}
		regs[reg] = 0;
	}
	zassert_equal(regs[MUX12], 0xc2);
	/* Ignore reserved bits, DVS_START sources and references to other pins. */
	regs[0x6b] = 0x29;
	zassert_ok(set_pin(1, RK806_PIN_NONE, true));
	regs[0x6b] = 0;
}

ZTEST(rk806_gpio, test_pin_ownership)
{
	regs[GPIO_CTRL] = 0x77;
	zassert_ok(set_pin(2, RK806_PIN_GPIO, false));
	zassert_equal(regs[GPIO_CTRL], 0x73);
	zassert_ok(gpio_pin_configure(port, 2, GPIO_OUTPUT_HIGH));
	zassert_equal(set_pin(2, RK806_PIN_RESTART, true), -EBUSY);
	zassert_equal(regs[MUX3], 0xa5);
	zassert_ok(gpio_pin_configure(port, 2, GPIO_DISCONNECTED));
	zassert_ok(set_pin(2, RK806_PIN_SLEEP, true));
	zassert_equal(gpio_pin_configure(port, 2, GPIO_OUTPUT), -EBUSY);
	zassert_equal(regs[MUX3], 0xa9);
}

ZTEST(rk806_gpio, test_pin_errors)
{
	struct rk806_pin_config state = {.function = RK806_PIN_SLEEP, .active_high = true};

	zassert_equal(mfd_rk806_pin_get(pmic, 3, &state), -EINVAL);
	zassert_equal(mfd_rk806_pin_get(pmic, 0, NULL), -EINVAL);
	zassert_equal(mfd_rk806_pin_configure(pmic, 0, NULL), -EINVAL);
	zassert_equal(set_pin(3, RK806_PIN_NONE, false), -EINVAL);
	zassert_equal(set_pin(1, 6, true), -EINVAL);
	regs[MUX3] = 0xa7;
	zassert_equal(set_pin(2, RK806_PIN_NONE, false), -EIO);
	zassert_equal(mfd_rk806_pin_get(pmic, 2, &state), -EIO);
	zassert_equal(state.function, RK806_PIN_SLEEP);
	zassert_true(state.active_high);

	rx_error = -ETIMEDOUT;
	zassert_equal(set_pin(1, RK806_PIN_SHUTDOWN, false), -ETIMEDOUT);
	rx_error = 0;
	fail_reg = MUX12;
	zassert_ok(set_pin(1, RK806_PIN_NONE, true));
	zassert_equal(set_pin(1, RK806_PIN_RESTART, true), -EIO);
	zassert_equal(regs[MUX12], 0x82);
	apply_write = true;
	fail_reg = MUX12;
	zassert_equal(set_pin(1, RK806_PIN_SLEEP, false), -EIO);
	zassert_equal(regs[MUX12], 0x12);
}

static void pin_worker(void *a, void *b, void *c)
{
	for (int i = 0; i < 101; i++) {
		worker_result = set_pin(0, RK806_PIN_SLEEP, i % 2 == 0);
		if (worker_result != 0) {
			return;
		}
		k_yield();
	}
}

ZTEST(rk806_gpio, test_shared_mux)
{
	k_thread_create(&worker, worker_stack, K_THREAD_STACK_SIZEOF(worker_stack), pin_worker,
			NULL, NULL, NULL, k_thread_priority_get(k_current_get()), 0, K_NO_WAIT);
	for (int i = 0; i < 101; i++) {
		zassert_ok(gpio_pin_configure(port, 1, GPIO_INPUT));
		k_yield();
		zassert_ok(gpio_pin_configure(port, 1, GPIO_DISCONNECTED));
	}
	zassert_ok(k_thread_join(&worker, K_SECONDS(2)));
	zassert_ok(worker_result);
	zassert_equal(regs[MUX12], 0x89);
}

ZTEST_SUITE(rk806, NULL, setup, NULL, NULL, NULL);
ZTEST_SUITE(rk806_gpio, NULL, NULL, gpio_before, NULL, NULL);
