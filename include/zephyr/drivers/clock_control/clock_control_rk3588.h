/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_INCLUDE_DRIVERS_CLOCK_CONTROL_CLOCK_CONTROL_RK3588_H_
#define ZEPHYR_INCLUDE_DRIVERS_CLOCK_CONTROL_CLOCK_CONTROL_RK3588_H_

#include <stdint.h>

/** SDMMC phase for clock_control_configure() on SCLK_SDMMC_DRV or SCLK_SDMMC_SAMPLE. */
struct rk3588_sdmmc_phase {
	uint8_t quadrant; /**< Coarse shift in units of 90 degrees, from 0 to 3. */
	uint8_t taps;     /**< Additional delay elements, or zero to bypass the delay line. */
};

#endif /* ZEPHYR_INCLUDE_DRIVERS_CLOCK_CONTROL_CLOCK_CONTROL_RK3588_H_ */
