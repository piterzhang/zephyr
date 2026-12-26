/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_DRIVERS_SDHC_SDHC_DW_MMC_TUNING_H_
#define ZEPHYR_DRIVERS_SDHC_SDHC_DW_MMC_TUNING_H_

#include <errno.h>
#include <zephyr/sys/util.h>

/* A partial period cannot wrap. Keep the first window on ties and
 * require a passing sample on each side of the selected point.
 */
static inline int dw_mmc_tuning_center(uint32_t valid, uint32_t *center)
{
	uint32_t width = 0U;
	uint32_t run = 0U;
	uint32_t end = 0U;

	for (uint32_t i = 0U; valid != 0U; i++, valid >>= 1) {
		run = (valid & 1U) != 0U ? run + 1U : 0U;
		if (run > width) {
			end = i;
			width = run;
		}
	}
	if (width < 3U) {
		return -EIO;
	}
	*center = end - width / 2U;
	return 0;
}

#endif /* ZEPHYR_DRIVERS_SDHC_SDHC_DW_MMC_TUNING_H_ */
