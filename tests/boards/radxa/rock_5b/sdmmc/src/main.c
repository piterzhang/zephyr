/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/device.h>
#include <zephyr/storage/disk_access.h>
#include <zephyr/ztest.h>

#define SD_DISK    DT_NODELABEL(sdmmc_disk)
#define SD_NAME    DT_PROP(SD_DISK, disk_name)
#define BLOCK_SIZE 512U
/* Cross the first 4 KiB IDMAC descriptor boundary. */
#define BLOCKS     9U

static uint8_t multi[BLOCKS * BLOCK_SIZE] __aligned(CONFIG_DCACHE_LINE_SIZE);
static uint8_t single[BLOCK_SIZE] __aligned(CONFIG_DCACHE_LINE_SIZE);

/* The removable card may contain the boot image. Only issue reads. */
ZTEST(rock_5b_sdmmc, test_disk_read)
{
	uint32_t size;
	uint32_t count;

	zassert_true(device_is_ready(DEVICE_DT_GET(DT_PARENT(SD_DISK))));
	zassert_ok(disk_access_ioctl(SD_NAME, DISK_IOCTL_CTRL_INIT, NULL));
	zassert_equal(disk_access_status(SD_NAME), DISK_STATUS_OK);
	zassert_ok(disk_access_ioctl(SD_NAME, DISK_IOCTL_GET_SECTOR_SIZE, &size));
	zassert_ok(disk_access_ioctl(SD_NAME, DISK_IOCTL_GET_SECTOR_COUNT, &count));
	zassert_equal(size, BLOCK_SIZE);
	zassert_true(count >= BLOCKS);

	memset(multi, 0xa5, sizeof(multi));
	zassert_ok(disk_access_read(SD_NAME, multi, 0, BLOCKS));
	for (uint32_t i = 0; i < BLOCKS; i++) {
		memset(single, 0x5a, sizeof(single));
		zassert_ok(disk_access_read(SD_NAME, single, i, 1));
		zassert_mem_equal(single, &multi[i * BLOCK_SIZE], BLOCK_SIZE);
	}

	zassert_ok(disk_access_ioctl(SD_NAME, DISK_IOCTL_CTRL_DEINIT, NULL));
	zassert_equal(disk_access_status(SD_NAME), DISK_STATUS_UNINIT);
}

ZTEST_SUITE(rock_5b_sdmmc, NULL, NULL, NULL, NULL, NULL);
