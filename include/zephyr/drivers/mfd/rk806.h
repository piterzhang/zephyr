/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Rockchip RK806 PMIC register access.
 * @ingroup mfd_interface_rk806
 */

#ifndef ZEPHYR_INCLUDE_DRIVERS_MFD_RK806_H_
#define ZEPHYR_INCLUDE_DRIVERS_MFD_RK806_H_

#include <stdint.h>
#include <zephyr/device.h>
#include <zephyr/sys/util.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @defgroup mfd_interface_rk806 Rockchip RK806
 * @ingroup mfd_interfaces
 * @{
 */

/**
 * @brief Read one RK806 register from thread context.
 *
 * @param dev RK806 parent device.
 * @param reg Register address.
 * @param[out] value Register contents, unchanged on failure.
 *
 * @retval 0 on success.
 * @retval -EINVAL if @p value is NULL.
 * @retval -EWOULDBLOCK if called from interrupt context.
 * @return Other negative errno on bus or locking failure.
 */
int mfd_rk806_read(const struct device *dev, uint8_t reg, uint8_t *value);

/**
 * @brief Write one RK806 register from thread context.
 *
 * @param dev RK806 parent device.
 * @param reg Register address.
 * @param value Byte to write, including any register-specific write mask.
 *
 * @retval 0 on success.
 * @retval -EWOULDBLOCK if called from interrupt context.
 * @return Other negative errno on bus or locking failure.
 */
int mfd_rk806_write(const struct device *dev, uint8_t reg, uint8_t value);

#ifdef CONFIG_MFD_RK806_IRQ
/** Falling edge of the power button input. */
#define RK806_PWRON_FALL BIT(0)
/** Rising edge of the power button input. */
#define RK806_PWRON_RISE BIT(1)

/**
 * @brief Report latched power button edges from the system workqueue.
 *
 * @param child Registered input device.
 * @param events Bit mask of RK806_PWRON_FALL and RK806_PWRON_RISE.
 * @return Zero on completion, or a negative error to retry the same
 *         snapshot. The handler must retain any partial progress.
 */
typedef int (*rk806_pwrkey_handler_t)(const struct device *child, uint8_t events);

/**
 * @brief Connect the power button child during device initialization.
 *
 * Call from the child initialization routine. The caller must serialize
 * registration attempts for the same parent. After successful registration,
 * the child and its handler must remain valid for the lifetime of the parent.
 *
 * @param dev RK806 parent device.
 * @param child Power button device.
 * @param handler Function receiving key events.
 * @return Zero on success or a negative errno on failure.
 */
int mfd_rk806_register_pwrkey(const struct device *dev, const struct device *child,
			      rk806_pwrkey_handler_t handler);
#endif

/** @} */

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_DRIVERS_MFD_RK806_H_ */
