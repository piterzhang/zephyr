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

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/device.h>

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

/** PWRCTRL function encodings in PWRCTRL_CONFIG0 and PWRCTRL_CONFIG1. */
enum rk806_pin_function {
	RK806_PIN_NONE,     /**< Ignore the external control signal. */
	RK806_PIN_SLEEP,    /**< Select the PMIC sleep state. */
	RK806_PIN_SHUTDOWN, /**< Shut down the PMIC on assertion. */
	RK806_PIN_RESTART,  /**< Reset the PMIC on assertion. */
	RK806_PIN_DVS,      /**< Select the alternate state of assigned rails. */
	RK806_PIN_GPIO,     /**< Use the pin as a GPIO. */
};

/** Configuration of one RK806 power control pin. */
struct rk806_pin_config {
	enum rk806_pin_function function; /**< Pin function. */
	bool active_high;                 /**< True for an active-high control signal. */
};

/**
 * @brief Read a PWRCTRL function and polarity from the PMIC.
 *
 * @param dev RK806 parent device with CONFIG_MFD_RK806_PINCTRL enabled.
 * @param pin Zero-based PWRCTRL index (0 to 2).
 * @param[out] config Configuration, unchanged on error.
 * @retval 0 on success.
 * @retval -EINVAL Invalid pin or NULL configuration.
 * @retval -EIO Reserved function encoding or I/O error.
 * @retval -EWOULDBLOCK Called from interrupt context.
 * @return Other negative errno on bus failure.
 */
int mfd_rk806_pin_get(const struct device *dev, uint8_t pin, struct rk806_pin_config *config);

/**
 * @brief Set a PWRCTRL function and polarity in a single mux write.
 *
 * A power action may take effect immediately if the signal is asserted.
 * Release GPIO claims with GPIO_DISCONNECTED and detach voltage selectors
 * before reassigning a pin. A new GPIO starts as an input. Configure its
 * direction and value through the GPIO API. Read back after a bus error.
 *
 * @param dev RK806 parent device with CONFIG_MFD_RK806_PINCTRL enabled.
 * @param pin Zero-based PWRCTRL index (0 to 2).
 * @param config Requested function and polarity.
 * @retval 0 on success.
 * @retval -EINVAL Invalid pin, function or NULL configuration.
 * @retval -EACCES GPIO use is reserved.
 * @retval -EBUSY A GPIO or voltage selector still owns the pin.
 * @retval -EIO Reserved function encoding or I/O error.
 * @retval -EWOULDBLOCK Called from interrupt context.
 * @return Other negative errno on bus failure.
 */
int mfd_rk806_pin_configure(const struct device *dev, uint8_t pin,
			    const struct rk806_pin_config *config);

/** @} */

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_DRIVERS_MFD_RK806_H_ */
