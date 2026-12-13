# SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.28.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(scmi_clock_test)

# Only the protocol is linked. Select the DT macros required by scmi/util.h.
target_compile_definitions(app PRIVATE CONFIG_ARM_SCMI_MAILBOX_TRANSPORT=1)
target_sources(app PRIVATE src/main.c ${ZEPHYR_BASE}/drivers/firmware/scmi/clk.c)
