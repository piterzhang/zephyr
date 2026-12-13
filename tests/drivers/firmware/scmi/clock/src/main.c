/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/drivers/firmware/scmi/clk.h>
#include <zephyr/ztest.h>

static size_t payload_size;

int scmi_send_message(struct scmi_protocol *proto, struct scmi_message *msg,
		      struct scmi_message *reply, bool use_polling)
{
	uint32_t words[3];

	zassert_equal(SCMI_MESSAGE_HDR_TAKE_MSGID(msg->hdr), 0x7U);
	zassert_equal(msg->len, payload_size);
	memcpy(words, msg->content, payload_size);
	zassert_equal(words[0], 23U);
	zassert_equal(words[1], 1U);
	if (payload_size == 12U) {
		zassert_equal(words[2], 0U);
	}
	*(int32_t *)reply->content = SCMI_SUCCESS;
	return 0;
}

int scmi_status_to_errno(int status)
{
	return status == SCMI_SUCCESS ? 0 : -EIO;
}

static void check_enable(uint32_t version, size_t size)
{
	struct scmi_protocol protocol = {.id = SCMI_PROTOCOL_CLOCK, .version = version};
	struct scmi_clock_config cfg = {.clk_id = 23U, .attributes = 1U};

	payload_size = size;
	zassert_ok(scmi_clock_config_set(&protocol, &cfg));
}

ZTEST(scmi_clock, test_config_set_legacy)
{
	check_enable(0x10000, 8U);
	check_enable(0x20000, 8U);
}

ZTEST(scmi_clock, test_config_set_extended)
{
	check_enable(0x30000, 12U);
}

ZTEST_SUITE(scmi_clock, NULL, NULL, NULL, NULL, NULL);
