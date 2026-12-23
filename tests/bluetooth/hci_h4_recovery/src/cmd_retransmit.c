/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#include <string.h>

#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/byteorder.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/hci_types.h>
#include <zephyr/drivers/serial/uart_emul.h>
#include <zephyr/kernel.h>
#include <zephyr/net_buf.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/ztest.h>

#define CMD_PKT_SIZE (1U + sizeof(struct bt_hci_cmd_hdr))

static const struct device *const uart = DEVICE_DT_GET(DT_PARENT(DT_CHOSEN(zephyr_bt_hci)));

/* The Host with a controller that responds over the UART */

static K_SEM_DEFINE(tx_ready, 0, 1);

static struct {
	uint16_t opcode;
	/* Number of responses to cut off after rsp_len bytes */
	unsigned int faults;
	size_t rsp_len;
	k_timeout_t delay;
	unsigned int received;
} ctlr;

static void ctlr_expect(uint16_t opcode, unsigned int faults, size_t rsp_len)
{
	ctlr.opcode = opcode;
	ctlr.faults = faults;
	ctlr.rsp_len = rsp_len;
	ctlr.delay = K_NO_WAIT;
	ctlr.received = 0U;
}

static void tx_data_ready(const struct device *dev, size_t size, void *user_data)
{
	k_sem_give(&tx_ready);
}

static void ctlr_respond(uint16_t opcode)
{
	/* Return parameters of any command that the Host sends here */
	uint8_t rsp[1U + sizeof(struct bt_hci_evt_hdr) + sizeof(struct bt_hci_evt_cmd_complete) +
		    sizeof(struct bt_hci_rp_read_supported_commands)] = {
		BT_HCI_H4_EVT, BT_HCI_EVT_CMD_COMPLETE,
		sizeof(rsp) - 1U - sizeof(struct bt_hci_evt_hdr),
		1U, BT_BYTES_LIST_LE16(opcode), BT_HCI_ERR_SUCCESS,
	};
	uint8_t *rp = &rsp[6];
	size_t len = sizeof(rsp);

	if (opcode == BT_HCI_OP_READ_LOCAL_FEATURES) {
		/* BR/EDR Not Supported and LE Supported (Controller) */
		rp[1 + 4] = BIT(5) | BIT(6);
	} else if (opcode == BT_HCI_OP_READ_SUPPORTED_COMMANDS) {
		(void)memset(&rp[1], 0xff, sizeof(rsp) - 7U);
	}

	if (opcode == ctlr.opcode) {
		ctlr.received++;
		k_sleep(ctlr.delay);

		if (ctlr.faults > 0U) {
			ctlr.faults--;
			len = ctlr.rsp_len;
		}
	}

	(void)uart_emul_put_rx_data(uart, rsp, len);
}

static void ctlr_thread(void *p1, void *p2, void *p3)
{
	uint8_t cmd[CMD_PKT_SIZE + UINT8_MAX];
	size_t len = 0U;

	while (true) {
		size_t cmd_len;

		len += uart_emul_get_tx_data(uart, &cmd[len], sizeof(cmd) - len);
		cmd_len = (len < CMD_PKT_SIZE) ? CMD_PKT_SIZE : CMD_PKT_SIZE + cmd[3];
		if (len < cmd_len) {
			(void)k_sem_take(&tx_ready, K_FOREVER);
			continue;
		}

		ctlr_respond(sys_get_le16(&cmd[1]));
		len -= cmd_len;
		(void)memmove(cmd, &cmd[cmd_len], len);
	}
}

static K_THREAD_STACK_DEFINE(ctlr_stack, 2048);
static struct k_thread ctlr_thread_data;

/* The command is sent again if its response is lost, in whole or in part */
ZTEST(hci_cmd_retransmit, test_lost_response)
{
	for (size_t len = 0U; len < 8U; len++) {
		ctlr_expect(BT_HCI_OP_LE_RAND, 1U, len);
		zassert_ok(bt_hci_cmd_send_sync(BT_HCI_OP_LE_RAND, NULL, NULL));
		zassert_equal(ctlr.received, 2U);
	}
}

/* The last retransmission can still complete the command */
ZTEST(hci_cmd_retransmit, test_last_attempt)
{
	ctlr_expect(BT_HCI_OP_LE_RAND, CONFIG_BT_HCI_CMD_RETRANSMIT_COUNT, 5U);
	zassert_ok(bt_hci_cmd_send_sync(BT_HCI_OP_LE_RAND, NULL, NULL));
	zassert_equal(ctlr.received, 1U + CONFIG_BT_HCI_CMD_RETRANSMIT_COUNT);
}

/* The parameters are sent again too */
ZTEST(hci_cmd_retransmit, test_parameters)
{
	struct net_buf *buf = bt_hci_cmd_alloc(K_NO_WAIT);

	zassert_not_null(buf);
	(void)net_buf_add(buf, sizeof(struct bt_hci_cp_le_set_event_mask));

	ctlr_expect(BT_HCI_OP_LE_SET_EVENT_MASK, 1U, 0U);
	zassert_ok(bt_hci_cmd_send_sync(BT_HCI_OP_LE_SET_EVENT_MASK, buf, NULL));
	zassert_equal(ctlr.received, 2U);

	/* The controller is in sync with the commands */
	ctlr_expect(BT_HCI_OP_LE_RAND, 0U, 0U);
	zassert_ok(bt_hci_cmd_send_sync(BT_HCI_OP_LE_RAND, NULL, NULL));
	zassert_equal(ctlr.received, 1U);
}

/* A lost response to a command without a waiting sender blocks the next one */
ZTEST(hci_cmd_retransmit, test_queued_behind_lost_response)
{
	ctlr_expect(BT_HCI_OP_LE_READ_SUPP_STATES, 1U, 0U);
	zassert_ok(bt_hci_cmd_send(BT_HCI_OP_LE_READ_SUPP_STATES, NULL));
	zassert_ok(bt_hci_cmd_send_sync(BT_HCI_OP_LE_RAND, NULL, NULL));
	zassert_equal(ctlr.received, 2U);
}

/* A command that is not safe to execute twice is sent once */
ZTEST(hci_cmd_retransmit, test_not_repeatable)
{
	ctlr_expect(BT_HCI_OP_LE_CREATE_CONN_CANCEL, 0U, 0U);
	ctlr.delay = K_SECONDS(8);
	zassert_ok(bt_hci_cmd_send_sync(BT_HCI_OP_LE_CREATE_CONN_CANCEL, NULL, NULL));
	zassert_equal(ctlr.received, 1U);
}

static void *enable_host(void)
{
	(void)uart_emul_flush_rx_data(uart);
	(void)uart_emul_flush_tx_data(uart);
	uart_emul_callback_tx_data_ready_set(uart, tx_data_ready, NULL);
	(void)k_thread_create(&ctlr_thread_data, ctlr_stack, K_THREAD_STACK_SIZEOF(ctlr_stack),
			      ctlr_thread, NULL, NULL, NULL, K_PRIO_PREEMPT(0), 0, K_NO_WAIT);

	/* The Host comes up although the first response is lost */
	ctlr_expect(BT_HCI_OP_RESET, 1U, 3U);
	zassert_ok(bt_enable(NULL));
	zassert_equal(ctlr.received, 2U);

	return NULL;
}

static void disable_host(void *fixture)
{
	zassert_ok(bt_disable());
	k_thread_abort(&ctlr_thread_data);
	uart_emul_callback_tx_data_ready_set(uart, NULL, NULL);
}

ZTEST_SUITE(hci_cmd_retransmit, NULL, enable_host, NULL, NULL, disable_host);
