/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/bluetooth/byteorder.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/hci_types.h>
#include <zephyr/drivers/bluetooth.h>
#include <zephyr/drivers/serial/uart_emul.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/net_buf.h>
#include <zephyr/ztest.h>

#define HCI_NODE   DT_CHOSEN(zephyr_bt_hci)
#define WAIT_TIME  K_MSEC(50)
#define PACKET_GAP K_MSEC(CONFIG_BT_H4_RX_TIMEOUT_MS + 50)
#define FLUSH_GAP  K_MSEC(CONFIG_BT_H4_RX_FLUSH_IDLE_MS + 30)

static const struct device *const hci = DEVICE_DT_GET(HCI_NODE);
static const struct device *const uart = DEVICE_DT_GET(DT_PARENT(HCI_NODE));

static const uint8_t event[] = {
	BT_HCI_H4_EVT, BT_HCI_EVT_CMD_COMPLETE,
	sizeof(struct bt_hci_evt_cmd_complete) + sizeof(struct bt_hci_evt_cc_status),
	1U, BT_BYTES_LIST_LE16(BT_HCI_OP_RESET), BT_HCI_ERR_SUCCESS,
};

static void uart_rx(const uint8_t *data, size_t len)
{
	zassert_equal(uart_emul_put_rx_data(uart, data, len), len);
}

static void flush_uart(void)
{
	(void)uart_emul_flush_rx_data(uart);
	(void)uart_emul_flush_tx_data(uart);
}

static K_FIFO_DEFINE(received);

static int recv(const struct device *dev, struct net_buf *buf)
{
	k_fifo_put(&received, buf);
	return 0;
}

static void expect_event(void)
{
	struct net_buf *buf = k_fifo_get(&received, WAIT_TIME);

	zassert_not_null(buf, "No HCI event received");
	zexpect_equal(buf->len, sizeof(event));
	zexpect_mem_equal(buf->data, event, MIN(buf->len, sizeof(event)));
	net_buf_unref(buf);
	zexpect_true(k_fifo_is_empty(&received), "Unexpected HCI event");
}

/* A packet that is cut off at any point does not affect the next one */
ZTEST(h4_rx_recovery, test_incomplete_packet)
{
	for (size_t len = 1U; len < sizeof(event); len++) {
		uart_rx(event, len);
		k_sleep(PACKET_GAP);
		uart_rx(event, sizeof(event));
		expect_event();
	}
}

/* A gap within the limit does not break a packet */
ZTEST(h4_rx_recovery, test_slow_packet)
{
	for (size_t i = 0U; i < sizeof(event); i++) {
		uart_rx(&event[i], 1U);
		k_sleep(K_MSEC(CONFIG_BT_H4_RX_TIMEOUT_MS / 2));
	}

	expect_event();
}

/* Input after an unknown type is dropped, also if it looks like a packet */
ZTEST(h4_rx_recovery, test_unknown_type)
{
	const uint8_t unknown = 0xff;

	uart_rx(&unknown, sizeof(unknown));
	uart_rx(event, sizeof(event));
	zexpect_is_null(k_fifo_get(&received, FLUSH_GAP));

	uart_rx(event, sizeof(event));
	expect_event();
}

/* A UART error drops the packet that it hits */
ZTEST(h4_rx_recovery, test_uart_error)
{
	uart_rx(event, 4U);
	k_sleep(K_MSEC(1));
	uart_emul_set_errors(uart, UART_ERROR_OVERRUN);
	uart_rx(&event[4], sizeof(event) - 4U);
	zexpect_is_null(k_fifo_get(&received, FLUSH_GAP));

	uart_rx(event, sizeof(event));
	expect_event();
}

static void open_transport(void *fixture)
{
	flush_uart();
	zassert_ok(bt_hci_open(hci, recv));
}

static void close_transport(void *fixture)
{
	zassert_ok(bt_hci_close(hci));
	net_buf_fifo_purge(&received);
	flush_uart();
}

ZTEST_SUITE(h4_rx_recovery, NULL, NULL, open_transport, close_transport, NULL);
