/*
 * Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * A parent that calls its interrupt callback synchronously from
 * uart_irq_tx_enable(), as PL011 does, with a consumer that enables its TX
 * interrupt from its callback.
 */

#define DT_DRV_COMPAT vnd_uart_sync_irq

#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/gpio/gpio_emul.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/sys/util.h>
#include <zephyr/ztest.h>

#define SYNC_FIFO_SIZE 16

struct sync_parent_data {
	uart_irq_callback_user_data_t cb;
	void *cb_data;
	bool tx_en;
	bool rx_en;
	/* The next uart_irq_tx_enable() calls the callback */
	bool tx_sw_call;
	uint8_t rx[SYNC_FIFO_SIZE];
	size_t rx_len;
	uint8_t tx[SYNC_FIFO_SIZE];
	size_t tx_len;
	/* Last uart_poll_out_u16() character */
	uint16_t out_u16;
};

static int sync_poll_in(const struct device *dev, unsigned char *c)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(c);

	return -1;
}

static void sync_poll_out(const struct device *dev, unsigned char c)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(c);
}

static int sync_fifo_fill(const struct device *dev, const uint8_t *buf, int size)
{
	struct sync_parent_data *data = dev->data;
	size_t n = MIN((size_t)size, sizeof(data->tx) - data->tx_len);

	memcpy(&data->tx[data->tx_len], buf, n);
	data->tx_len += n;

	return (int)n;
}

static int sync_fifo_read(const struct device *dev, uint8_t *buf, const int size)
{
	struct sync_parent_data *data = dev->data;
	size_t n = MIN((size_t)size, data->rx_len);

	memcpy(buf, data->rx, n);
	memmove(data->rx, &data->rx[n], data->rx_len - n);
	data->rx_len -= n;

	return (int)n;
}

static void sync_irq_tx_enable(const struct device *dev)
{
	struct sync_parent_data *data = dev->data;

	data->tx_en = true;

	if (!data->tx_sw_call || data->cb == NULL) {
		return;
	}
	data->tx_sw_call = false;

	/* As PL011: call back while the TX interrupt stays enabled, bounded here */
	for (int i = 0; data->tx_en && i < 8; i++) {
		data->cb(dev, data->cb_data);
	}
}

static void sync_irq_tx_disable(const struct device *dev)
{
	struct sync_parent_data *data = dev->data;

	data->tx_en = false;
	data->tx_sw_call = true;
}

static int sync_irq_tx_ready(const struct device *dev)
{
	struct sync_parent_data *data = dev->data;

	return data->tx_en ? (int)(sizeof(data->tx) - data->tx_len) : 0;
}

static int sync_irq_tx_complete(const struct device *dev)
{
	ARG_UNUSED(dev);

	return 1;
}

static void sync_irq_rx_enable(const struct device *dev)
{
	struct sync_parent_data *data = dev->data;

	data->rx_en = true;
}

static void sync_irq_rx_disable(const struct device *dev)
{
	struct sync_parent_data *data = dev->data;

	data->rx_en = false;
}

static int sync_irq_rx_ready(const struct device *dev)
{
	struct sync_parent_data *data = dev->data;

	return (data->rx_en && data->rx_len > 0U) ? 1 : 0;
}

static void sync_irq_err(const struct device *dev)
{
	ARG_UNUSED(dev);
}

static int sync_irq_is_pending(const struct device *dev)
{
	return (sync_irq_rx_ready(dev) > 0 || sync_irq_tx_ready(dev) > 0) ? 1 : 0;
}

static void sync_irq_update(const struct device *dev)
{
	ARG_UNUSED(dev);
}

static void sync_irq_callback_set(const struct device *dev, uart_irq_callback_user_data_t cb,
				  void *cb_data)
{
	struct sync_parent_data *data = dev->data;

	data->cb = cb;
	data->cb_data = cb_data;
}

#ifdef CONFIG_UART_WIDE_DATA
static void sync_poll_out_u16(const struct device *dev, uint16_t out_u16)
{
	struct sync_parent_data *data = dev->data;

	data->out_u16 = out_u16;
}
#endif

#ifdef CONFIG_UART_DRV_CMD
static int sync_drv_cmd(const struct device *dev, uint32_t cmd, uint32_t p)
{
	ARG_UNUSED(dev);

	return (int)(cmd + p);
}
#endif

static DEVICE_API(uart, sync_parent_api) = {
	.poll_in = sync_poll_in,
	.poll_out = sync_poll_out,
	.fifo_fill = sync_fifo_fill,
	.fifo_read = sync_fifo_read,
	.irq_tx_enable = sync_irq_tx_enable,
	.irq_tx_disable = sync_irq_tx_disable,
	.irq_tx_ready = sync_irq_tx_ready,
	.irq_tx_complete = sync_irq_tx_complete,
	.irq_rx_enable = sync_irq_rx_enable,
	.irq_rx_disable = sync_irq_rx_disable,
	.irq_rx_ready = sync_irq_rx_ready,
	.irq_err_enable = sync_irq_err,
	.irq_err_disable = sync_irq_err,
	.irq_is_pending = sync_irq_is_pending,
	.irq_update = sync_irq_update,
	.irq_callback_set = sync_irq_callback_set,
#ifdef CONFIG_UART_WIDE_DATA
	.poll_out_u16 = sync_poll_out_u16,
#endif
#ifdef CONFIG_UART_DRV_CMD
	.drv_cmd = sync_drv_cmd,
#endif
};

#define SYNC_PARENT_DEFINE(n)                                                                      \
	static struct sync_parent_data sync_parent_data_##n = {.tx_sw_call = true};                \
	DEVICE_DT_INST_DEFINE(n, NULL, NULL, &sync_parent_data_##n, NULL, PRE_KERNEL_1,            \
			      CONFIG_SERIAL_INIT_PRIORITY, &sync_parent_api);

DT_INST_FOREACH_STATUS_OKAY(SYNC_PARENT_DEFINE)

/* The peer sends: data arrives and the parent interrupts */
static void sync_parent_receive(const struct device *dev, const uint8_t *buf, size_t len)
{
	struct sync_parent_data *data = dev->data;

	zassert_true(len <= sizeof(data->rx) - data->rx_len);
	memcpy(&data->rx[data->rx_len], buf, len);
	data->rx_len += len;

	zassert_not_null(data->cb);
	data->cb(dev, data->cb_data);
}

/* Echoes what it receives, enabling its TX interrupt from the callback */
struct echo {
	uint8_t buf[SYNC_FIFO_SIZE];
	size_t len;
	size_t sent;
	int depth;
	int max_depth;
};

static void echo_cb(const struct device *dev, void *user_data)
{
	struct echo *e = user_data;

	e->depth++;
	e->max_depth = MAX(e->max_depth, e->depth);

	uart_irq_update(dev);

	while (uart_irq_rx_ready(dev) > 0 && e->len < sizeof(e->buf)) {
		int n = uart_fifo_read(dev, &e->buf[e->len], sizeof(e->buf) - e->len);

		if (n <= 0) {
			break;
		}
		e->len += n;
		uart_irq_tx_enable(dev);
	}

	if (uart_irq_tx_ready(dev) > 0) {
		e->sent += uart_fifo_fill(dev, &e->buf[e->sent], e->len - e->sent);
		if (e->sent == e->len) {
			uart_irq_tx_disable(dev);
		}
	}

	e->depth--;
}

static void check_echo(const struct device *dev, const struct device *parent,
		       const struct gpio_dt_spec *cts)
{
	static const uint8_t msg[] = "echo";
	struct sync_parent_data *pdata = parent->data;
	struct echo e = {0};

	zassert_true(device_is_ready(dev));
	zassert_ok(gpio_emul_input_set_dt(cts, 0));
	pdata->tx_len = 0;

	zassert_ok(uart_irq_callback_user_data_set(dev, echo_cb, &e));
	uart_irq_rx_enable(dev);

	sync_parent_receive(parent, msg, sizeof(msg));

	uart_irq_rx_disable(dev);
	uart_irq_callback_set(dev, NULL);

	/* The parent's synchronous callback must not re-enter the consumer's */
	zassert_equal(e.max_depth, 1, "consumer callback re-entered");
	zassert_equal(e.sent, sizeof(msg));
	zassert_equal(pdata->tx_len, sizeof(msg));
	zassert_mem_equal(pdata->tx, msg, sizeof(msg));
	zassert_false(pdata->tx_en, "TX interrupt left enabled");
}

ZTEST(uart_sw_rts_cts_sync, test_echo_buffered)
{
	const struct gpio_dt_spec cts = GPIO_DT_SPEC_GET(DT_NODELABEL(uart_fc_sync), cts_gpios);

	check_echo(DEVICE_DT_GET(DT_NODELABEL(uart_fc_sync)),
		   DEVICE_DT_GET(DT_NODELABEL(sync_parent0)), &cts);
}

ZTEST(uart_sw_rts_cts_sync, test_echo_direct)
{
	const struct gpio_dt_spec cts =
		GPIO_DT_SPEC_GET(DT_NODELABEL(uart_fc_sync_direct), cts_gpios);

	check_echo(DEVICE_DT_GET(DT_NODELABEL(uart_fc_sync_direct)),
		   DEVICE_DT_GET(DT_NODELABEL(sync_parent1)), &cts);
}

ZTEST(uart_sw_rts_cts_sync, test_drv_cmd_passed_to_parent)
{
	Z_TEST_SKIP_IFNDEF(CONFIG_UART_DRV_CMD);

	zassert_equal(uart_drv_cmd(DEVICE_DT_GET(DT_NODELABEL(uart_fc_sync)), 3, 4), 7);
}

ZTEST(uart_sw_rts_cts_sync, test_poll_out_u16)
{
	const struct gpio_dt_spec cts = GPIO_DT_SPEC_GET(DT_NODELABEL(uart_fc_sync), cts_gpios);
	const struct device *parent = DEVICE_DT_GET(DT_NODELABEL(sync_parent0));
	struct sync_parent_data *pdata = parent->data;

	Z_TEST_SKIP_IFNDEF(CONFIG_UART_WIDE_DATA);

	zassert_ok(gpio_emul_input_set_dt(&cts, 0));
	uart_poll_out_u16(DEVICE_DT_GET(DT_NODELABEL(uart_fc_sync)), 0x1a5);
	zassert_equal(pdata->out_u16, 0x1a5);
}

ZTEST_SUITE(uart_sw_rts_cts_sync, NULL, NULL, NULL, NULL, NULL);
