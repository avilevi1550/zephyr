/*
 * Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * A parent modeled on the 16550, with buffered receive over it: one source
 * latched per uart_irq_update(), receive data first, transmitter empty
 * acknowledged by latching it, a TX FIFO filled without checking its space,
 * and an edge-triggered interrupt line. The test plays the line and the
 * transmitter step by step.
 */

#define DT_DRV_COMPAT vnd_uart_latched_irq

#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/gpio/gpio_emul.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/sys/util.h>
#include <zephyr/ztest.h>

#define LATCHED_FIFO_SIZE 16
#define LATCHED_WIRE_SIZE 64

enum latched_source {
	LATCHED_NONE,
	LATCHED_RX,
	LATCHED_THRE,
};

struct latched_parent_data {
	uart_irq_callback_user_data_t cb;
	void *cb_data;
	bool tx_en;
	bool rx_en;
	/* Transmitter empty interrupt raised and not acknowledged */
	bool thre;
	enum latched_source latched;
	/* Interrupt line level, and a rising edge not yet delivered */
	bool line;
	bool edge;
	uint8_t rx[LATCHED_FIFO_SIZE];
	size_t rx_len;
	uint8_t tx[LATCHED_FIFO_SIZE];
	size_t tx_len;
	/* Bytes written to a full TX FIFO, and received into a full RX FIFO */
	size_t tx_lost;
	size_t rx_lost;
	/* Bytes the transmitter shifted out */
	uint8_t wire[LATCHED_WIRE_SIZE];
	size_t wire_len;
};

static void line_update(const struct device *dev)
{
	struct latched_parent_data *data = dev->data;
	bool line = (data->rx_en && data->rx_len > 0U) || (data->tx_en && data->thre);

	if (line && !data->line) {
		data->edge = true;
	}
	data->line = line;
}

static int latched_poll_in(const struct device *dev, unsigned char *c)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(c);

	return -1;
}

static void latched_poll_out(const struct device *dev, unsigned char c)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(c);
}

static int latched_fifo_fill(const struct device *dev, const uint8_t *buf, int size)
{
	struct latched_parent_data *data = dev->data;
	int n = MIN(size, LATCHED_FIFO_SIZE);

	/* As ns16550: writes up to the FIFO size whatever the FIFO holds */
	for (int i = 0; i < n; i++) {
		if (data->tx_len < sizeof(data->tx)) {
			data->tx[data->tx_len++] = buf[i];
		} else {
			data->tx_lost++;
		}
	}
	data->thre = false;
	line_update(dev);

	return n;
}

static int latched_fifo_read(const struct device *dev, uint8_t *buf, const int size)
{
	struct latched_parent_data *data = dev->data;
	size_t n = MIN((size_t)size, data->rx_len);

	memcpy(buf, data->rx, n);
	memmove(data->rx, &data->rx[n], data->rx_len - n);
	data->rx_len -= n;
	line_update(dev);

	return (int)n;
}

static void latched_irq_tx_enable(const struct device *dev)
{
	struct latched_parent_data *data = dev->data;

	if (!data->tx_en && data->tx_len == 0U) {
		/* Enabling the interrupt with the FIFO empty raises it */
		data->thre = true;
	}
	data->tx_en = true;
	line_update(dev);
}

static void latched_irq_tx_disable(const struct device *dev)
{
	struct latched_parent_data *data = dev->data;

	data->tx_en = false;
	line_update(dev);
}

static int latched_irq_tx_ready(const struct device *dev)
{
	struct latched_parent_data *data = dev->data;

	return data->latched == LATCHED_THRE ? 1 : 0;
}

static int latched_irq_tx_complete(const struct device *dev)
{
	struct latched_parent_data *data = dev->data;

	return data->tx_len == 0U ? 1 : 0;
}

static void latched_irq_rx_enable(const struct device *dev)
{
	struct latched_parent_data *data = dev->data;

	data->rx_en = true;
	line_update(dev);
}

static void latched_irq_rx_disable(const struct device *dev)
{
	struct latched_parent_data *data = dev->data;

	data->rx_en = false;
	line_update(dev);
}

static int latched_irq_rx_ready(const struct device *dev)
{
	struct latched_parent_data *data = dev->data;

	return data->latched == LATCHED_RX ? 1 : 0;
}

static void latched_irq_err(const struct device *dev)
{
	ARG_UNUSED(dev);
}

static int latched_irq_is_pending(const struct device *dev)
{
	struct latched_parent_data *data = dev->data;

	return data->latched != LATCHED_NONE ? 1 : 0;
}

static void latched_irq_update(const struct device *dev)
{
	struct latched_parent_data *data = dev->data;

	if (data->rx_en && data->rx_len > 0U) {
		data->latched = LATCHED_RX;
	} else if (data->tx_en && data->thre) {
		/* Latching transmitter empty acknowledges it, as reading IIR does */
		data->latched = LATCHED_THRE;
		data->thre = false;
	} else {
		data->latched = LATCHED_NONE;
	}
	line_update(dev);
}

static void latched_irq_callback_set(const struct device *dev, uart_irq_callback_user_data_t cb,
				     void *cb_data)
{
	struct latched_parent_data *data = dev->data;

	data->cb = cb;
	data->cb_data = cb_data;
}

static DEVICE_API(uart, latched_parent_api) = {
	.poll_in = latched_poll_in,
	.poll_out = latched_poll_out,
	.fifo_fill = latched_fifo_fill,
	.fifo_read = latched_fifo_read,
	.irq_tx_enable = latched_irq_tx_enable,
	.irq_tx_disable = latched_irq_tx_disable,
	.irq_tx_ready = latched_irq_tx_ready,
	.irq_tx_complete = latched_irq_tx_complete,
	.irq_rx_enable = latched_irq_rx_enable,
	.irq_rx_disable = latched_irq_rx_disable,
	.irq_rx_ready = latched_irq_rx_ready,
	.irq_err_enable = latched_irq_err,
	.irq_err_disable = latched_irq_err,
	.irq_is_pending = latched_irq_is_pending,
	.irq_update = latched_irq_update,
	.irq_callback_set = latched_irq_callback_set,
};

#define LATCHED_PARENT_DEFINE(n)                                                                   \
	static struct latched_parent_data latched_parent_data_##n;                                 \
	DEVICE_DT_INST_DEFINE(n, NULL, NULL, &latched_parent_data_##n, NULL, PRE_KERNEL_1,         \
			      CONFIG_SERIAL_INIT_PRIORITY, &latched_parent_api);

DT_INST_FOREACH_STATUS_OKAY(LATCHED_PARENT_DEFINE)

/* Deliver the interrupt if the line rose since it was last delivered */
static void latched_deliver(const struct device *dev)
{
	struct latched_parent_data *data = dev->data;

	if (data->edge && data->cb != NULL) {
		data->edge = false;
		data->cb(dev, data->cb_data);
	}
}

/* The transmitter shifts the FIFO out and raises transmitter empty */
static void latched_transmit(const struct device *dev)
{
	struct latched_parent_data *data = dev->data;

	if (data->tx_len == 0U) {
		return;
	}
	zassert_true(data->wire_len + data->tx_len <= sizeof(data->wire));
	memcpy(&data->wire[data->wire_len], data->tx, data->tx_len);
	data->wire_len += data->tx_len;
	data->tx_len = 0;
	data->thre = true;
	line_update(dev);
}

static void latched_receive(const struct device *dev, uint8_t c)
{
	struct latched_parent_data *data = dev->data;

	if (data->rx_len < sizeof(data->rx)) {
		data->rx[data->rx_len++] = c;
	} else {
		data->rx_lost++;
	}
	line_update(dev);
}

/* Sends a message and counts what it receives, in the documented callback loop */
struct pump {
	const uint8_t *msg;
	size_t len;
	size_t sent;
	size_t received;
};

static void pump_cb(const struct device *dev, void *user_data)
{
	struct pump *p = user_data;

	while (true) {
		uint8_t c;

		uart_irq_update(dev);
		if (uart_irq_is_pending(dev) <= 0) {
			break;
		}
		while (uart_irq_rx_ready(dev) > 0 && uart_fifo_read(dev, &c, 1) == 1) {
			p->received++;
		}
		if (uart_irq_tx_ready(dev) > 0) {
			if (p->sent < p->len) {
				p->sent += uart_fifo_fill(dev, &p->msg[p->sent], p->len - p->sent);
			} else {
				uart_irq_tx_disable(dev);
			}
		}
	}
}

/*
 * Sends 64 bytes while the parent transmits a FIFO per step. With rx_each_step,
 * a byte also arrives at each step, so that receive data and transmitter empty
 * are pending together and the latch reports receive data first.
 */
static void check_pump(bool rx_each_step)
{
	uint8_t msg[LATCHED_WIRE_SIZE];
	const struct device *dev = DEVICE_DT_GET(DT_NODELABEL(uart_fc_latched));
	const struct device *parent = DEVICE_DT_GET(DT_NODELABEL(latched_parent0));
	const struct gpio_dt_spec cts = GPIO_DT_SPEC_GET(DT_NODELABEL(uart_fc_latched), cts_gpios);
	struct latched_parent_data *pdata = parent->data;
	struct pump p = {.msg = msg, .len = sizeof(msg)};
	size_t arrived = 0;

	for (size_t i = 0; i < sizeof(msg); i++) {
		msg[i] = (uint8_t)(i * 7U);
	}
	zassert_true(device_is_ready(dev));
	zassert_ok(gpio_emul_input_set_dt(&cts, 0));

	zassert_ok(uart_irq_callback_user_data_set(dev, pump_cb, &p));
	uart_irq_rx_enable(dev);
	uart_irq_tx_enable(dev);

	for (int step = 0; step < 32 && pdata->wire_len < sizeof(msg); step++) {
		latched_deliver(parent);
		latched_transmit(parent);
		if (rx_each_step) {
			latched_receive(parent, 'r');
			arrived++;
		}
	}
	latched_deliver(parent);

	uart_irq_tx_disable(dev);
	uart_irq_rx_disable(dev);
	uart_irq_callback_set(dev, NULL);

	zassert_equal(pdata->tx_lost, 0, "TX FIFO overfilled");
	zassert_equal(pdata->rx_lost, 0, "RX FIFO overran: interrupt no longer served");
	zassert_equal(pdata->wire_len, sizeof(msg), "TX stalled after %zu bytes", pdata->wire_len);
	zassert_mem_equal(pdata->wire, msg, sizeof(msg));
	zassert_equal(p.received, arrived);
}

/* uart_irq_tx_ready() must not report the space latched before a fill */
ZTEST(uart_sw_rts_cts_latched, test_no_fill_past_latched_space)
{
	check_pump(false);
}

/* A source left pending on an edge-triggered line never interrupts again */
ZTEST(uart_sw_rts_cts_latched, test_all_sources_served)
{
	check_pump(true);
}

/* Starts from an idle parent and an empty receive buffer, also after a failure */
static void latched_before(void *fixture)
{
	const struct device *dev = DEVICE_DT_GET(DT_NODELABEL(uart_fc_latched));
	const struct device *parent = DEVICE_DT_GET(DT_NODELABEL(latched_parent0));
	struct latched_parent_data *pdata = parent->data;
	uint8_t c;

	ARG_UNUSED(fixture);

	uart_irq_callback_set(dev, NULL);
	uart_irq_tx_disable(dev);
	uart_irq_rx_disable(dev);

	pdata->rx_len = 0;
	pdata->tx_len = 0;
	pdata->tx_lost = 0;
	pdata->rx_lost = 0;
	pdata->wire_len = 0;
	pdata->thre = false;
	pdata->latched = LATCHED_NONE;
	pdata->line = false;
	pdata->edge = false;

	for (int i = 0; i < DT_PROP(DT_NODELABEL(uart_fc_latched), rx_buf_size); i++) {
		if (uart_fifo_read(dev, &c, 1) != 1) {
			break;
		}
	}
}

ZTEST_SUITE(uart_sw_rts_cts_latched, NULL, NULL, latched_before, NULL, NULL);
