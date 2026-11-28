#include "usb_rx.h"

#include <zephyr/drivers/uart.h>
#include <zephyr/sys/ring_buffer.h>

RING_BUF_DECLARE(usb_rx, 256);

static void usb_receive(const struct device *dev, void *context)
{
    ARG_UNUSED(context);
    uint8_t data[32];

    if (!uart_irq_update(dev)) {
        return;
    }
    while (uart_irq_rx_ready(dev)) {
        int size = uart_fifo_read(dev, data, sizeof(data));
        if (size <= 0) {
            break;
        }
        ring_buf_put(&usb_rx, data, size);
    }
}

int yacht_usb_rx_start(const struct device *dev)
{
    int err = uart_irq_callback_user_data_set(dev, usb_receive, NULL);
    if (!err) {
        uart_irq_rx_enable(dev);
    }
    return err;
}

bool yacht_usb_rx_read(uint8_t *byte)
{
    return ring_buf_get(&usb_rx, byte, 1) == 1;
}
