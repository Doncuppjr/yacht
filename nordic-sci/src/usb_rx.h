#ifndef YACHT_USB_RX_H
#define YACHT_USB_RX_H

#include <stdbool.h>
#include <stdint.h>

struct device;

int yacht_usb_rx_start(const struct device *dev);
bool yacht_usb_rx_read(uint8_t *byte);

#endif
