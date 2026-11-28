#include "usb_rx.h"

#include <zephyr/drivers/uart.h>
#include <zephyr/usb/usbd.h>
#include <zephyr/usb/usbh.h>
#include <zephyr/ztest.h>

#include "usbh_ch9.h"
#include "usbh_device.h"

USBD_DEVICE_DEFINE(tracker, DEVICE_DT_GET(DT_NODELABEL(simulated_udc)), 0x2fe3, 0x0004);
USBD_CONFIGURATION_DEFINE(tracker_config, 0, 125, NULL);
USBH_CONTROLLER_DEFINE(computer, DEVICE_DT_GET(DT_NODELABEL(simulated_uhc)));
static const struct device *const cdc = DEVICE_DT_GET(DT_NODELABEL(tracker_cdc));

ZTEST(yacht_usb_rx, test_first_command_requires_rx_enable)
{
    zassert_ok(usbh_init(&computer));
    zassert_ok(usbh_enable(&computer));
    zassert_ok(uhc_bus_reset(computer.dev));
    zassert_ok(uhc_bus_resume(computer.dev));
    zassert_ok(uhc_sof_enable(computer.dev));

    zassert_ok(usbd_add_configuration(&tracker, USBD_SPEED_FS, &tracker_config));
    zassert_ok(usbd_register_class(&tracker, "cdc_acm_0", USBD_SPEED_FS, 1));
    zassert_ok(usbd_init(&tracker));
    zassert_ok(usbd_enable(&tracker));
    k_msleep(250);

    struct usb_device *dev = usbh_device_get_any(&computer);
    zassert_not_null(dev);
    zassert_ok(usbh_req_set_cfg(dev, 1));

    const uint8_t command[] = {'T', '\r', '\n'};
    struct uhc_transfer *transfer = usbh_xfer_alloc(dev, 0x01, NULL, NULL);
    zassert_not_null(transfer);
    struct net_buf *payload = usbh_xfer_buf_alloc(dev, sizeof(command));
    zassert_not_null(payload);
    net_buf_add_mem(payload, command, sizeof(command));
    zassert_ok(usbh_xfer_buf_add(dev, transfer, payload));
    zassert_ok(usbh_xfer_enqueue(dev, transfer));

    uint8_t data;
    k_msleep(20);
    zassert_not_equal(uart_poll_in(cdc, &data), 0,
                      "Polling alone should reproduce the missing first command");

    zassert_ok(yacht_usb_rx_start(cdc));
    k_msleep(20);
    for (size_t i = 0; i < sizeof(command); i++) {
        zassert_true(yacht_usb_rx_read(&data), "Byte %zu never reached the application", i);
        zassert_equal(data, command[i]);
    }
    zassert_false(yacht_usb_rx_read(&data));
}

ZTEST_SUITE(yacht_usb_rx, NULL, NULL, NULL, NULL, NULL);
