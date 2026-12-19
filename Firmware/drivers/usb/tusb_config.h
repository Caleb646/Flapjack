#ifndef DRIVERS_USB_TUSB_CONFIG_H
#define DRIVERS_USB_TUSB_CONFIG_H

/* TinyUSB's build configuration (Vendor/tinyusb), included by name from its
 * sources. One CDC interface, full speed, on OTG FS. */

#define CFG_TUSB_MCU           OPT_MCU_STM32H7
#define CFG_TUSB_OS            OPT_OS_FREERTOS
#define CFG_TUSB_DEBUG         0

#define CFG_TUD_ENABLED        1
#define CFG_TUD_MAX_SPEED      OPT_MODE_FULL_SPEED
#define CFG_TUD_ENDPOINT0_SIZE 64

#define CFG_TUD_CDC            1
#define CFG_TUD_CDC_EP_BUFSIZE 64
/* The gcs keeps its own rings and refills this from them, frames first, so it
 * only needs to cover a few packets. */
#define CFG_TUD_CDC_TX_BUFSIZE 512
#define CFG_TUD_CDC_RX_BUFSIZE 256

#endif // DRIVERS_USB_TUSB_CONFIG_H
