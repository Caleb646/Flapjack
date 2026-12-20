#include "drivers/usb/usb.h"

#include "hal.h"
#include "target.h"

#include "drivers/io/gpio.h"

#include "tusb.h"
#include "device/usbd_pvt.h"

#include <string.h>

#define USB_RHPORT 0U   // TinyUSB numbers the STM32 ports FS first

/* ST's STM32 Virtual COM Port IDs, as Betaflight uses: Windows binds its own
 * CDC driver, and ground tools already know them. */
#define USB_VID 0x0483U
#define USB_PID 0x5740U

#define USB_EP_NOTIFY 0x81U
#define USB_EP_OUT    0x02U
#define USB_EP_IN     0x82U

enum { USB_STR_LANG, USB_STR_MANUFACTURER, USB_STR_PRODUCT, USB_STR_SERIAL, USB_STR_CDC };

typedef struct {
    GPIO_TypeDef* pDm;
    GPIO_TypeDef* pDp;
    uint32_t dmPin;
    uint32_t dpPin;
    uint32_t af;
} UsbHardware_t;

// The board's USB port, if it has one.
static UsbHardware_t const s_hardware[] = {
#if BRD_IS_ENABLED(USB)
    {
        .pDm   = USB_DM_GPIO_PORT,
        .pDp   = USB_DP_GPIO_PORT,
        .dmPin = USB_DM_GPIO_PIN,
        .dpPin = USB_DP_GPIO_PIN,
        .af    = USB_AF,
    },
#endif
};

static Usb_t s_usb;

static tusb_desc_device_t const s_deviceDesc = {
    .bLength            = sizeof (tusb_desc_device_t),
    .bDescriptorType    = TUSB_DESC_DEVICE,
    .bcdUSB             = 0x0200U,
    // The CDC descriptor carries an interface association, which needs these.
    .bDeviceClass       = TUSB_CLASS_MISC,
    .bDeviceSubClass    = MISC_SUBCLASS_COMMON,
    .bDeviceProtocol    = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0    = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor           = USB_VID,
    .idProduct          = USB_PID,
    .bcdDevice          = 0x0100U,
    .iManufacturer      = USB_STR_MANUFACTURER,
    .iProduct           = USB_STR_PRODUCT,
    .iSerialNumber      = USB_STR_SERIAL,
    .bNumConfigurations = 1U,
};

#define USB_CONFIG_LEN (TUD_CONFIG_DESC_LEN + TUD_CDC_DESC_LEN)

static uint8_t const s_configDesc[] = {
    TUD_CONFIG_DESCRIPTOR (1, 2, 0, USB_CONFIG_LEN, 0x00, 100),
    TUD_CDC_DESCRIPTOR (0, USB_STR_CDC, USB_EP_NOTIFY, 8, USB_EP_OUT, USB_EP_IN, CFG_TUD_CDC_EP_BUFSIZE),
};

static char const* const s_strings[] = {
    [USB_STR_MANUFACTURER] = "Flapjack",
    [USB_STR_PRODUCT]      = "Flapjack FC",
    [USB_STR_CDC]          = "Flapjack GCS",
};

uint8_t const* tud_descriptor_device_cb (void) {
    return (uint8_t const*)&s_deviceDesc;
}

uint8_t const* tud_descriptor_configuration_cb (uint8_t index) {
    (void)index;
    return s_configDesc;
}

// UTF-16, so each character is two bytes after the 2-byte header.
uint16_t const* tud_descriptor_string_cb (uint8_t index, uint16_t langid) {
    static uint16_t s_desc[1U + 24U];
    (void)langid;

    char serial[25];
    char const* str;
    if (index == USB_STR_LANG) {
        s_desc[1] = 0x0409U;   // English (US)
        s_desc[0] = (uint16_t)((TUSB_DESC_STRING << 8) | 4U);
        return s_desc;
    }
    if (index == USB_STR_SERIAL) {
        // The MCU's 96-bit unique ID, so two boards on one PC get two ports.
        uint32_t const uid[3] = { HAL_GetUIDw0 (), HAL_GetUIDw1 (), HAL_GetUIDw2 () };
        for (uint32_t i = 0U; i < 24U; i++) {
            uint32_t nibble = (uid[i / 8U] >> (28U - 4U * (i % 8U))) & 0xFU;
            serial[i]       = (char)(nibble < 10U ? '0' + nibble : 'A' + nibble - 10U);
        }
        serial[24] = '\0';
        str        = serial;
    } else if (index < sizeof (s_strings) / sizeof (s_strings[0]) && s_strings[index] != NULL) {
        str = s_strings[index];
    } else {
        return NULL;
    }

    uint32_t len = (uint32_t)strlen (str);
    if (len > 24U) {
        len = 24U;
    }
    for (uint32_t i = 0U; i < len; i++) {
        s_desc[1U + i] = (uint16_t)str[i];
    }
    s_desc[0] = (uint16_t)((TUSB_DESC_STRING << 8) | (2U * len + 2U));
    return s_desc;
}

void tud_cdc_rx_cb (uint8_t itf) {
    (void)itf;
    uint8_t bytes[CFG_TUD_CDC_EP_BUFSIZE];
    uint32_t n;
    while ((n = tud_cdc_read (bytes, sizeof (bytes))) > 0U) {
        if (s_usb.rxCallback != NULL) {
            s_usb.rxCallback (s_usb.rxCtx, bytes, n);
        }
    }
}

/*
 * Moves the rings into TinyUSB's CDC buffer, priority ring first, as the UART
 * ISR does, so a frame is never split by text. A closed port's bytes are thrown
 * away. Runs in the USB task: when a write asks for it, when TinyUSB frees
 * room, and when the port opens or closes.
 */
static void Usb_Refill (void* param) {
    (void)param;
    bool const open = tud_cdc_connected ();
    for (;;) {
        uint8_t bytes[CFG_TUD_CDC_EP_BUFSIZE];
        uint32_t room = open ? tud_cdc_write_available () : sizeof (bytes);
        if (room > sizeof (bytes)) {
            room = sizeof (bytes);
        }
        uint32_t n = (uint32_t)RingBuffRead (&s_usb.txPriority, bytes, room);
        n += (uint32_t)RingBuffRead (&s_usb.txBulk, &bytes[n], room - n);
        if (n == 0U) {
            break;
        }
        if (open) {
            (void)tud_cdc_write (bytes, n);
        }
    }
    if (open) {
        (void)tud_cdc_write_flush ();
    }
}

void tud_cdc_tx_complete_cb (uint8_t itf) {
    (void)itf;
    Usb_Refill (NULL);
}

void tud_cdc_line_state_cb (uint8_t itf, bool dtr, bool rts) {
    (void)itf;
    (void)dtr;
    (void)rts;
    Usb_Refill (NULL);
}

#if BRD_IS_ENABLED(USB)
/* Also pended by a write (Usb_WriteRing), with nothing for TinyUSB to do: the
 * deferral is the only safe way to wake its task from inside the writer's lock. */
void OTG_FS_IRQHandler (void) {
    if (s_usb.txRequested) {
        s_usb.txRequested = false;
        usbd_defer_func (Usb_Refill, NULL, true);
    }
    tud_int_handler (USB_RHPORT);
}
#endif

eSTATUS_t UsbPort_Init (UsbPort_t* pOutPort) {

    if (pOutPort == NULL) {
        return eSTATUS_NULL_ARG;
    }
    if (sizeof (s_hardware) == 0U) {
        return eSTATUS_FAILURE;
    }
    UsbHardware_t const* pHw = &s_hardware[0];

    s_usb.rxCallback = pOutPort->cfg.rxCallback;
    s_usb.rxCtx      = pOutPort->cfg.rxCtx;
    if (pOutPort->cfg.pTxBuf != NULL) {
        (void)RingBuffInit (pOutPort->cfg.pTxBuf, pOutPort->cfg.txSize, &s_usb.txBulk);
    }
    if (pOutPort->cfg.pTxPriorityBuf != NULL) {
        (void)RingBuffInit (pOutPort->cfg.pTxPriorityBuf, pOutPort->cfg.txPrioritySize, &s_usb.txPriority);
    }
    pOutPort->pUsb = &s_usb;

    // USB33DEN: the core's 3.3 V transceiver supply, off from reset.
    HAL_PWREx_EnableUSBVoltageDetector ();
    __HAL_RCC_USB2_OTG_FS_CLK_ENABLE ();
    GPIO_ENABLE_CLOCK (pHw->pDm);
    GPIO_ENABLE_CLOCK (pHw->pDp);

    GPIO_InitTypeDef gpio = {
        .Pin       = pHw->dmPin,
        .Mode      = GPIO_MODE_AF_PP,
        .Pull      = GPIO_NOPULL,
        .Speed     = GPIO_SPEED_FREQ_VERY_HIGH,
        .Alternate = pHw->af,
    };
    HAL_GPIO_Init (pHw->pDm, &gpio);
    gpio.Pin = pHw->dpPin;
    HAL_GPIO_Init (pHw->pDp, &gpio);

    // TinyUSB enables the interrupt but leaves its priority alone.
    HAL_NVIC_SetPriority (OTG_FS_IRQn, pOutPort->cfg.irqPriority, 0U);
    return eSTATUS_SUCCESS;
}

static eSTATUS_t Usb_WriteRing (RingBuff* pRing, uint8_t const* pData, uint32_t size) {
    if (!tud_cdc_connected ()) {
        return eSTATUS_SUCCESS;
    }
    // A ring that was never given storage is invalid, and RingBuffGetFree reads 0.
    if (RingBuffGetFree (pRing) < size) {
        return eSTATUS_FAILURE;
    }
    (void)RingBuffWrite (pRing, pData, size);
    s_usb.txRequested = true;
    NVIC_SetPendingIRQ (OTG_FS_IRQn);
    return eSTATUS_SUCCESS;
}

eSTATUS_t UsbPort_Write (UsbPort_t* pPort, uint8_t const* pData, uint32_t size) {
    return Usb_WriteRing (&pPort->pUsb->txBulk, pData, size);
}

uint32_t UsbPort_TxFree (UsbPort_t* pPort) {
    return tud_cdc_connected () ? (uint32_t)RingBuffGetFree (&pPort->pUsb->txBulk) : UINT32_MAX;
}

eSTATUS_t UsbPort_WritePriority (UsbPort_t* pPort, uint8_t const* pData, uint32_t size) {
    return Usb_WriteRing (&pPort->pUsb->txPriority, pData, size);
}

eSTATUS_t Usb_Start (void) {
    tusb_rhport_init_t const init = { .role = TUSB_ROLE_DEVICE, .speed = TUSB_SPEED_FULL };
    return tud_rhport_init (USB_RHPORT, &init) ? eSTATUS_SUCCESS : eSTATUS_FAILURE;
}

void Usb_Update (void) {
    tud_task ();
}
