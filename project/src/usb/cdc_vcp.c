#include "cdc_vcp.h"
#include "at32f435_437_usb.h"
#include "at32f435_437_gpio.h"
#include "at32f435_437_misc.h"
#include "wk_system.h"
#include <string.h>

#define CDC_RX_RING_SIZE        4096U
#define CDC_FS_PACKET_SIZE      64U
#define CDC_TX_TIMEOUT_MS       100U
#define CDC_VID                 0x2CA3U
#define CDC_PID                 0xF002U

#define PKTSTS_OUT_DATA         0x2U
#define PKTSTS_OUT_COMPLETE     0x3U
#define PKTSTS_SETUP_DONE       0x4U
#define PKTSTS_SETUP            0x6U

#define REQ_SET_ADDRESS         0x05U
#define REQ_GET_DESCRIPTOR      0x06U
#define REQ_SET_CONFIGURATION   0x09U
#define REQ_SET_INTERFACE       0x0BU
#define CDC_SET_LINE_CODING     0x20U
#define CDC_GET_LINE_CODING     0x21U
#define CDC_SET_CONTROL_LINE    0x22U

#define DESC_DEVICE             0x01U
#define DESC_CONFIGURATION      0x02U
#define DESC_STRING             0x03U

#define EP0_IN                  0x80U
#define CDC_EP_CMD              0x82U
#define CDC_EP_IN               0x81U
#define CDC_EP_OUT              0x01U

typedef struct {
    uint8_t bmRequestType;
    uint8_t bRequest;
    uint16_t wValue;
    uint16_t wIndex;
    uint16_t wLength;
} T_Setup;

static const uint8_t s_deviceDesc[] = {
    0x12, 0x01, 0x00, 0x02, 0x02, 0x02, 0x00, 0x40,
    (uint8_t)CDC_VID, (uint8_t)(CDC_VID >> 8),
    (uint8_t)CDC_PID, (uint8_t)(CDC_PID >> 8),
    0x00, 0x02, 0x01, 0x02, 0x03, 0x01
};

static const uint8_t s_configDesc[] = {
    0x09, 0x02, 0x43, 0x00, 0x02, 0x01, 0x00, 0xC0, 0x32,
    0x09, 0x04, 0x00, 0x00, 0x01, 0x02, 0x02, 0x01, 0x00,
    0x05, 0x24, 0x00, 0x10, 0x01,
    0x05, 0x24, 0x01, 0x00, 0x01,
    0x04, 0x24, 0x02, 0x02,
    0x05, 0x24, 0x06, 0x00, 0x01,
    0x07, 0x05, CDC_EP_CMD, 0x03, 0x08, 0x00, 0x10,
    0x09, 0x04, 0x01, 0x00, 0x02, 0x0A, 0x00, 0x00, 0x00,
    0x07, 0x05, CDC_EP_OUT, 0x02, 0x40, 0x00, 0x00,
    0x07, 0x05, CDC_EP_IN, 0x02, 0x40, 0x00, 0x00
};

static const uint8_t s_langDesc[] = {0x04, 0x03, 0x09, 0x04};
static const uint8_t s_mfgDesc[] = {
    8, 0x03, 'D', 0, 'J', 0, 'I', 0
};
static const uint8_t s_productDesc[] = {
    20, 0x03, 'P', 0, 'S', 0, 'D', 0, 'K', 0, ' ', 0, 'V', 0, 'C', 0, 'O', 0, 'M', 0
};
static const uint8_t s_serialDesc[] = {
    26, 0x03,
    'C', 0, 'H', 0, '4', 0, 'P', 0, 'S', 0, 'D', 0,
    'K', 0, '0', 0, '0', 0, '0', 0, '1', 0
};

static uint8_t s_rxPacket[CDC_FS_PACKET_SIZE];
static uint8_t s_txPacket[CDC_FS_PACKET_SIZE];
static uint8_t s_ep0Buf[CDC_FS_PACKET_SIZE];
static uint8_t s_rxRing[CDC_RX_RING_SIZE];
static volatile uint16_t s_rxHead;
static volatile uint16_t s_rxTail;

static uint8_t s_lineCoding[7] = {0x00, 0x08, 0x07, 0x00, 0x00, 0x00, 0x08};
static uint8_t s_address;
static uint8_t s_configured;
static uint8_t s_txBusy;
static const uint8_t *s_ep0Data;
static uint16_t s_ep0Remain;
static uint16_t s_ep0OutExpect;
static uint8_t s_ep0StatusOut;

static void Ep0Send(const uint8_t *data, uint16_t len, uint16_t requested);
static void Ep0ReceiveSetup(void);
static void Ep0ArmOut(uint16_t size);
static void BulkOutReceive(void);
static void OpenEndpoints(void);
static void StallEp0(void);

static uint16_t RingCount(void)
{
    return (uint16_t)((s_rxHead + CDC_RX_RING_SIZE - s_rxTail) % CDC_RX_RING_SIZE);
}

static void RingPut(const uint8_t *buf, uint32_t len)
{
    uint32_t i;

    for (i = 0U; i < len; i++) {
        uint16_t next = (uint16_t)((s_rxHead + 1U) % CDC_RX_RING_SIZE);
        if (next == s_rxTail) {
            break;
        }
        s_rxRing[s_rxHead] = buf[i];
        s_rxHead = next;
    }
}

static void Ep0ArmOut(uint16_t size)
{
    if (size == 0U) {
        size = CDC_FS_PACKET_SIZE;
    }
    USB_OUTEPT(OTG1_GLOBAL, 0)->doeptsiz = 0;
    USB_OUTEPT(OTG1_GLOBAL, 0)->doeptsiz_bit.pktcnt = 1;
    USB_OUTEPT(OTG1_GLOBAL, 0)->doeptsiz_bit.xfersize = size;
    USB_OUTEPT(OTG1_GLOBAL, 0)->doepctl_bit.cnak = TRUE;
    USB_OUTEPT(OTG1_GLOBAL, 0)->doepctl_bit.eptena = TRUE;
}

static void Ep0ReceiveSetup(void)
{
    s_ep0OutExpect = 0U;
    s_ep0StatusOut = 0U;
    USB_OUTEPT(OTG1_GLOBAL, 0)->doeptsiz = 0;
    USB_OUTEPT(OTG1_GLOBAL, 0)->doeptsiz_bit.pktcnt = 1;
    USB_OUTEPT(OTG1_GLOBAL, 0)->doeptsiz_bit.xfersize = 24;
    USB_OUTEPT(OTG1_GLOBAL, 0)->doeptsiz_bit.rxdpid_setupcnt = 3;
    USB_OUTEPT(OTG1_GLOBAL, 0)->doepctl_bit.cnak = TRUE;
    USB_OUTEPT(OTG1_GLOBAL, 0)->doepctl_bit.eptena = TRUE;
}

static void Ep0Send(const uint8_t *data, uint16_t len, uint16_t requested)
{
    if (len > requested) {
        len = requested;
    }
    s_ep0Data = data;
    s_ep0Remain = len;
    s_ep0StatusOut = (len > 0U) ? 1U : 0U;
    if (s_ep0Remain == 0U) {
        USB_INEPT(OTG1_GLOBAL, 0)->dieptsiz_bit.pktcnt = 1;
        USB_INEPT(OTG1_GLOBAL, 0)->dieptsiz_bit.xfersize = 0;
        USB_INEPT(OTG1_GLOBAL, 0)->diepctl_bit.cnak = TRUE;
        USB_INEPT(OTG1_GLOBAL, 0)->diepctl_bit.eptena = TRUE;
        return;
    }
    {
        uint16_t chunk = s_ep0Remain;

        if (chunk > CDC_FS_PACKET_SIZE) {
            chunk = CDC_FS_PACKET_SIZE;
        }
        memcpy(s_ep0Buf, s_ep0Data, chunk);
        USB_INEPT(OTG1_GLOBAL, 0)->dieptsiz_bit.pktcnt = 1;
        USB_INEPT(OTG1_GLOBAL, 0)->dieptsiz_bit.xfersize = chunk;
        USB_INEPT(OTG1_GLOBAL, 0)->diepctl_bit.cnak = TRUE;
        USB_INEPT(OTG1_GLOBAL, 0)->diepctl_bit.eptena = TRUE;
        usb_write_packet(OTG1_GLOBAL, s_ep0Buf, 0, chunk);
        s_ep0Data += chunk;
        s_ep0Remain = (uint16_t)(s_ep0Remain - chunk);
    }
}

static void Ep0Continue(void)
{
    uint16_t chunk;

    if (s_ep0Remain == 0U) {
        return;
    }
    chunk = s_ep0Remain;
    if (chunk > CDC_FS_PACKET_SIZE) {
        chunk = CDC_FS_PACKET_SIZE;
    }
    memcpy(s_ep0Buf, s_ep0Data, chunk);
    USB_INEPT(OTG1_GLOBAL, 0)->dieptsiz_bit.pktcnt = 1;
    USB_INEPT(OTG1_GLOBAL, 0)->dieptsiz_bit.xfersize = chunk;
    USB_INEPT(OTG1_GLOBAL, 0)->diepctl_bit.cnak = TRUE;
    USB_INEPT(OTG1_GLOBAL, 0)->diepctl_bit.eptena = TRUE;
    usb_write_packet(OTG1_GLOBAL, s_ep0Buf, 0, chunk);
    s_ep0Data += chunk;
    s_ep0Remain = (uint16_t)(s_ep0Remain - chunk);
}

static void BulkOutReceive(void)
{
    USB_OUTEPT(OTG1_GLOBAL, 1)->doeptsiz_bit.pktcnt = 1;
    USB_OUTEPT(OTG1_GLOBAL, 1)->doeptsiz_bit.xfersize = CDC_FS_PACKET_SIZE;
    USB_OUTEPT(OTG1_GLOBAL, 1)->doepctl_bit.cnak = TRUE;
    USB_OUTEPT(OTG1_GLOBAL, 1)->doepctl_bit.eptena = TRUE;
}

static void StallEp0(void)
{
    usb_ept_info info;

    memset(&info, 0, sizeof(info));
    info.trans_type = EPT_CONTROL_TYPE;
    info.inout = EPT_DIR_IN;
    usb_ept_stall(OTG1_GLOBAL, &info);
    info.inout = EPT_DIR_OUT;
    usb_ept_stall(OTG1_GLOBAL, &info);
}

static void OpenEndpoints(void)
{
    usb_ept_info info;

    memset(&info, 0, sizeof(info));
    info.eptn = 0;
    info.maxpacket = CDC_FS_PACKET_SIZE;
    info.trans_type = EPT_CONTROL_TYPE;
    info.inout = EPT_DIR_IN;
    usb_ept_open(OTG1_GLOBAL, &info);
    info.inout = EPT_DIR_OUT;
    usb_ept_open(OTG1_GLOBAL, &info);

    info.eptn = 1;
    info.trans_type = EPT_BULK_TYPE;
    info.inout = EPT_DIR_IN;
    usb_ept_open(OTG1_GLOBAL, &info);
    info.inout = EPT_DIR_OUT;
    usb_ept_open(OTG1_GLOBAL, &info);

    info.eptn = 2;
    info.maxpacket = 8;
    info.trans_type = EPT_INT_TYPE;
    info.inout = EPT_DIR_IN;
    usb_ept_open(OTG1_GLOBAL, &info);

    OTG_DEVICE(OTG1_GLOBAL)->diepmsk_bit.xfercmsk = TRUE;
    OTG_DEVICE(OTG1_GLOBAL)->doepmsk_bit.xfercmsk = TRUE;
    OTG_DEVICE(OTG1_GLOBAL)->doepmsk_bit.setupmsk = TRUE;
}

static void HandleSetup(const T_Setup *setup)
{
    const uint8_t *desc = NULL;
    uint16_t descLen = 0U;

    if ((setup->bmRequestType & 0x60U) == 0x20U) {
        if (setup->bRequest == CDC_SET_LINE_CODING) {
            s_ep0OutExpect = setup->wLength;
            if (s_ep0OutExpect > sizeof(s_lineCoding)) {
                s_ep0OutExpect = (uint16_t)sizeof(s_lineCoding);
            }
            Ep0ArmOut(s_ep0OutExpect);
            return;
        }
        if (setup->bRequest == CDC_GET_LINE_CODING) {
            Ep0Send(s_lineCoding, sizeof(s_lineCoding), setup->wLength);
            return;
        }
        Ep0Send(NULL, 0U, setup->wLength);
        return;
    }

    switch (setup->bRequest) {
        case REQ_SET_ADDRESS:
            s_address = (uint8_t)(setup->wValue & 0x7FU);
            Ep0Send(NULL, 0U, setup->wLength);
            break;
        case REQ_GET_DESCRIPTOR:
            if ((setup->wValue >> 8) == DESC_DEVICE) {
                desc = s_deviceDesc;
                descLen = sizeof(s_deviceDesc);
            } else if ((setup->wValue >> 8) == DESC_CONFIGURATION) {
                desc = s_configDesc;
                descLen = sizeof(s_configDesc);
            } else if ((setup->wValue >> 8) == DESC_STRING) {
                switch (setup->wValue & 0xFFU) {
                    case 0: desc = s_langDesc; descLen = sizeof(s_langDesc); break;
                    case 1: desc = s_mfgDesc; descLen = sizeof(s_mfgDesc); break;
                    case 2: desc = s_productDesc; descLen = sizeof(s_productDesc); break;
                    default: desc = s_serialDesc; descLen = sizeof(s_serialDesc); break;
                }
            }
            if (desc == NULL) {
                StallEp0();
            } else {
                Ep0Send(desc, descLen, setup->wLength);
            }
            break;
        case REQ_SET_CONFIGURATION:
            s_configured = (setup->wValue != 0U) ? 1U : 0U;
            if (s_configured != 0U) {
                BulkOutReceive();
            }
            Ep0Send(NULL, 0U, setup->wLength);
            break;
        case REQ_SET_INTERFACE:
            Ep0Send(NULL, 0U, setup->wLength);
            break;
        default:
            StallEp0();
            break;
    }
}

static void HandleRx(void)
{
    uint32_t status = OTG1_GLOBAL->grxstsp;
    uint8_t ep = (uint8_t)(status & USB_OTG_GRXSTSP_EPTNUM);
    uint16_t count = (uint16_t)((status & USB_OTG_GRXSTSP_BCNT) >> 4);
    uint8_t pktsts = (uint8_t)((status & USB_OTG_GRXSTSP_PKTSTS) >> 17);

    if (pktsts == PKTSTS_SETUP) {
        T_Setup setup;
        usb_read_packet(OTG1_GLOBAL, (uint8_t *)&setup, 0, 8);
        HandleSetup(&setup);
        return;
    }
    if (pktsts == PKTSTS_OUT_DATA) {
        if (count > CDC_FS_PACKET_SIZE) {
            count = CDC_FS_PACKET_SIZE;
        }
        if (ep == 0U) {
            if ((s_ep0OutExpect > 0U) && (count > 0U)) {
                if (count > sizeof(s_lineCoding)) {
                    count = (uint16_t)sizeof(s_lineCoding);
                }
                usb_read_packet(OTG1_GLOBAL, s_lineCoding, 0, count);
                s_ep0OutExpect = 0U;
                Ep0Send(NULL, 0U, 0U);
            } else {
                if (count > 0U) {
                    usb_read_packet(OTG1_GLOBAL, s_ep0Buf, 0, count);
                }
                Ep0ReceiveSetup();
            }
        } else if (ep == 1U) {
            usb_read_packet(OTG1_GLOBAL, s_rxPacket, 0, count);
            RingPut(s_rxPacket, count);
        }
        return;
    }
    if ((pktsts == PKTSTS_OUT_COMPLETE) && (ep == 1U)) {
        BulkOutReceive();
    }
}

static void HandleIn(uint32_t ep)
{
    uint32_t flag = usb_ept_in_interrupt(OTG1_GLOBAL, ep);

    if ((flag & USB_OTG_DIEPINT_XFERC_FLAG) == 0U) {
        return;
    }
    usb_ept_in_clear(OTG1_GLOBAL, ep, USB_OTG_DIEPINT_XFERC_FLAG);
    if (ep == 0U) {
        if (s_ep0Remain != 0U) {
            Ep0Continue();
        } else if (s_ep0StatusOut != 0U) {
            s_ep0StatusOut = 0U;
            Ep0ArmOut(CDC_FS_PACKET_SIZE);
        } else {
            if (s_address != 0U) {
                usb_set_address(OTG1_GLOBAL, s_address);
            }
            Ep0ReceiveSetup();
        }
    } else if (ep == 1U) {
        s_txBusy = 0U;
    }
}

void CdcVcp_IrqHandler(void)
{
    uint32_t flag = usb_global_get_all_interrupt(OTG1_GLOBAL);

    if ((flag & USB_OTG_USBRST_FLAG) != 0U) {
        s_configured = 0U;
        s_txBusy = 0U;
        s_address = 0U;
        usb_set_address(OTG1_GLOBAL, 0);
        OpenEndpoints();
        usb_flush_tx_fifo(OTG1_GLOBAL, 16);
        usb_flush_rx_fifo(OTG1_GLOBAL);
        usb_global_clear_interrupt(OTG1_GLOBAL, USB_OTG_USBRST_FLAG);
    }
    if ((flag & USB_OTG_ENUMDONE_FLAG) != 0U) {
        USB_INEPT(OTG1_GLOBAL, 0)->diepctl_bit.mps = USB_EPT0_MPS_64;
        USB_OUTEPT(OTG1_GLOBAL, 0)->doepctl_bit.mps = USB_EPT0_MPS_64;
        Ep0ReceiveSetup();
        usb_global_clear_interrupt(OTG1_GLOBAL, USB_OTG_ENUMDONE_FLAG);
    }
    if ((flag & USB_OTG_RXFLVL_FLAG) != 0U) {
        usb_global_interrupt_enable(OTG1_GLOBAL, (uint16_t)USB_OTG_RXFLVL_INT, FALSE);
        HandleRx();
        usb_global_interrupt_enable(OTG1_GLOBAL, (uint16_t)USB_OTG_RXFLVL_INT, TRUE);
    }
    if ((flag & USB_OTG_IEPT_FLAG) != 0U) {
        uint32_t eps = usb_get_all_in_interrupt(OTG1_GLOBAL);
        uint32_t ep;
        for (ep = 0U; ep < 4U; ep++) {
            if ((eps & (1UL << ep)) != 0U) {
                HandleIn(ep);
            }
        }
    }
    if ((flag & USB_OTG_OEPT_FLAG) != 0U) {
        uint32_t eps = usb_get_all_out_interrupt(OTG1_GLOBAL);
        uint32_t ep;
        for (ep = 0U; ep < 4U; ep++) {
            if ((eps & (1UL << ep)) != 0U) {
                usb_ept_out_clear(OTG1_GLOBAL, ep, usb_ept_out_interrupt(OTG1_GLOBAL, ep));
            }
        }
    }
    if ((flag & USB_OTG_SOF_FLAG) != 0U) {
        usb_global_clear_interrupt(OTG1_GLOBAL, USB_OTG_SOF_FLAG);
    }
    if ((flag & USB_OTG_USBSUSP_FLAG) != 0U) {
        s_configured = 0U;
        usb_global_clear_interrupt(OTG1_GLOBAL, USB_OTG_USBSUSP_FLAG);
    }
    if ((flag & USB_OTG_WKUP_FLAG) != 0U) {
        usb_global_clear_interrupt(OTG1_GLOBAL, USB_OTG_WKUP_FLAG);
    }
}

uint8_t CdcVcp_Init(void)
{
    gpio_init_type gpio;

    gpio_default_para_init(&gpio);
    gpio.gpio_drive_strength = GPIO_DRIVE_STRENGTH_STRONGER;
    gpio.gpio_out_type = GPIO_OUTPUT_PUSH_PULL;
    gpio.gpio_mode = GPIO_MODE_MUX;
    gpio.gpio_pins = GPIO_PINS_11 | GPIO_PINS_12;
    gpio.gpio_pull = GPIO_PULL_NONE;
    gpio_pin_mux_config(GPIOA, GPIO_PINS_SOURCE11, GPIO_MUX_10);
    gpio_pin_mux_config(GPIOA, GPIO_PINS_SOURCE12, GPIO_MUX_10);
    gpio_init(GPIOA, &gpio);

    usb_global_init(OTG1_GLOBAL);
    OTG1_GLOBAL->gccfg_bit.vbusig = TRUE;
    OTG1_GLOBAL->gccfg_bit.sofouten = TRUE;
    usb_global_set_mode(OTG1_GLOBAL, OTG_DEVICE_MODE);
    wk_delay_ms(25);
    OTG_DEVICE(OTG1_GLOBAL)->dcfg_bit.devspd = 3;
    OTG_DEVICE(OTG1_GLOBAL)->dcfg_bit.nzstsouthshk = TRUE;

    usb_set_rx_fifo(OTG1_GLOBAL, 128);
    usb_set_tx_fifo(OTG1_GLOBAL, 0, 64);
    usb_set_tx_fifo(OTG1_GLOBAL, 1, 128);
    usb_flush_tx_fifo(OTG1_GLOBAL, 16);
    usb_flush_rx_fifo(OTG1_GLOBAL);

    OTG_DEVICE(OTG1_GLOBAL)->dctl_bit.sftdiscon = TRUE;
    OpenEndpoints();
    usb_global_interrupt_enable(OTG1_GLOBAL, (uint16_t)(USB_OTG_USBRST_INT | USB_OTG_ENUMDONE_INT |
        USB_OTG_RXFLVL_INT | USB_OTG_IEPT_INT | USB_OTG_OEPT_INT | USB_OTG_SOF_INT |
        USB_OTG_USBSUSP_INT | USB_OTG_WKUP_INT), TRUE);
    usb_interrupt_enable(OTG1_GLOBAL);
    nvic_irq_enable(OTGFS1_IRQn, 6, 0);
    usb_connect(OTG1_GLOBAL);
    return 1U;
}

uint8_t CdcVcp_IsConfigured(void)
{
    return s_configured;
}

uint32_t CdcVcp_Read(uint8_t *buf, uint32_t len)
{
    uint32_t count = 0U;
    uint32_t primask;

    primask = __get_PRIMASK();
    __disable_irq();
    while ((count < len) && (RingCount() > 0U)) {
        buf[count] = s_rxRing[s_rxTail];
        s_rxTail = (uint16_t)((s_rxTail + 1U) % CDC_RX_RING_SIZE);
        count++;
    }
    if (primask == 0U) {
        __enable_irq();
    }
    return count;
}

uint32_t CdcVcp_Write(const uint8_t *buf, uint32_t len)
{
    uint32_t offset = 0U;

    if (s_configured == 0U) {
        return 0U;
    }
    while (offset < len) {
        uint32_t chunk = len - offset;
        uint32_t start = wk_timebase_get();

        if (chunk > CDC_FS_PACKET_SIZE) {
            chunk = CDC_FS_PACKET_SIZE;
        }
        while (s_txBusy != 0U) {
            if ((wk_timebase_get() - start) > CDC_TX_TIMEOUT_MS) {
                return offset;
            }
        }
        memcpy(s_txPacket, &buf[offset], chunk);
        s_txBusy = 1U;
        USB_INEPT(OTG1_GLOBAL, 1)->dieptsiz_bit.pktcnt = 1;
        USB_INEPT(OTG1_GLOBAL, 1)->dieptsiz_bit.xfersize = chunk;
        USB_INEPT(OTG1_GLOBAL, 1)->diepctl_bit.cnak = TRUE;
        USB_INEPT(OTG1_GLOBAL, 1)->diepctl_bit.eptena = TRUE;
        usb_write_packet(OTG1_GLOBAL, s_txPacket, 1, (uint16_t)chunk);
        offset += chunk;
    }
    return offset;
}
