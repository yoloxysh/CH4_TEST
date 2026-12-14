#include "cdc_vcp.h"
#include "at32f435_437_usb.h"
#include "at32f435_437_gpio.h"
#include "at32f435_437_misc.h"
#include "wk_system.h"
#include "at32f435_437_crm.h"
#include "at32f435_437_acc.h"
#include <stdio.h>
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

#define REQ_GET_STATUS          0x00U
#define REQ_SET_ADDRESS         0x05U
#define REQ_GET_DESCRIPTOR      0x06U
#define REQ_GET_CONFIGURATION   0x08U
#define REQ_SET_CONFIGURATION   0x09U
#define REQ_GET_INTERFACE       0x0AU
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
    24, 0x03,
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
static uint8_t s_addressStatusPending, s_waitingForAddressedSetup;
static volatile uint32_t s_addressRequests, s_addressStatusDone, s_addressFollowups;
static volatile uint8_t s_lastAddress;
static volatile uint8_t s_configured;
static volatile uint16_t s_resetCount;
static volatile uint16_t s_enumCount;
static volatile uint16_t s_setupCount;
static T_Setup s_pendingSetup;
static uint8_t s_setupBuffered;
static volatile uint32_t s_setupPackets, s_setupIrqs;
static volatile uint32_t s_rxStatusCount;
static volatile uint32_t s_lastRxStatus;

typedef struct {
    uint32_t event;
    uint32_t rx_irq;
    uint32_t rx_words;
    uint32_t out_ctl;
    uint32_t out_size;
} T_Ep0Snapshot;

static volatile T_Ep0Snapshot s_afterReset, s_afterEnum;
static volatile uint32_t s_sofCount;
static volatile uint32_t s_bulkRxBytes, s_bulkRxDropped, s_lastBulkRxMs;
static volatile uint32_t s_bulkTxDone, s_bulkTxTimeout, s_lastBulkTxMs;
static volatile uint32_t s_lastResetMs, s_lastEnumMs, s_suspendCount, s_lastSuspendMs;

static void CaptureEp0(volatile T_Ep0Snapshot *snap, uint32_t event)
{
    snap->event = event;
    snap->rx_irq = (OTG2_GLOBAL->gintmsk & USB_OTG_RXFLVL_INT) != 0U;
    snap->rx_words = OTG2_GLOBAL->grxfsiz;
    snap->out_ctl = USB_OUTEPT(OTG2_GLOBAL, 0)->doepctl;
    snap->out_size = USB_OUTEPT(OTG2_GLOBAL, 0)->doeptsiz;
}
static volatile uint8_t s_lastRequestType;
static volatile uint8_t s_lastRequest;
static volatile uint8_t s_txBusy;
static volatile uint8_t s_txLength, s_txNeedsZlp;
static volatile uint8_t s_writerActive;
static volatile uint32_t s_txCompletedBytes, s_zlpDone;
static volatile uint32_t s_requestedBytes, s_queuedBytes, s_shortWrites, s_readBytes;
static volatile uint32_t s_lastWriteLen, s_lastQueuedLen, s_lastReadLen;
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
            s_bulkRxDropped += len - i;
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
    USB_OUTEPT(OTG2_GLOBAL, 0)->doeptsiz = 0;
    USB_OUTEPT(OTG2_GLOBAL, 0)->doeptsiz_bit.pktcnt = 1;
    USB_OUTEPT(OTG2_GLOBAL, 0)->doeptsiz_bit.xfersize = size;
    USB_OUTEPT(OTG2_GLOBAL, 0)->doepctl_bit.cnak = TRUE;
    USB_OUTEPT(OTG2_GLOBAL, 0)->doepctl_bit.eptena = TRUE;
}

static void Ep0ReceiveSetup(void)
{
    s_ep0OutExpect = 0U;
    s_ep0StatusOut = 0U;
    USB_OUTEPT(OTG2_GLOBAL, 0)->doeptsiz = 0;
    USB_OUTEPT(OTG2_GLOBAL, 0)->doeptsiz_bit.pktcnt = 1;
    USB_OUTEPT(OTG2_GLOBAL, 0)->doeptsiz_bit.xfersize = 24;
    USB_OUTEPT(OTG2_GLOBAL, 0)->doeptsiz_bit.rxdpid_setupcnt = 3;
    USB_OUTEPT(OTG2_GLOBAL, 0)->doepctl_bit.cnak = TRUE;
    USB_OUTEPT(OTG2_GLOBAL, 0)->doepctl_bit.eptena = TRUE;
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
        USB_INEPT(OTG2_GLOBAL, 0)->dieptsiz_bit.pktcnt = 1;
        USB_INEPT(OTG2_GLOBAL, 0)->dieptsiz_bit.xfersize = 0;
        USB_INEPT(OTG2_GLOBAL, 0)->diepctl_bit.cnak = TRUE;
        USB_INEPT(OTG2_GLOBAL, 0)->diepctl_bit.eptena = TRUE;
        return;
    }
    {
        uint16_t chunk = s_ep0Remain;

        if (chunk > CDC_FS_PACKET_SIZE) {
            chunk = CDC_FS_PACKET_SIZE;
        }
        memcpy(s_ep0Buf, s_ep0Data, chunk);
        USB_INEPT(OTG2_GLOBAL, 0)->dieptsiz_bit.pktcnt = 1;
        USB_INEPT(OTG2_GLOBAL, 0)->dieptsiz_bit.xfersize = chunk;
        USB_INEPT(OTG2_GLOBAL, 0)->diepctl_bit.cnak = TRUE;
        USB_INEPT(OTG2_GLOBAL, 0)->diepctl_bit.eptena = TRUE;
        usb_write_packet(OTG2_GLOBAL, s_ep0Buf, 0, chunk);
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
    USB_INEPT(OTG2_GLOBAL, 0)->dieptsiz_bit.pktcnt = 1;
    USB_INEPT(OTG2_GLOBAL, 0)->dieptsiz_bit.xfersize = chunk;
    USB_INEPT(OTG2_GLOBAL, 0)->diepctl_bit.cnak = TRUE;
    USB_INEPT(OTG2_GLOBAL, 0)->diepctl_bit.eptena = TRUE;
    usb_write_packet(OTG2_GLOBAL, s_ep0Buf, 0, chunk);
    s_ep0Data += chunk;
    s_ep0Remain = (uint16_t)(s_ep0Remain - chunk);
}

static void BulkOutReceive(void)
{
    USB_OUTEPT(OTG2_GLOBAL, 1)->doeptsiz_bit.pktcnt = 1;
    USB_OUTEPT(OTG2_GLOBAL, 1)->doeptsiz_bit.xfersize = CDC_FS_PACKET_SIZE;
    USB_OUTEPT(OTG2_GLOBAL, 1)->doepctl_bit.cnak = TRUE;
    USB_OUTEPT(OTG2_GLOBAL, 1)->doepctl_bit.eptena = TRUE;
}

static void StallEp0(void)
{
    usb_ept_info info;

    memset(&info, 0, sizeof(info));
    info.trans_type = EPT_CONTROL_TYPE;
    info.inout = EPT_DIR_IN;
    usb_ept_stall(OTG2_GLOBAL, &info);
    info.inout = EPT_DIR_OUT;
    usb_ept_stall(OTG2_GLOBAL, &info);
}

static void OpenEndpoints(void)
{
    usb_ept_info info;

    memset(&info, 0, sizeof(info));
    info.eptn = 0;
    info.maxpacket = CDC_FS_PACKET_SIZE;
    info.trans_type = EPT_CONTROL_TYPE;
    info.inout = EPT_DIR_IN;
    usb_ept_open(OTG2_GLOBAL, &info);
    info.inout = EPT_DIR_OUT;
    usb_ept_open(OTG2_GLOBAL, &info);

    info.eptn = 1;
    info.trans_type = EPT_BULK_TYPE;
    info.inout = EPT_DIR_IN;
    usb_ept_open(OTG2_GLOBAL, &info);
    info.inout = EPT_DIR_OUT;
    usb_ept_open(OTG2_GLOBAL, &info);

    info.eptn = 2;
    info.maxpacket = 8;
    info.trans_type = EPT_INT_TYPE;
    info.inout = EPT_DIR_IN;
    usb_ept_open(OTG2_GLOBAL, &info);

    OTG_DEVICE(OTG2_GLOBAL)->diepmsk_bit.xfercmsk = TRUE;
    OTG_DEVICE(OTG2_GLOBAL)->doepmsk_bit.xfercmsk = TRUE;
    OTG_DEVICE(OTG2_GLOBAL)->doepmsk_bit.setupmsk = TRUE;
}

static void HandleSetup(const T_Setup *setup)
{
    const uint8_t *desc = NULL;
    uint16_t descLen = 0U;

    if (s_waitingForAddressedSetup) {
        ++s_addressFollowups;
        s_waitingForAddressedSetup = 0U;
    }
    s_addressStatusPending = 0U;
    s_setupCount++;
    s_lastRequestType = setup->bmRequestType;
    s_lastRequest = setup->bRequest;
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
        case REQ_GET_STATUS: {
            uint8_t status[2] = {0, 0};
            if ((setup->bmRequestType & 0x1FU) == 0U) {
                status[0] = 0x01U;
            }
            Ep0Send(status, sizeof(status), setup->wLength);
            break;
        }
        case REQ_SET_ADDRESS:
            if (setup->bmRequestType != 0U || setup->wIndex != 0U ||
                setup->wLength != 0U || setup->wValue > 127U) {
                StallEp0();
                break;
            }
            s_lastAddress = (uint8_t)setup->wValue;
            usb_set_address(OTG2_GLOBAL, s_lastAddress);
            ++s_addressRequests;
            s_addressStatusPending = 1U;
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
        case REQ_GET_CONFIGURATION: {
            uint8_t value = s_configured ? 1U : 0U;
            Ep0Send(&value, 1U, setup->wLength);
            break;
        }
        case REQ_GET_INTERFACE: {
            uint8_t value = 0U;
            Ep0Send(&value, 1U, setup->wLength);
            break;
        }
        case REQ_SET_CONFIGURATION:
            s_configured = (setup->wValue != 0U) ? 1U : 0U;
            if (!s_configured) {
                s_txBusy = 0U;
                s_txNeedsZlp = 0U;
            }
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
    uint32_t status = OTG2_GLOBAL->grxstsp;
    uint8_t ep = (uint8_t)(status & USB_OTG_GRXSTSP_EPTNUM);
    uint16_t count = (uint16_t)((status & USB_OTG_GRXSTSP_BCNT) >> 4);
    uint8_t pktsts = (uint8_t)((status & USB_OTG_GRXSTSP_PKTSTS) >> 17);

    ++s_rxStatusCount;
    s_lastRxStatus = status;
    if (pktsts == PKTSTS_SETUP) {
        usb_read_packet(OTG2_GLOBAL, (uint8_t *)&s_pendingSetup, 0, sizeof(s_pendingSetup));
        s_setupBuffered = 1U;
        ++s_setupPackets;
        return;
    }
    if (pktsts == PKTSTS_OUT_DATA) {
        if (count > CDC_FS_PACKET_SIZE) {
            count = CDC_FS_PACKET_SIZE;
        }
        if (ep == 0U) {
            if ((s_ep0OutExpect > 0U) && (count > 0U)) {
                usb_read_packet(OTG2_GLOBAL, s_ep0Buf, 0, count);
                if (count > sizeof(s_lineCoding)) {
                    count = (uint16_t)sizeof(s_lineCoding);
                }
                memcpy(s_lineCoding, s_ep0Buf, count);
                s_ep0OutExpect = 0U;
                Ep0Send(NULL, 0U, 0U);
            } else {
                if (count > 0U) {
                    usb_read_packet(OTG2_GLOBAL, s_ep0Buf, 0, count);
                }
                Ep0ReceiveSetup();
            }
        } else if (ep == 1U) {
            usb_read_packet(OTG2_GLOBAL, s_rxPacket, 0, count);
            s_bulkRxBytes += count;
            s_lastBulkRxMs = wk_timebase_get();
            RingPut(s_rxPacket, count);
        }
        return;
    }
    if ((pktsts == PKTSTS_OUT_COMPLETE) && (ep == 1U)) {
        BulkOutReceive();
    }
}

static void StartBulkIn(uint32_t length)
{
    s_txLength = (uint8_t)length;
    s_txBusy = 1U;
    USB_INEPT(OTG2_GLOBAL, 1)->dieptsiz_bit.pktcnt = 1;
    USB_INEPT(OTG2_GLOBAL, 1)->dieptsiz_bit.xfersize = length;
    USB_INEPT(OTG2_GLOBAL, 1)->diepctl_bit.cnak = TRUE;
    USB_INEPT(OTG2_GLOBAL, 1)->diepctl_bit.eptena = TRUE;
    if (length != 0U) {
        usb_write_packet(OTG2_GLOBAL, s_txPacket, 1, (uint16_t)length);
    }
}

static void HandleIn(uint32_t ep)
{
    uint32_t flag = usb_ept_in_interrupt(OTG2_GLOBAL, ep);

    if ((flag & USB_OTG_DIEPINT_XFERC_FLAG) == 0U) {
        return;
    }
    usb_ept_in_clear(OTG2_GLOBAL, ep, USB_OTG_DIEPINT_XFERC_FLAG);
    if (ep == 0U) {
        if (s_ep0Remain != 0U) {
            Ep0Continue();
        } else if (s_ep0StatusOut != 0U) {
            s_ep0StatusOut = 0U;
            Ep0ArmOut(CDC_FS_PACKET_SIZE);
        } else {
            if (s_addressStatusPending) {
                s_addressStatusPending = 0U;
                ++s_addressStatusDone;
                s_waitingForAddressedSetup = 1U;
            }
            Ep0ReceiveSetup();
        }
    } else if (ep == 1U && s_txBusy) {
        s_lastBulkTxMs = wk_timebase_get();
        if (s_txLength == 0U) {
            ++s_zlpDone;
        } else {
            ++s_bulkTxDone;
            s_txCompletedBytes += s_txLength;
        }
        if (s_txNeedsZlp) {
            s_txNeedsZlp = 0U;
            StartBulkIn(0U);
            return;
        }
        s_txBusy = 0U;
    }
}

void CdcVcp_IrqHandler(void)
{
    uint32_t flag = usb_global_get_all_interrupt(OTG2_GLOBAL);

    if ((flag & USB_OTG_USBRST_FLAG) != 0U) {
        unsigned ep;
        s_resetCount++;
        s_setupBuffered = 0U;
        s_lastResetMs = wk_timebase_get();
        s_ep0Remain = 0U;
        s_ep0OutExpect = 0U;
        s_ep0StatusOut = 0U;
        s_rxHead = s_rxTail = 0U;
        s_configured = 0U;
        s_txBusy = 0U;
        s_txNeedsZlp = 0U;
        s_addressStatusPending = 0U;
        s_waitingForAddressedSetup = 0U;
        usb_set_address(OTG2_GLOBAL, 0);
        usb_flush_tx_fifo(OTG2_GLOBAL, 16);
        for (ep = 0U; ep <= 2U; ++ep) {
            USB_INEPT(OTG2_GLOBAL, ep)->diepint = 0xFFFFU;
            USB_OUTEPT(OTG2_GLOBAL, ep)->doepint = 0xFFFFU;
            USB_INEPT(OTG2_GLOBAL, ep)->diepctl_bit.stall = FALSE;
            USB_OUTEPT(OTG2_GLOBAL, ep)->doepctl_bit.stall = FALSE;
        }
        OpenEndpoints();
        usb_ept0_start(OTG2_GLOBAL);
        CaptureEp0(&s_afterReset, s_resetCount);
        usb_global_clear_interrupt(OTG2_GLOBAL, USB_OTG_USBRST_FLAG);
    }
    if ((flag & USB_OTG_ENUMDONE_FLAG) != 0U) {
        s_enumCount++;
        s_lastEnumMs = wk_timebase_get();
        usb_ept0_setup(OTG2_GLOBAL);
        OTG2_GLOBAL->gusbcfg_bit.usbtrdtim = USB_TRDTIM_16;
        USB_INEPT(OTG2_GLOBAL, 0)->diepctl_bit.mps = USB_EPT0_MPS_64;
        USB_OUTEPT(OTG2_GLOBAL, 0)->doepctl_bit.mps = USB_EPT0_MPS_64;
        Ep0ReceiveSetup();
        usb_global_clear_interrupt(OTG2_GLOBAL, USB_OTG_ENUMDONE_FLAG);
        CaptureEp0(&s_afterEnum, s_enumCount);
    }
    if ((flag & USB_OTG_RXFLVL_FLAG) != 0U) {
        usb_global_interrupt_enable(OTG2_GLOBAL, (uint16_t)USB_OTG_RXFLVL_INT, FALSE);
        while ((OTG2_GLOBAL->gintsts & USB_OTG_RXFLVL_FLAG) != 0U) {
            HandleRx();
        }
        usb_global_interrupt_enable(OTG2_GLOBAL, (uint16_t)USB_OTG_RXFLVL_INT, TRUE);
    }
    if ((flag & USB_OTG_IEPT_FLAG) != 0U) {
        uint32_t eps = usb_get_all_in_interrupt(OTG2_GLOBAL);
        uint32_t ep;
        for (ep = 0U; ep < 4U; ep++) {
            if ((eps & (1UL << ep)) != 0U) {
                HandleIn(ep);
            }
        }
    }
    if ((flag & USB_OTG_OEPT_FLAG) != 0U) {
        uint32_t eps = usb_get_all_out_interrupt(OTG2_GLOBAL);
        uint32_t ep;
        for (ep = 0U; ep < 4U; ep++) {
            if ((eps & (1UL << ep)) != 0U) {
                uint32_t pending = usb_ept_out_interrupt(OTG2_GLOBAL, ep);
                usb_ept_out_clear(OTG2_GLOBAL, ep, pending);
                if (ep == 0U && (pending & USB_OTG_DOEPINT_SETUP_FLAG)) {
                    ++s_setupIrqs;
                    if (s_setupBuffered) {
                        s_setupBuffered = 0U;
                        HandleSetup(&s_pendingSetup);
                    }
                }
            }
        }
    }
    if ((flag & USB_OTG_SOF_FLAG) != 0U) {
        ++s_sofCount;
        usb_global_clear_interrupt(OTG2_GLOBAL, USB_OTG_SOF_FLAG);
    }
    if ((flag & USB_OTG_USBSUSP_FLAG) != 0U) {
        ++s_suspendCount;
        s_lastSuspendMs = wk_timebase_get();
        usb_global_clear_interrupt(OTG2_GLOBAL, USB_OTG_USBSUSP_FLAG);
    }
    if ((flag & USB_OTG_WKUP_FLAG) != 0U) {
        usb_global_clear_interrupt(OTG2_GLOBAL, USB_OTG_WKUP_FLAG);
    }
}

uint8_t CdcVcp_Init(void)
{
    gpio_init_type gpio;

    gpio_default_para_init(&gpio);
    gpio.gpio_drive_strength = GPIO_DRIVE_STRENGTH_STRONGER;
    gpio.gpio_out_type = GPIO_OUTPUT_PUSH_PULL;
    gpio.gpio_mode = GPIO_MODE_MUX;
    gpio.gpio_pins = GPIO_PINS_14 | GPIO_PINS_15;
    gpio.gpio_pull = GPIO_PULL_NONE;
    gpio_pin_mux_config(GPIOB, GPIO_PINS_SOURCE14, GPIO_MUX_12);
    gpio_pin_mux_config(GPIOB, GPIO_PINS_SOURCE15, GPIO_MUX_12);
    gpio_init(GPIOB, &gpio);

    usb_global_init(OTG2_GLOBAL);
    usb_disconnect(OTG2_GLOBAL);
    OTG2_GLOBAL->gccfg_bit.vbusig = TRUE;
    OTG2_GLOBAL->gccfg_bit.sofouten = TRUE;
    usb_global_set_mode(OTG2_GLOBAL, OTG_DEVICE_MODE);
    wk_delay_ms(25);
    if (OTG2_GLOBAL->gintsts_bit.curmode != 0U) return 0U;
    OTG_DEVICE(OTG2_GLOBAL)->dcfg_bit.devspd = 3;
    OTG_DEVICE(OTG2_GLOBAL)->dcfg_bit.nzstsouthshk = TRUE;

    usb_set_rx_fifo(OTG2_GLOBAL, 128);
    usb_set_tx_fifo(OTG2_GLOBAL, 0, 64);
    usb_set_tx_fifo(OTG2_GLOBAL, 1, 112);
    usb_set_tx_fifo(OTG2_GLOBAL, 2, 16);
    usb_flush_tx_fifo(OTG2_GLOBAL, 16);
    usb_flush_rx_fifo(OTG2_GLOBAL);

    OpenEndpoints();
    OTG2_GLOBAL->gintmsk |= USB_OTG_USBRST_INT | USB_OTG_ENUMDONE_INT |
        USB_OTG_RXFLVL_INT | USB_OTG_IEPT_INT | USB_OTG_OEPT_INT | USB_OTG_SOF_INT |
        USB_OTG_USBSUSP_INT | USB_OTG_WKUP_INT;
    usb_interrupt_enable(OTG2_GLOBAL);
    nvic_irq_enable(OTGFS2_IRQn, 6, 0);
    usb_connect(OTG2_GLOBAL);
    return 1U;
}

uint8_t CdcVcp_IsConfigured(void)
{
    return s_configured;
}

static void PrintEp0(const char *phase, const T_Ep0Snapshot *snap)
{
    if (snap->event == 0U) return;
    printf("PSDK: EP0 %s#%lu rxirq=%lu fifo=%lu ctl=%08lX size=%08lX\r\n",
           phase, (unsigned long)snap->event, (unsigned long)snap->rx_irq,
           (unsigned long)snap->rx_words, (unsigned long)snap->out_ctl,
           (unsigned long)snap->out_size);
}

void CdcVcp_PrintStatus(void)
{
    T_Ep0Snapshot reset, enumeration;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    reset = s_afterReset;
    enumeration = s_afterEnum;
    __set_PRIMASK(primask);
    printf("PSDK: USB reset=%u enum=%u setup=%u cfg=%u last=%02X %02X rxf=%lu rxst=%08lX sof=%lu\r\n",
           s_resetCount, s_enumCount, s_setupCount, s_configured,
           s_lastRequestType, s_lastRequest, (unsigned long)s_rxStatusCount,
           (unsigned long)s_lastRxStatus, (unsigned long)s_sofCount);
    {
        uint32_t dsts = OTG_DEVICE(OTG2_GLOBAL)->dsts;
        printf("PSDK: E2 t=%lu reset_ms=%lu enum_ms=%lu susp=%lu susp_count=%lu susp_ms=%lu frame=%lu\r\n",
               (unsigned long)wk_timebase_get(), (unsigned long)s_lastResetMs,
               (unsigned long)s_lastEnumMs, (unsigned long)(dsts & 1U),
               (unsigned long)s_suspendCount, (unsigned long)s_lastSuspendMs,
               (unsigned long)((dsts >> 8) & 0x3FFFU));
    }
    printf("PSDK: CLK hick_usb=%u nodiv=%u acc_on=%u trim_on=%u sof2=%u acc_sts=%02lX setup_pkt=%lu setup_irq=%lu\r\n",
           (unsigned)CRM->misc1_bit.hick_to_usb, (unsigned)CRM->misc1_bit.hickdiv,
           (unsigned)ACC->ctrl1_bit.calon, (unsigned)ACC->ctrl1_bit.entrim,
           (unsigned)((ACC->ctrl1 & ACC_SOF_OTG2) != 0U), (unsigned long)ACC->sts,
           (unsigned long)s_setupPackets, (unsigned long)s_setupIrqs);
    printf("PSDK: ADDR req=%lu status_in=%lu next_setup=%lu last_addr=%u hw_addr=%u\r\n",
           (unsigned long)s_addressRequests, (unsigned long)s_addressStatusDone,
           (unsigned long)s_addressFollowups, (unsigned)s_lastAddress,
           (unsigned)OTG_DEVICE(OTG2_GLOBAL)->dcfg_bit.devaddr);
    printf("PSDK: EP1 rx_bytes=%lu rx_drop=%lu rx_ms=%lu tx_done=%lu tx_wait_timeout=%lu tx_ms=%lu\r\n",
           (unsigned long)s_bulkRxBytes, (unsigned long)s_bulkRxDropped,
           (unsigned long)s_lastBulkRxMs, (unsigned long)s_bulkTxDone,
           (unsigned long)s_bulkTxTimeout, (unsigned long)s_lastBulkTxMs);
    printf("PSDK: CDC tx_req=%lu queued=%lu completed=%lu short=%lu zlp_done=%lu busy=%u\r\n",
           (unsigned long)s_requestedBytes, (unsigned long)s_queuedBytes,
           (unsigned long)s_txCompletedBytes, (unsigned long)s_shortWrites,
           (unsigned long)s_zlpDone, (unsigned)s_txBusy);
    printf("PSDK: CDC read=%lu last_read=%lu last_write=%lu/%lu (queued/requested)\r\n",
           (unsigned long)s_readBytes, (unsigned long)s_lastReadLen,
           (unsigned long)s_lastQueuedLen, (unsigned long)s_lastWriteLen);
    PrintEp0("reset", &reset);
    PrintEp0("enum", &enumeration);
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
    if (count != 0U) {
        s_readBytes += count;
        s_lastReadLen = count;
    }
    return count;
}

uint32_t CdcVcp_Write(const uint8_t *buf, uint32_t len)
{
    uint32_t offset = 0U;

    uint32_t primask = __get_PRIMASK();
    uint16_t generation;

    __disable_irq();
    s_requestedBytes += len;
    if (!s_configured || s_writerActive) {
        ++s_shortWrites;
        __set_PRIMASK(primask);
        return 0U;
    }
    s_writerActive = 1U;
    generation = s_resetCount;
    __set_PRIMASK(primask);
    while (offset < len) {
        uint32_t chunk = len - offset;
        uint32_t start = wk_timebase_get();

        if (chunk > CDC_FS_PACKET_SIZE) {
            chunk = CDC_FS_PACKET_SIZE;
        }
        while (s_txBusy != 0U) {
            if ((wk_timebase_get() - start) > CDC_TX_TIMEOUT_MS) {
                ++s_bulkTxTimeout;
                goto finish;
            }
        }
        memcpy(s_txPacket, &buf[offset], chunk);
        __disable_irq();
        if (!s_configured || generation != s_resetCount) {
            __set_PRIMASK(primask);
            break;
        }
        /* Terminate a full-size final packet, never an intermediate chunk. */
        s_txNeedsZlp = (chunk == CDC_FS_PACKET_SIZE && offset + chunk == len);
        StartBulkIn(chunk);
        s_queuedBytes += chunk;
        __set_PRIMASK(primask);
        offset += chunk;
    }
finish:
    __disable_irq();
    s_lastWriteLen = len;
    s_lastQueuedLen = offset;
    if (offset != len) {
        ++s_shortWrites;
    }
    s_writerActive = 0U;
    __set_PRIMASK(primask);
    return offset;
}
