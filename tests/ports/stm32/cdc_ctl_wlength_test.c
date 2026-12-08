/*
 * Host-side exercise of the STM32 CDC control-transfer path.
 *
 * These checks describe the safe behaviour. They fail while a class setup
 * wLength larger than ctl_packet_buf is still used as the control-transfer
 * size. A USB host supplies that length; the Python prompt is left detached.
 *
 * The endpoint-0 packet engine below follows the slave-mode (DMA off) OTG
 * PCD in stm32lib fdb1ec6879bc8b7bb54ded73bac04839003c5a07:
 *   STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pcd.c
 *   STM32F4xx_HAL_Driver/Src/stm32f4xx_ll_usb.c
 * usbd_conf.c forwards the advanced xfer_buff pointer into USBD_LL_DataOutStage
 * and USBD_LL_DataInStage. That glue is reproduced here.
 */

#include <stdio.h>
#include <string.h>

#include "stm32f4xx_hal.h"
#include "usbd_cdc_msc_hid.h"
#include "usbd_cdc_interface.h"
#include "usbd_core.h"

#define CDC_SET_LINE_CODING 0x20
#define CDC_GET_LINE_CODING 0x21
#define CDC_SEND_ENCAPSULATED_COMMAND 0x00
#define CDC_GET_ENCAPSULATED_RESPONSE 0x01
#define CDC_SET_COMM_FEATURE 0x02
#define CDC_GET_COMM_FEATURE 0x03

/* ports/stm32/usbdev/class/src/usbd_cdc_msc_hid.c */
#define CDC_IN_EP(i) (0x83 + 2 * (i))
#define CDC_OUT_EP(i) (0x03 + 2 * (i))
#define CDC_CMD_EP(i) (0x82 + 2 * (i))

#define HOST_IN_MAX 8192
#define GUARD_AFTER 8192

static PCD_HandleTypeDef hpcd;
static USB_OTG_GlobalTypeDef usb_otg;
static USBD_HandleTypeDef pdev;
static usbd_cdc_msc_hid_state_t klass;

static struct {
    uint8_t before[128];
    usbd_cdc_itf_t itf;
    uint8_t after[GUARD_AFTER];
} mem;

static const uint8_t *host_out;
static uint32_t host_out_len;
static uint32_t host_out_pos;

static uint8_t host_in[HOST_IN_MAX];
static const uint8_t *host_in_src[HOST_IN_MAX];
static size_t host_in_len;

static int g_stall;
static int g_depth;
static int g_model_error;
static int g_failures;

int mp_interrupt_char;

uint32_t HAL_GetTick(void) {
    return 0;
}

void pendsv_kbd_intr(void) {
}

void usbd_cdc_rx_event_callback(usbd_cdc_itf_t *cdc) {
    (void)cdc;
}

static void fail(const char *name, const char *msg) {
    printf("FAIL %s: %s\n", name, msg);
    g_failures++;
}

static void note_stall(uint8_t ep_addr) {
    USB_OTG_EPTypeDef *ep = (ep_addr & 0x80) ? &hpcd.IN_ep[ep_addr & 0x7f] : &hpcd.OUT_ep[ep_addr & 0x7f];
    ep->is_stall = 1;
    g_stall = 1;
}

/*
 * USB_ReadPacket writes ((len + 3) / 4) 32-bit words (stm32f4xx_ll_usb.c).
 * The RXFLVL handler then advances xfer_buff by the packet byte count only.
 */
static void pcd_read_packet(uint8_t *dest, uint32_t bcnt) {
    uint32_t nbytes = ((bcnt + 3U) / 4U) * 4U;
    for (uint32_t i = 0; i < nbytes; i++) {
        uint8_t byte = 0;
        if (i < bcnt && host_out_pos + i < host_out_len) {
            byte = host_out[host_out_pos + i];
        }
        dest[i] = byte;
    }
}

static void pcd_data_out_stage(uint8_t epnum);

static void pcd_ep0_out_packet(USB_OTG_EPTypeDef *ep) {
    if (g_depth > 128 || g_model_error) {
        g_model_error = 1;
        return;
    }
    if (ep->maxpacket == 0 || host_out_pos >= host_out_len || ep->xfer_buff == NULL) {
        g_model_error = 1;
        return;
    }
    uint32_t remain = host_out_len - host_out_pos;
    uint32_t bcnt = remain > ep->maxpacket ? ep->maxpacket : remain;
    if (bcnt == 0) {
        g_model_error = 1;
        return;
    }
    pcd_read_packet(ep->xfer_buff, bcnt);
    host_out_pos += bcnt;
    ep->xfer_buff += bcnt;
    ep->xfer_count += bcnt;
    pcd_data_out_stage(0);
}

/*
 * USB_EP0StartXfer programs a single max-packet OUT, then the USBD data-OUT
 * stage arms the next packet. DMA is off on the boards this port ships
 * (usbd_conf.c sets dma_enable = 0).
 */
USBD_StatusTypeDef USBD_LL_PrepareReceive(USBD_HandleTypeDef *dev, uint8_t ep_addr, uint8_t *pbuf, uint16_t size) {
    USB_OTG_EPTypeDef *ep = &hpcd.OUT_ep[ep_addr & 0x7f];
    ep->xfer_buff = pbuf;
    ep->xfer_len = size;
    ep->xfer_count = 0;
    ep->is_in = 0;
    ep->num = ep_addr & 0x7f;
    if ((ep_addr & 0x7f) != 0) {
        return USBD_OK;
    }
    if (ep->xfer_len > 0) {
        ep->xfer_len = ep->maxpacket;
        g_depth++;
        pcd_ep0_out_packet(ep);
        g_depth--;
    }
    return USBD_OK;
}

static void pcd_data_in_stage(uint8_t epnum);

static void pcd_write_packet(uint8_t *src, uint32_t len) {
    for (uint32_t i = 0; i < len; i++) {
        if (host_in_len >= HOST_IN_MAX) {
            g_model_error = 1;
            return;
        }
        host_in[host_in_len] = src[i];
        host_in_src[host_in_len] = src + i;
        host_in_len++;
    }
}

USBD_StatusTypeDef USBD_LL_Transmit(USBD_HandleTypeDef *dev, uint8_t ep_addr, uint8_t *pbuf, uint16_t size) {
    (void)dev;
    USB_OTG_EPTypeDef *ep = &hpcd.IN_ep[ep_addr & 0x7f];
    ep->xfer_buff = pbuf;
    ep->xfer_len = size;
    ep->xfer_count = 0;
    ep->is_in = 1;
    ep->num = ep_addr & 0x7f;
    if ((ep_addr & 0x7f) != 0) {
        return USBD_OK;
    }
    /* USB_EP0StartXfer clamps an IN on endpoint 0 to one max packet. */
    if (ep->xfer_len > ep->maxpacket) {
        ep->xfer_len = ep->maxpacket;
    }
    if (ep->xfer_len > 0 && ep->xfer_buff != NULL) {
        uint32_t n = ep->xfer_len;
        pcd_write_packet(ep->xfer_buff, n);
        ep->xfer_buff += n;
        ep->xfer_count += n;
    }
    g_depth++;
    if (g_depth > 128) {
        g_model_error = 1;
    } else {
        pcd_data_in_stage(0);
    }
    g_depth--;
    return USBD_OK;
}

/* usbd_conf.c HAL_PCD_DataOutStageCallback passes the advanced xfer_buff. */
static void pcd_data_out_stage(uint8_t epnum) {
    USBD_LL_DataOutStage(hpcd.pData, epnum, hpcd.OUT_ep[epnum].xfer_buff);
}

static void pcd_data_in_stage(uint8_t epnum) {
    USBD_LL_DataInStage(hpcd.pData, epnum, hpcd.IN_ep[epnum].xfer_buff);
}

USBD_StatusTypeDef USBD_LL_OpenEP(USBD_HandleTypeDef *dev, uint8_t ep_addr, uint8_t ep_type, uint16_t ep_mps) {
    (void)dev;
    (void)ep_type;
    USB_OTG_EPTypeDef *ep = (ep_addr & 0x80) ? &hpcd.IN_ep[ep_addr & 0x7f] : &hpcd.OUT_ep[ep_addr & 0x7f];
    ep->num = ep_addr & 0x7f;
    ep->is_in = (ep_addr & 0x80) != 0;
    ep->maxpacket = ep_mps;
    ep->is_stall = 0;
    return USBD_OK;
}

USBD_StatusTypeDef USBD_LL_CloseEP(USBD_HandleTypeDef *dev, uint8_t ep_addr) {
    (void)dev;
    (void)ep_addr;
    return USBD_OK;
}

USBD_StatusTypeDef USBD_LL_FlushEP(USBD_HandleTypeDef *dev, uint8_t ep_addr) {
    (void)dev;
    (void)ep_addr;
    return USBD_OK;
}

USBD_StatusTypeDef USBD_LL_StallEP(USBD_HandleTypeDef *dev, uint8_t ep_addr) {
    (void)dev;
    note_stall(ep_addr);
    return USBD_OK;
}

USBD_StatusTypeDef USBD_LL_ClearStallEP(USBD_HandleTypeDef *dev, uint8_t ep_addr) {
    (void)dev;
    USB_OTG_EPTypeDef *ep = (ep_addr & 0x80) ? &hpcd.IN_ep[ep_addr & 0x7f] : &hpcd.OUT_ep[ep_addr & 0x7f];
    ep->is_stall = 0;
    return USBD_OK;
}

uint8_t USBD_LL_IsStallEP(USBD_HandleTypeDef *dev, uint8_t ep_addr) {
    (void)dev;
    USB_OTG_EPTypeDef *ep = (ep_addr & 0x80) ? &hpcd.IN_ep[ep_addr & 0x7f] : &hpcd.OUT_ep[ep_addr & 0x7f];
    return ep->is_stall;
}

USBD_StatusTypeDef USBD_LL_SetUSBAddress(USBD_HandleTypeDef *dev, uint8_t dev_addr) {
    dev->dev_address = dev_addr;
    return USBD_OK;
}

uint32_t USBD_LL_GetRxDataSize(USBD_HandleTypeDef *dev, uint8_t ep_addr) {
    (void)dev;
    return hpcd.OUT_ep[ep_addr & 0x7f].xfer_count;
}

USBD_StatusTypeDef USBD_LL_Init(USBD_HandleTypeDef *dev, int high_speed, const uint8_t *fifo_size) {
    (void)dev;
    (void)high_speed;
    (void)fifo_size;
    return USBD_OK;
}

USBD_StatusTypeDef USBD_LL_DeInit(USBD_HandleTypeDef *dev) {
    (void)dev;
    return USBD_OK;
}

USBD_StatusTypeDef USBD_LL_Start(USBD_HandleTypeDef *dev) {
    (void)dev;
    return USBD_OK;
}

USBD_StatusTypeDef USBD_LL_Stop(USBD_HandleTypeDef *dev) {
    (void)dev;
    return USBD_OK;
}

void USBD_LL_Delay(uint32_t delay) {
    (void)delay;
}

static int byte_allowed(const uint8_t *p, int line_coding_out) {
    usbd_cdc_state_t *cdc = &mem.itf.base;
    const uint8_t *buf = (const uint8_t *)cdc->ctl_packet_buf;
    if (p >= buf && p < buf + sizeof(cdc->ctl_packet_buf)) {
        return 1;
    }
    if (p == &cdc->cur_request || p == &cdc->cur_length) {
        return 1;
    }
    if (line_coding_out) {
        const uint8_t *rate = (const uint8_t *)&mem.itf.bitrate;
        if (p >= rate && p < rate + sizeof(mem.itf.bitrate)) {
            return 1;
        }
    }
    return 0;
}

static void build_setup(uint8_t raw[8], uint8_t bm, uint8_t req, uint16_t index, uint16_t length) {
    raw[0] = bm;
    raw[1] = req;
    raw[2] = 0;
    raw[3] = 0;
    raw[4] = (uint8_t)index;
    raw[5] = (uint8_t)(index >> 8);
    raw[6] = (uint8_t)length;
    raw[7] = (uint8_t)(length >> 8);
}

static void restore_links(uint32_t bitrate, int attached) {
    klass.cdc[0] = &mem.itf.base;
    mem.itf.base.usbd = &klass;
    mem.itf.base.iface_num = 0;
    mem.itf.base.in_ep = CDC_IN_EP(0);
    mem.itf.base.out_ep = CDC_OUT_EP(0);
    mem.itf.base.cur_request = 0xff;
    mem.itf.attached_to_repl = attached;
    mem.itf.bitrate = bitrate;
    mem.itf.cdc_idx = 0;
    pdev.pClass = &USBD_CDC_MSC_HID;
    pdev.pClassData = &klass;
    pdev.pData = &hpcd;
    pdev.dev_state = USBD_STATE_CONFIGURED;
}

static int run_setup(const char *name, uint8_t bm, uint8_t req, uint16_t index, uint16_t wlength,
    const uint8_t *out_payload, uint32_t bitrate, int attached, int line_coding_out) {
    uint8_t saved_before[sizeof(mem)];
    uint8_t scratch_out[8192];
    const uint8_t *payload = out_payload;

    memset(&mem, 0xa5, sizeof(mem));
    restore_links(bitrate, attached);

    if ((bm & 0x80) == 0 && payload == NULL) {
        for (uint16_t i = 0; i < wlength && i < sizeof(scratch_out); i++) {
            scratch_out[i] = (uint8_t)(0x40 + (i & 0x3f));
        }
        payload = scratch_out;
    }

    memcpy(saved_before, &mem, sizeof(mem));
    host_out = payload;
    host_out_len = (bm & 0x80) ? 0 : wlength;
    host_out_pos = 0;
    host_in_len = 0;
    g_stall = 0;
    g_depth = 0;
    g_model_error = 0;

    uint8_t raw[8];
    build_setup(raw, bm, req, index, wlength);
    USBD_LL_SetupStage(&pdev, raw);

    if (g_model_error) {
        fail(name, "packet model stopped (runaway transfer or empty max packet)");
        return 0;
    }
    if (mem.itf.attached_to_repl != attached) {
        fail(name, "REPL attach flag changed");
    }

    const uint8_t *now = (const uint8_t *)&mem;
    const uint8_t *was = saved_before;
    int dirty = 0;
    for (size_t i = 0; i < sizeof(mem); i++) {
        if (now[i] != was[i] && !byte_allowed(now + i, line_coding_out)) {
            if (!dirty) {
                printf("FAIL %s: byte %zu past the CDC object changed (0x%02x -> 0x%02x)\n",
                    name, i, was[i], now[i]);
                g_failures++;
                dirty = 1;
            }
        }
    }

    const uint8_t *buf = (const uint8_t *)mem.itf.base.ctl_packet_buf;
    size_t buf_len = sizeof(mem.itf.base.ctl_packet_buf);
    if (host_in_len > buf_len) {
        fail(name, "device returned more bytes than ctl_packet_buf");
    }
    for (size_t i = 0; i < host_in_len; i++) {
        if (host_in_src[i] < buf || host_in_src[i] >= buf + buf_len) {
            fail(name, "device returned a byte from outside ctl_packet_buf");
            break;
        }
    }
    return dirty == 0;
}

static void expect_line_coding_roundtrip(void) {
    const char *name = "set_and_get_line_coding_7";
    uint8_t coding[7] = {0x78, 0x56, 0x34, 0x12, 0x00, 0x00, 0x08};
    int before = g_failures;
    run_setup(name, 0x21, CDC_SET_LINE_CODING, 0, 7, coding, 0, 0, 1);
    if (mem.itf.bitrate != 0x12345678) {
        fail(name, "7-byte SET_LINE_CODING did not store the data rate");
    }
    run_setup(name, 0xa1, CDC_GET_LINE_CODING, 0, 7, NULL, 0x12345678, 0, 0);
    if (host_in_len != 7 || memcmp(host_in, coding, 7) != 0) {
        fail(name, "7-byte GET_LINE_CODING did not return the stored coding");
    }
    if (g_failures == before) {
        printf("PASS %s\n", name);
    }
}

static void expect_contained(const char *name, uint8_t bm, uint8_t req, uint16_t index, uint16_t wlength, int attached) {
    int line_out = ((bm & 0x80) == 0 && req == CDC_SET_LINE_CODING);
    int before = g_failures;
    run_setup(name, bm, req, index, wlength, NULL, 0x01020304, attached, line_out);
    if (g_failures == before) {
        printf("PASS %s (wLength=%u attached_to_repl=%d)\n", name, wlength, attached);
    }
}

int main(void) {
    memset(&pdev, 0, sizeof(pdev));
    memset(&hpcd, 0, sizeof(hpcd));
    memset(&klass, 0, sizeof(klass));
    hpcd.Instance = &usb_otg;
    hpcd.Init.dma_enable = 0;
    hpcd.pData = &pdev;
    pdev.pData = &hpcd;
    pdev.pClass = &USBD_CDC_MSC_HID;
    pdev.pClassData = &klass;
    klass.pdev = &pdev;
    klass.cdc[0] = &mem.itf.base;
    mem.itf.base.usbd = &klass;

    if (USBD_SelectMode(&klass, USBD_MODE_CDC, NULL, 7) != 0) {
        fprintf(stderr, "USBD_SelectMode failed\n");
        return 2;
    }
    USBD_LL_Reset(&pdev);
    pdev.dev_state = USBD_STATE_CONFIGURED;
#if USBD_SUPPORT_HS_MODE
    pdev.dev_speed = USBD_SPEED_HIGH;
#else
    pdev.dev_speed = USBD_SPEED_FULL;
#endif
    if (pdev.ep_out[0].maxpacket != USB_MAX_EP0_SIZE || hpcd.OUT_ep[0].maxpacket != USB_MAX_EP0_SIZE) {
        fprintf(stderr, "EP0 max packet was not %u\n", USB_MAX_EP0_SIZE);
        return 2;
    }

    printf("ctl_packet_buf=%u ep0=%u hs_mode=%d\n",
        (unsigned)sizeof(mem.itf.base.ctl_packet_buf),
        (unsigned)pdev.ep_out[0].maxpacket,
        USBD_SUPPORT_HS_MODE);

    const uint16_t buf = (uint16_t)sizeof(mem.itf.base.ctl_packet_buf);
    expect_line_coding_roundtrip();
    expect_contained("set_line_coding_exact_buffer", 0x21, CDC_SET_LINE_CODING, 0, buf, 0);
    expect_contained("get_line_coding_exact_buffer", 0xa1, CDC_GET_LINE_CODING, 0, buf, 0);

    expect_contained("set_line_coding_past_buffer", 0x21, CDC_SET_LINE_CODING, 0, (uint16_t)(buf + 1), 0);
    expect_contained("get_line_coding_past_buffer", 0xa1, CDC_GET_LINE_CODING, 0, (uint16_t)(buf + 1), 0);
    expect_contained("set_line_coding_1024", 0x21, CDC_SET_LINE_CODING, 0, 1024, 0);
    expect_contained("get_line_coding_1024", 0xa1, CDC_GET_LINE_CODING, 0, 1024, 0);
    expect_contained("set_line_coding_4096", 0x21, CDC_SET_LINE_CODING, 0, 4096, 0);
    expect_contained("get_line_coding_4096", 0xa1, CDC_GET_LINE_CODING, 0, 4096, 0);
    expect_contained("set_line_coding_4096_repl_attached", 0x21, CDC_SET_LINE_CODING, 0, 4096, 1);

    expect_contained("send_encapsulated_1024", 0x21, CDC_SEND_ENCAPSULATED_COMMAND, 0, 1024, 0);
    expect_contained("get_encapsulated_1024", 0xa1, CDC_GET_ENCAPSULATED_RESPONSE, 0, 1024, 0);
    expect_contained("set_comm_feature_1024", 0x21, CDC_SET_COMM_FEATURE, 0, 1024, 0);
    expect_contained("get_comm_feature_1024", 0xa1, CDC_GET_COMM_FEATURE, 0, 1024, 0);
    /*
     * Endpoint-addressed CDC class requests are not dispatched.
     * USBD_StdEPReq only calls the class Setup for SET_FEATURE and
     * CLEAR_FEATURE, then sends status immediately. Interface recipient
     * requests are the path that keeps the data stage armed.
     */

    if (g_failures) {
        printf("%d failure(s)\n", g_failures);
        return 1;
    }
    printf("all checks passed\n");
    return 0;
}
