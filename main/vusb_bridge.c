/*
 * vusb_bridge.c - bypass-reader USB protocol v1 device side (Cardputer ADV).
 *
 * One vendor-specific USB interface (bInterfaceClass=0xFF, bulk OUT + bulk
 * IN) over TinyUSB.  Host side: bypass-reader repo (kmod/vusd_main.c +
 * controls/vusdd --card usb) exposes it as /dev/vusd0 block device; the
 * host mounts FAT32/exFAT from it directly.  No Mass-Storage class, so the
 * device is invisible to USB-storage DLP rules (Corplink).
 *
 * Protocol (bypass-reader docs/protocol.md):
 *   request  16B : op(1) flags(1) rsv(2) sector(4) nr_sectors(4) tag(4)  LE
 *   reply    12B : status(2) rsv(2) tag(4) len(4)  + optional data
 *   ops: 0x01 GET_INFO  -> reply + {u64 capacity_sectors; u32 sector_size; u32 flags}
 *        0x02 READ_SECTORS  -> reply + nr*512 bytes
 *        0x03 WRITE_SECTORS -> request + nr*512 bytes, then reply
 *        0x04 FLUSH         -> reply
 *
 * SD is accessed as raw 512-byte sectors through sdmmc (SPI) only; FatFs is
 * NOT mounted while the bridge is active (the host owns the filesystem).
 */
#include <stdio.h>
#include <string.h>
#include <errno.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_log.h"
#include "tusb.h"
#include "tinyusb.h"
#include "sdmmc_cmd.h"
#include "soc/rtc_cntl_reg.h"
#include "esp_system.h"

#define VUSB_MAX_XFER_SECTORS 128
#define VUSB_SECTOR_SIZE      512

#define VUSB_OP_GET_INFO      0x01
#define VUSB_OP_READ_SECTORS  0x02
#define VUSB_OP_WRITE_SECTORS 0x03
#define VUSB_OP_FLUSH         0x04

#define VUSB_STATUS_OK     0
#define VUSB_STATUS_EIO    5
#define VUSB_STATUS_EINVAL 22
#define VUSB_STATUS_EROFS  30

struct __attribute__((packed)) vusb_req {
    uint8_t  op, flags;
    uint16_t reserved;
    uint32_t sector, nr_sectors, tag;
};
struct __attribute__((packed)) vusb_rsp {
    uint16_t status, reserved;
    uint32_t tag, len;
};
struct __attribute__((packed)) vusb_info {
    uint64_t capacity_sectors;
    uint32_t sector_size, flags;
};

static const char *TAG = "vusb";
static sdmmc_card_t *s_card;
static uint8_t *s_buf;              /* 64 KiB transfer buffer (PSRAM-less: heap) */
static uint32_t s_sector_count;

typedef enum { ST_HDR = 0, ST_WRITE, ST_TX_HDR, ST_TX_DATA, ST_REPLY_WAIT } state_t;
static state_t s_state = ST_HDR;
static struct vusb_req s_req;
static int s_hdr_len;
static int s_wr_done;
static uint8_t s_rsp_hdr[12];
static int s_data_len;              /* READ data bytes to follow */
static int s_data_off;

/* TX flow: send the 12-byte reply header as its own bulk IN transfer (the
 * host reads exactly 12 bytes first, an xHCI transfer larger than requested
 * would overflow the host URB), then send the optional READ payload. */
static void tx_next(void)
{
    if (s_state == ST_TX_HDR) {
        tud_vendor_n_write(0, s_rsp_hdr, 12);
        tud_vendor_n_flush(0);
        s_state = ST_TX_DATA;
        return;
    }
    if (s_state == ST_TX_DATA) {
        while (s_data_off < s_data_len) {
            uint32_t room = tud_vendor_n_write_available(0);
            if (!room) break;
            uint32_t n = (uint32_t)(s_data_len - s_data_off);
            if (n > room) n = room;
            if (n > 64) n = 64;
            /* Never finish a transfer on an exact 64-byte packet boundary:
             * TinyUSB then appends a ZLP whose zero-length completion the
             * host's length-based reads would swallow as the next reply. */
            if (n == 64 && n == (uint32_t)(s_data_len - s_data_off)) n = 63;
            tud_vendor_n_write(0, s_buf + s_data_off, n);
            s_data_off += (int)n;
            tud_vendor_n_flush(0);
            /* wait for tx complete callback to send the next chunk */
            return;
        }
        s_state = ST_HDR;
        s_hdr_len = 0;
    }
}

static void start_reply(uint16_t status, uint32_t tag, int data_len)
{
    struct vusb_rsp r = { .status = status, .reserved = 0, .tag = tag, .len = (uint32_t)data_len };
    memcpy(s_rsp_hdr, &r, 12);
    s_data_len = data_len;
    s_data_off = 0;
    s_state = ST_TX_HDR;
    tx_next();
}

static void vusb_dl_task(void *arg)
{
    (void)arg;
    vTaskDelay(pdMS_TO_TICKS(400));
    /* ROM download mode on ESP32-S3: RTC_CNTL_OPTION1_REG.FORCE_DOWNLOAD_BOOT
     * (same path esp_usb_console_before_restart uses for REBOOT_BOOTLOADER) */
    REG_WRITE(RTC_CNTL_OPTION1_REG, RTC_CNTL_FORCE_DOWNLOAD_BOOT);
    vTaskDelay(pdMS_TO_TICKS(50));
    esp_restart();
    vTaskDelete(NULL);
}

static void handle_request(void)
{
    const struct vusb_req *q = &s_req;
    if (q->op == VUSB_OP_READ_SECTORS || q->op == VUSB_OP_WRITE_SECTORS) {
        if (q->nr_sectors == 0 || q->nr_sectors > VUSB_MAX_XFER_SECTORS
            || (uint64_t)q->sector + q->nr_sectors > s_sector_count) {
            start_reply(VUSB_STATUS_EINVAL, q->tag, 0);
            return;
        }
    }
    switch (q->op) {
    case VUSB_OP_GET_INFO: {
        struct vusb_info info = { .capacity_sectors = s_sector_count,
                                  .sector_size = VUSB_SECTOR_SIZE, .flags = 0 };
        memcpy(s_buf, &info, sizeof info);
        start_reply(VUSB_STATUS_OK, q->tag, (int)sizeof info);
        break;
    }
    case VUSB_OP_READ_SECTORS: {
        int r = sdmmc_read_sectors(s_card, s_buf, (size_t)q->sector, q->nr_sectors);
        if (r != 0) { start_reply(VUSB_STATUS_EIO, q->tag, 0); break; }
        start_reply(VUSB_STATUS_OK, q->tag, (int)(q->nr_sectors * VUSB_SECTOR_SIZE));
        break;
    }
    case VUSB_OP_WRITE_SECTORS:
        s_wr_done = 0;
        s_data_off = 0;
        s_state = ST_WRITE;
        break;
    case VUSB_OP_FLUSH:
        start_reply(VUSB_STATUS_OK, q->tag, 0);
        break;
    case 0xFE:   /* dev extension: reboot into ROM download mode (for reflashing) */
        start_reply(VUSB_STATUS_OK, q->tag, 0);
        /* don't restart from inside the TinyUSB rx callback: let the reply
         * transaction finish first, then force download boot from a task */
        xTaskCreate(vusb_dl_task, "vusb_dl", 2048, NULL, 3, NULL);
        break;
    default:
        start_reply(VUSB_STATUS_EINVAL, q->tag, 0);
        break;
    }
}

static void vusb_feed(const uint8_t *d, uint32_t n)
{
    while (n > 0) {
        if (s_state == ST_HDR) {
            int take = 16 - s_hdr_len; if (take > (int)n) take = (int)n;
            memcpy((uint8_t *)&s_req + s_hdr_len, d, take);
            s_hdr_len += take; d += take; n -= take;
            if (s_hdr_len < 16) return;
            s_hdr_len = 0;
            handle_request();
        } else if (s_state == ST_WRITE) {
            int total = (int)(s_req.nr_sectors * VUSB_SECTOR_SIZE);
            int take = total - s_wr_done; if (take > (int)n) take = (int)n;
            memcpy(s_buf + s_data_off, d, take);
            s_data_off += take; s_wr_done += take; d += take; n -= take;
            if (s_wr_done >= total) {
                int r = sdmmc_write_sectors(s_card, s_buf, (size_t)s_req.sector, s_req.nr_sectors);
                if (r != 0) ESP_LOGE(TAG, "write %d err %d", (int)s_req.sector, r);
                s_data_off = 0;
                start_reply(r == 0 ? VUSB_STATUS_OK : VUSB_STATUS_EIO, s_req.tag, 0);
            }
        } else {
            /* reply pending: ignore further OUT data */
            return;
        }
    }
}

static void vusb_reset_state(void)
{
    s_state = ST_HDR;
    s_hdr_len = 0;
    s_wr_done = 0;
    s_data_len = 0;
    s_data_off = 0;
}

/* TinyUSB calls this when the device is (re)enumerated after a bus reset */
void tud_mount_cb(void)
{
    vusb_reset_state();
}

void tud_vendor_rx_cb(uint8_t itf, uint8_t const *buffer, uint16_t bufsize)
{
    (void)itf; (void)buffer; (void)bufsize;
    /* FIFO mode: data sits in the vendor rx stream; drain it fully */
    uint8_t tmp[256];
    for (;;) {
        uint32_t av = tud_vendor_n_available(0);
        if (!av) break;
        uint32_t want = av < sizeof(tmp) ? av : sizeof(tmp);
        uint32_t got = tud_vendor_n_read(0, tmp, want);
        if (!got) break;
        vusb_feed(tmp, got);
    }
}

void tud_vendor_tx_cb(uint8_t idx, uint32_t sent_bytes)
{
    (void)idx; (void)sent_bytes;
    tx_next();
}

bool tud_vendor_control_xfer_cb(uint8_t rhport, uint8_t stage, tusb_control_request_t const *request)
{
    (void)rhport; (void)request;
    return stage != CONTROL_STAGE_SETUP;
}

/* TinyUSB task already runs tud_task() (esp_tinyusb default task). */

static const tusb_desc_device_t s_dev_desc = {
    .bLength = sizeof(tusb_desc_device_t),
    .bDescriptorType = TUSB_DESC_DEVICE,
    .bcdUSB = 0x0200,
    .bDeviceClass = 0x00,          /* class defined at interface level */
    .bDeviceSubClass = 0x00,
    .bDeviceProtocol = 0x00,
    .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor = 0x303a,            /* Espressif; host card_usb default */
    .idProduct = 0x8000,
    .bcdDevice = 0x0100,
    .iManufacturer = 0x01,
    .iProduct = 0x02,
    .iSerialNumber = 0x03,
    .bNumConfigurations = 0x01,
};

enum { ITF_VENDOR = 0, ITF_NUM_TOTAL };
enum { EPNUM_OUT = 0x01, EPNUM_IN = 0x81 };
#define CONFIG_TOTAL_LEN (TUD_CONFIG_DESC_LEN + TUD_VENDOR_DESC_LEN)

static const uint8_t s_cfg_desc[] = {
    TUD_CONFIG_DESCRIPTOR(1, ITF_NUM_TOTAL, 0, CONFIG_TOTAL_LEN, 0, 100),
    TUD_VENDOR_DESCRIPTOR(ITF_VENDOR, 0, EPNUM_OUT, EPNUM_IN, 64),
};

static const char *s_str_desc[] = {
    (const char[]){ 0x09, 0x04 },  /* 0: langid */
    "xuruoyu",                     /* 1: manufacturer */
    "bypass-reader SD bridge",     /* 2: product */
    "vusd-0001",                   /* 3: serial */
};

esp_err_t vusb_bridge_start(sdmmc_card_t *card)
{
    s_card = card;
    s_sector_count = (uint32_t)(card->csd.capacity > 0xFFFFFFFFull ? 0xFFFFFFFFull : card->csd.capacity);
    if (!s_buf) s_buf = heap_caps_malloc(VUSB_MAX_XFER_SECTORS * VUSB_SECTOR_SIZE, MALLOC_CAP_8BIT);
    if (!s_buf) return ESP_ERR_NO_MEM;
    s_sector_count = (uint32_t)card->csd.capacity;

    tinyusb_config_t cfg = {
        .device_descriptor = &s_dev_desc,
        .string_descriptor = s_str_desc,
        .string_descriptor_count = sizeof(s_str_desc) / sizeof(s_str_desc[0]),
        .external_phy = false,
        .configuration_descriptor = s_cfg_desc,
    };
    vusb_reset_state();
    esp_err_t err = tinyusb_driver_install(&cfg);
    if (err != ESP_OK) { ESP_LOGE(TAG, "tinyusb_driver_install: %s", esp_err_to_name(err)); return err; }
    ESP_LOGI(TAG, "vusb bridge up: %u sectors, 0x303a:0x8000 iface 0xFF", (unsigned)s_sector_count);
    return ESP_OK;
}
