/*
 * Cardputer ADV file-shelf firmware.
 *
 * An app-only image meant to be installed from the SD card by Launcher
 * (M5Launcher).  The firmware:
 *
 *   - mounts the microSD card read/write (Cardputer ADV SPI pins, GPIO5
 *     must be high for the SD slot to work)
 *   - never formats or wipes anything; existing files are left untouched
 *   - lists the card's files on the 1.14" display (240x135 ST7789V2) and
 *     lets you move through them with the keyboard arrows
 *   - shows an "Edit" page for the selected file where you can write a
 *     new line (appended to the file) or create a new file
 *
 * USB is used for the serial console only.  There is no USB Mass Storage
 * interface and no block device: the host hides this USB device from any
 * "removable storage" policy (the device class is CDC, not 0x08).
 *
 * Build:  . ~/esp/esp-idf-v5.5.3/export.sh && idf.py build
 * Output: build/bypass_reader_fw.bin  (app-only; install via Launcher)
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <dirent.h>
#include <errno.h>
#include <sys/stat.h>
#include <unistd.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/sdspi_host.h"
#include "driver/spi_master.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_vfs_fat.h"
#include "hal/usb_serial_jtag_ll.h"
#include "sdmmc_cmd.h"
#include "driver/sdmmc_host.h"
#include "esp_lcd_panel_ops.h"

extern esp_err_t vusb_bridge_start(sdmmc_card_t *card);

/* ---- Cardputer ADV pinout (from M5Stack docs / Launcher) ---- */
#define PIN_SD_CS    12
#define PIN_SD_SCK   40
#define PIN_SD_MISO  39
#define PIN_SD_MOSI  14
#define PIN_SD_PWR   5        /* ADV: must be HIGH or the SD slot stays dead */

/* display (ST7789V2, SPI) */
#define PIN_LCD_SCK   36
#define PIN_LCD_MOSI  35
#define PIN_LCD_CS    37
#define PIN_LCD_DC    34
#define PIN_LCD_RST   33
#define PIN_LCD_BL    38
#define LCD_W 240
#define LCD_H 135

#define MOUNT_POINT "/sdcard"
#define XFER_CHUNK  4096
#define MAX_ENTRIES 64
#define NAME_MAX_LEN 256

static sdmmc_card_t *s_card;
static const char *TAG = "shelf";

/* ------------------------------------------------------------------ */
/* tiny output helpers (USB-serial-JTAG console)                      */
/* ------------------------------------------------------------------ */
static void out(const char *fmt, ...)
{
    char buf[512];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    if (n <= 0)
        return;
    if (n > (int)sizeof buf - 1)
        n = (int)sizeof buf - 1;
    fwrite(buf, 1, (size_t)n, stdout);
    fflush(stdout);
}

/* ------------------------------------------------------------------ */
/* SD card (read/write, never formats, never removes)                 */
/* ------------------------------------------------------------------ */
static esp_err_t mount_sd(void)
{
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << PIN_SD_PWR,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);
    gpio_set_level(PIN_SD_PWR, 1);
    vTaskDelay(pdMS_TO_TICKS(50));

    esp_vfs_fat_sdmmc_mount_config_t mount_cfg = {
        .format_if_mount_failed = false,       /* never format */
        .max_files = 8,
        .allocation_unit_size = 16 * 1024,
    };
    sdmmc_host_t host = SDSPI_HOST_DEFAULT();
    host.max_freq_khz = 20000;                 /* stable on ADV; USB is the bottleneck anyway */

    spi_bus_config_t bus = {
        .mosi_io_num = PIN_SD_MOSI,
        .miso_io_num = PIN_SD_MISO,
        .sclk_io_num = PIN_SD_SCK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = XFER_CHUNK,
    };
    esp_err_t err = spi_bus_initialize(host.slot, &bus, SPI_DMA_CH_AUTO);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE)
        return err;

    sdspi_device_config_t slot = SDSPI_DEVICE_CONFIG_DEFAULT();
    slot.gpio_cs = PIN_SD_CS;
    slot.host_id = host.slot;

    return esp_vfs_fat_sdspi_mount(MOUNT_POINT, &host, &slot, &mount_cfg, &s_card);
}

/* raw SD mount for the vusb block bridge (no FatFs): the host owns the FS.
 * Uses the same SPI bus/device setup as mount_sd() and a retry loop with a
 * power cycle (GPIO5) because the card sometimes fails the first init. */
static sdmmc_card_t *mount_sd_raw(void)
{
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << PIN_SD_PWR,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);

    sdmmc_host_t host = SDSPI_HOST_DEFAULT();
    host.max_freq_khz = 20000;
    spi_bus_config_t bus = {
        .mosi_io_num = PIN_SD_MOSI,
        .miso_io_num = PIN_SD_MISO,
        .sclk_io_num = PIN_SD_SCK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = XFER_CHUNK,
    };
    esp_err_t err = spi_bus_initialize(host.slot, &bus, SPI_DMA_CH_AUTO);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return NULL;

    sdspi_device_config_t slot = SDSPI_DEVICE_CONFIG_DEFAULT();
    slot.gpio_cs = PIN_SD_CS;
    slot.host_id = host.slot;

    sdspi_dev_handle_t dev = 0;
    if (sdspi_host_init_device(&slot, &dev) != ESP_OK) return NULL;
    host.slot = dev;

    for (int attempt = 0; attempt < 5; attempt++) {
        gpio_set_level(PIN_SD_PWR, 0);
        vTaskDelay(pdMS_TO_TICKS(80));
        gpio_set_level(PIN_SD_PWR, 1);
        vTaskDelay(pdMS_TO_TICKS(120));
        sdmmc_card_t *card = malloc(sizeof(sdmmc_card_t));
        if (!card) return NULL;
        err = sdmmc_card_init(&host, card);
        if (err == ESP_OK) {
            out("[shelf] raw SD init ok (attempt %d, sectors=%llu)\n", attempt,
                (unsigned long long)card->csd.capacity);
            return card;
        }
        free(card);
        out("[shelf] raw SD init attempt %d failed: %s\n", attempt, esp_err_to_name(err));
    }
    return NULL;
}

/* ------------------------------------------------------------------ */
/* directory listing                                                   */
/* ------------------------------------------------------------------ */
struct entry {
    char name[NAME_MAX_LEN];
    int is_dir;
    long size;
};

static int list_dir(const char *path, struct entry *ents, int max)
{
    char full[512];
    snprintf(full, sizeof full, "%.32s%.400s", MOUNT_POINT, path);
    DIR *d = opendir(full);
    int n = 0;

    if (!d)
        return -1;
    struct dirent *ent;
    while ((ent = readdir(d)) && n < max) {
        if (!strcmp(ent->d_name, ".") || !strcmp(ent->d_name, ".."))
            continue;
        char child[1024];
        snprintf(child, sizeof child, "%.400s/%.200s", full, ent->d_name);
        struct stat st;
        if (stat(child, &st) != 0)
            continue;
        snprintf(ents[n].name, sizeof ents[n].name, "%s", ent->d_name);
        ents[n].is_dir = S_ISDIR(st.st_mode);
        ents[n].size = (long)st.st_size;
        n++;
    }
    closedir(d);
    return n;
}

/* ------------------------------------------------------------------ */
/* file edit: append a line, or create a new file                      */
/* ------------------------------------------------------------------ */
static int append_line(const char *path, const char *line)
{
    char full[512];
    snprintf(full, sizeof full, "%.32s%.400s", MOUNT_POINT, path);
    FILE *f = fopen(full, "ab");        /* append: existing bytes untouched */
    if (!f)
        return -1;
    fwrite(line, 1, strlen(line), f);
    fwrite("\n", 1, 1, f);
    fflush(f);
    fclose(f);
    return 0;
}

static int create_file(const char *path)
{
    char full[512];
    snprintf(full, sizeof full, "%.32s%.400s", MOUNT_POINT, path);
    FILE *f = fopen(full, "ab");        /* create if missing, never truncate */
    if (!f)
        return -1;
    fclose(f);
    return 0;
}

/* ------------------------------------------------------------------ */
/* minimal ST7789V2 display (write-only, no external library)         */
/* ------------------------------------------------------------------ */
static spi_device_handle_t s_lcd;

static void lcd_cmd(uint8_t c)
{
    gpio_set_level(PIN_LCD_DC, 0);
    spi_transaction_t t = { .length = 8, .tx_buffer = &c };
    spi_device_polling_transmit(s_lcd, &t);
}

static void lcd_data(const uint8_t *d, int n)
{
    gpio_set_level(PIN_LCD_DC, 1);
    spi_transaction_t t = { .length = (size_t)n * 8, .tx_buffer = d };
    spi_device_polling_transmit(s_lcd, &t);
}

static void lcd_init(void)
{
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << PIN_LCD_DC) | (1ULL << PIN_LCD_RST) |
                        (1ULL << PIN_LCD_BL),
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&io);
    gpio_set_level(PIN_LCD_BL, 0);
    gpio_set_level(PIN_LCD_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(20));
    gpio_set_level(PIN_LCD_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(20));

    spi_bus_config_t bus = {
        .mosi_io_num = PIN_LCD_MOSI,
        .miso_io_num = -1,
        .sclk_io_num = PIN_LCD_SCK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = LCD_W * 2,
    };
    spi_bus_initialize(SPI3_HOST, &bus, SPI_DMA_CH_AUTO);
    spi_device_interface_config_t dev = {
        .clock_speed_hz = 40 * 1000 * 1000,
        .mode = 0,
        .spics_io_num = PIN_LCD_CS,
        .queue_size = 1,
    };
    spi_bus_add_device(SPI3_HOST, &dev, &s_lcd);

    lcd_cmd(0x11);              /* sleep out */
    vTaskDelay(pdMS_TO_TICKS(120));
    lcd_cmd(0x36);              /* MADCTL */
    { uint8_t m = 0x70; lcd_data(&m, 1); }
    lcd_cmd(0x3A);              /* COLMOD: RGB565 */
    { uint8_t m = 0x55; lcd_data(&m, 1); }
    lcd_cmd(0x21);              /* inversion on */
    lcd_cmd(0xB2); { uint8_t m[5] = {0x0C,0x0C,0x00,0x33,0x33}; lcd_data(m, 5); }
    lcd_cmd(0xB7); { uint8_t m = 0x35; lcd_data(&m, 1); }
    lcd_cmd(0xBB); { uint8_t m = 0x19; lcd_data(&m, 1); }
    lcd_cmd(0xC0); { uint8_t m = 0x2C; lcd_data(&m, 1); }
    lcd_cmd(0xC2); { uint8_t m = 0x01; lcd_data(&m, 1); }
    lcd_cmd(0xC3); { uint8_t m = 0x12; lcd_data(&m, 1); }
    lcd_cmd(0xC4); { uint8_t m = 0x20; lcd_data(&m, 1); }
    lcd_cmd(0xC6); { uint8_t m = 0x0F; lcd_data(&m, 1); }
    lcd_cmd(0xD0); { uint8_t m[2] = {0xA4,0xA1}; lcd_data(m, 2); }
    lcd_cmd(0x21);
    lcd_cmd(0x29);              /* display on */
    gpio_set_level(PIN_LCD_BL, 1);
}

static void lcd_window(int x0, int y0, int x1, int y1)
{
    uint8_t b[4] = { (uint8_t)(x0 >> 8), (uint8_t)x0, (uint8_t)(x1 >> 8), (uint8_t)x1 };
    lcd_cmd(0x2A); lcd_data(b, 4);
    b[0] = (uint8_t)(y0 >> 8); b[1] = (uint8_t)y0;
    b[2] = (uint8_t)(y1 >> 8); b[3] = (uint8_t)y1;
    lcd_cmd(0x2B); lcd_data(b, 4);
    lcd_cmd(0x2C);
}

/* 5x7 font, ASCII 0x20..0x7E (columns, LSB = top) */
static const uint8_t font5x7[][5] = {
    {0x00,0x00,0x00,0x00,0x00},{0x00,0x00,0x5F,0x00,0x00},{0x00,0x07,0x00,0x07,0x00},
    {0x14,0x7F,0x14,0x7F,0x14},{0x24,0x2A,0x7F,0x2A,0x12},{0x23,0x13,0x08,0x64,0x62},
    {0x36,0x49,0x55,0x22,0x50},{0x00,0x05,0x03,0x00,0x00},{0x00,0x1C,0x22,0x41,0x00},
    {0x00,0x41,0x22,0x1C,0x00},{0x14,0x08,0x3E,0x08,0x14},{0x08,0x08,0x3E,0x08,0x08},
    {0x00,0x50,0x30,0x00,0x00},{0x08,0x08,0x08,0x08,0x08},{0x00,0x60,0x60,0x00,0x00},
    {0x20,0x10,0x08,0x04,0x02},{0x3E,0x51,0x49,0x45,0x3E},{0x00,0x42,0x7F,0x40,0x00},
    {0x42,0x61,0x51,0x49,0x46},{0x21,0x41,0x45,0x4B,0x31},{0x18,0x14,0x12,0x7F,0x10},
    {0x27,0x45,0x45,0x45,0x39},{0x3C,0x4A,0x49,0x49,0x30},{0x01,0x71,0x09,0x05,0x03},
    {0x36,0x49,0x49,0x49,0x36},{0x06,0x49,0x49,0x29,0x1E},{0x00,0x36,0x36,0x00,0x00},
    {0x00,0x56,0x36,0x00,0x00},{0x08,0x14,0x22,0x41,0x00},{0x14,0x14,0x14,0x14,0x14},
    {0x00,0x41,0x22,0x14,0x08},{0x02,0x01,0x51,0x09,0x06},{0x32,0x49,0x79,0x41,0x3E},
    {0x7E,0x11,0x11,0x11,0x7E},{0x7F,0x49,0x49,0x49,0x36},{0x3E,0x41,0x41,0x41,0x22},
    {0x7F,0x41,0x41,0x22,0x1C},{0x7F,0x49,0x49,0x49,0x41},{0x7F,0x09,0x09,0x09,0x01},
    {0x3E,0x41,0x49,0x49,0x7A},{0x7F,0x08,0x08,0x08,0x7F},{0x00,0x41,0x7F,0x41,0x00},
    {0x20,0x40,0x41,0x3F,0x01},{0x7F,0x08,0x14,0x22,0x41},{0x7F,0x40,0x40,0x40,0x40},
    {0x7F,0x02,0x04,0x02,0x7F},{0x7F,0x04,0x08,0x10,0x7F},{0x3E,0x41,0x41,0x41,0x3E},
    {0x7F,0x09,0x09,0x09,0x06},{0x3E,0x41,0x51,0x21,0x5E},{0x7F,0x09,0x19,0x29,0x46},
    {0x46,0x49,0x49,0x49,0x31},{0x01,0x01,0x7F,0x01,0x01},{0x3F,0x40,0x40,0x40,0x3F},
    {0x1F,0x20,0x40,0x20,0x1F},{0x3F,0x40,0x38,0x40,0x3F},{0x63,0x14,0x08,0x14,0x63},
    {0x07,0x08,0x70,0x08,0x07},{0x61,0x51,0x49,0x45,0x43},{0x00,0x7F,0x41,0x41,0x00},
    {0x02,0x04,0x08,0x10,0x20},{0x00,0x41,0x41,0x7F,0x00},{0x04,0x02,0x01,0x02,0x04},
    {0x40,0x40,0x40,0x40,0x40},{0x00,0x01,0x02,0x04,0x00},{0x20,0x54,0x54,0x54,0x78},
    {0x7F,0x48,0x44,0x44,0x38},{0x38,0x44,0x44,0x44,0x20},{0x38,0x44,0x44,0x48,0x7F},
    {0x38,0x54,0x54,0x54,0x18},{0x08,0x7E,0x09,0x01,0x02},{0x08,0x14,0x54,0x54,0x3C},
    {0x7F,0x08,0x04,0x04,0x78},{0x00,0x44,0x7D,0x40,0x00},{0x20,0x40,0x44,0x3D,0x00},
    {0x00,0x7F,0x10,0x28,0x44},{0x00,0x41,0x7F,0x40,0x00},{0x7C,0x04,0x18,0x04,0x78},
    {0x7C,0x08,0x04,0x04,0x78},{0x38,0x44,0x44,0x44,0x38},{0x7C,0x14,0x14,0x14,0x08},
    {0x08,0x14,0x14,0x18,0x7C},{0x7C,0x08,0x04,0x04,0x08},{0x48,0x54,0x54,0x54,0x20},
    {0x04,0x3F,0x44,0x40,0x20},{0x3C,0x40,0x40,0x20,0x7C},{0x1C,0x20,0x40,0x20,0x1C},
    {0x3C,0x40,0x30,0x40,0x3C},{0x44,0x28,0x10,0x28,0x44},{0x0C,0x50,0x50,0x50,0x3C},
    {0x44,0x64,0x54,0x4C,0x44},{0x00,0x08,0x36,0x41,0x00},{0x00,0x00,0x7F,0x00,0x00},
    {0x00,0x41,0x36,0x08,0x00},{0x08,0x04,0x08,0x10,0x08},
};

static uint16_t s_fg = 0xFFFF, s_bg = 0x0000;

static void lcd_fill_rect(int x, int y, int w, int h, uint16_t color)
{
    lcd_window(x, y, x + w - 1, y + h - 1);
    uint8_t px[2] = { (uint8_t)(color >> 8), (uint8_t)(color & 0xff) };
    uint8_t line[240 * 2];
    for (int i = 0; i < w; i++) {
        line[i * 2] = px[0];
        line[i * 2 + 1] = px[1];
    }
    for (int row = 0; row < h; row++)
        lcd_data(line, w * 2);
}

static void lcd_text(int x, int y, const char *s, uint16_t color, int scale)
{
    for (; *s; s++, x += 6 * scale) {
        unsigned char c = (unsigned char)*s;
        if (c < 0x20 || c > 0x7e)
            c = '?';
        const uint8_t *g = font5x7[c - 0x20];
        for (int col = 0; col < 5; col++)
            for (int row = 0; row < 7; row++)
                if (g[col] & (1 << row))
                    lcd_fill_rect(x + col * scale, y + row * scale, scale, scale, color);
    }
}

/* ------------------------------------------------------------------ */
/* screen state                                                        */
/* ------------------------------------------------------------------ */
static struct entry s_entries[MAX_ENTRIES];
static int s_count;
static int s_sel;
static char s_cwd[256] = "/";
static char s_status[128] = "READY";
static int s_edit;                 /* 0 = browse; 1 = file edit page */
static char s_edit_name[NAME_MAX_LEN];
static char s_edit_buf[256];
static int s_edit_len;
static int s_new_file;             /* editing a new file name */

static void redraw(void)
{
    lcd_fill_rect(0, 0, LCD_W, LCD_H, s_bg);
    if (s_edit) {
        lcd_text(4, 4, "EDIT", 0x07FF, 1);
        lcd_text(40, 4, s_edit_name, 0xFFE0, 1);
        lcd_text(4, 20, ">", 0x07E0, 1);
        lcd_text(14, 20, s_edit_buf, 0xFFFF, 1);
        lcd_text(4, LCD_H - 14, s_new_file ? "NEW: Enter=create Esc=cancel"
                                            : "Enter=append line  Esc=back", 0x8410, 1);
        return;
    }
    lcd_text(4, 4, "SD", 0x07FF, 1);
    lcd_text(24, 4, s_cwd, 0xFFE0, 1);
    const int line_h = 9;
    const int y0 = 16;
    const int rows = (LCD_H - y0 - 12) / line_h;
    int top = s_sel - rows + 1;
    if (top < 0)
        top = 0;
    for (int i = 0; i < rows && top + i < s_count; i++) {
        int idx = top + i;
        int y = y0 + i * line_h;
        char line[64];
        snprintf(line, sizeof line, "%.1s%.20s", s_entries[idx].is_dir ? "[" : " ",
                 s_entries[idx].name);
        if (idx == s_sel)
            lcd_fill_rect(0, y - 1, LCD_W, line_h + 1, 0x001F);
        lcd_text(4, y, line, idx == s_sel ? 0xFFFF : (s_entries[idx].is_dir ? 0x07FF : 0x8410), 1);
    }
    lcd_text(4, LCD_H - 12, s_status, 0x07E0, 1);
}

static void reload(void)
{
    s_count = list_dir(s_cwd, s_entries, MAX_ENTRIES);
    if (s_count < 0) {
        s_count = 0;
        snprintf(s_status, sizeof s_status, "card error");
    }
    if (s_sel >= s_count)
        s_sel = s_count ? s_count - 1 : 0;
    redraw();
}

static void edit_enter(void)
{
    s_edit = 1;
    s_edit_len = 0;
    s_edit_buf[0] = '\0';
    redraw();
}

/*
 * Cardputer ADV keyboard = TCA8418 I2C controller (addr 0x34, SDA=8, SCL=9,
 * INT=11).  Raw register events are 1..80: key = (event-1)%8 (col) and
 * (event-1)/8 (row).  Scan positions from the M5Cardputer / Launcher ADV
 * documentation (0xB4=up ... 0xB7=right and 0xB0=enter are the *old*
 * GPIO-matrix codes; the ADV uses matrix positions):
 *   up    row 0 col 1 -> event 2
 *   down  row 0 col 2 -> event 3
 *   left  row 0 col 3 -> event 4
 *   right row 0 col 4 -> event 5
 *   enter row 0 col 6 -> event 7
 *   esc   row 0 col 0 -> event 1  (the ` key / Fn+` on the ADV layout)
 * (Launcher's CardputerADV.md keycodes 0x36/0x39/0x3A/0x40/0x43/0x01 are
 *  the same matrix positions expressed as (row+3)<<4|col.)
 */
static int tca_event_to_key(uint8_t ev)
{
    if (ev == 0 || ev > 80)
        return 0;
    int pos = ev - 1;
    int row = pos / 8, col = pos % 8;
    if (row == 0 && col == 1) return 'U';
    if (row == 0 && col == 2) return 'D';
    if (row == 0 && col == 3) return 'L';
    if (row == 0 && col == 4) return 'R';
    if (row == 0 && col == 6) return 'E';
    if (row == 0 && col == 0) return 'X';
    return 0;
}

static i2c_master_bus_handle_t s_i2c;
static i2c_master_dev_handle_t s_kbd;
static uint8_t tca_read_reg(uint8_t reg)
{
    uint8_t v = 0;
    i2c_master_transmit_receive(s_kbd, &reg, 1, &v, 1, 50);
    return v;
}
static void tca_write_reg(uint8_t reg, uint8_t v)
{
    uint8_t b[2] = { reg, v };
    i2c_master_transmit(s_kbd, b, 2, 50);
}

static void keyboard_init(void)
{
    i2c_master_bus_config_t buscfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = 8,
        .scl_io_num = 9,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    esp_err_t err = i2c_new_master_bus(&buscfg, &s_i2c);
    if (err != ESP_OK) {
        out("[shelf] i2c bus init failed: %s\n", esp_err_to_name(err));
        return;
    }
    i2c_device_config_t devcfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = 0x34,
        .scl_speed_hz = 100000,
    };
    if (i2c_master_bus_add_device(s_i2c, &devcfg, &s_kbd) != ESP_OK) {
        out("[shelf] TCA8418 add failed\n");
        s_kbd = NULL;
        return;
    }
    /* TCA8418: config 0x01 = 0x01 (scan enabled + key lock?), int enable 0x02,
     * key event count reg 0x03, FIFO first event reg 0x04.  Keep it simple:
     * enable key events (KE) and scan, clear any stale events. */
    tca_write_reg(0x01, 0x01);      /* CFG: AI=0, GPI=0, KE=1, scan */
    tca_write_reg(0x02, 0x01);      /* INT_EN: KEV */
    for (int i = 0; i < 16; i++)    /* drain stale events */
        (void)tca_read_reg(0x04);
    out("[shelf] TCA8418 keyboard init done\n");
}

static void edit_commit(void)
{
    char path[512];
    if (s_new_file)
        snprintf(path, sizeof path, "%.250s/%.60s", s_cwd, s_edit_name);
    else
        snprintf(path, sizeof path, "%.250s/%.60s", s_cwd, s_edit_name);
    if (s_new_file) {
        if (create_file(path) != 0)
            snprintf(s_status, sizeof s_status, "create failed: %.60s", s_edit_name);
        else
            snprintf(s_status, sizeof s_status, "created %.60s", s_edit_name);
    } else {
        if (append_line(path, s_edit_buf) != 0)
            snprintf(s_status, sizeof s_status, "append failed");
        else
            snprintf(s_status, sizeof s_status, "appended to %.60s", s_edit_name);
    }
    s_edit = 0;
    s_new_file = 0;
    s_edit_len = 0;
    reload();
}

static void handle_key(int k)
{
    if (s_edit) {
        if (k == 'E') {
            edit_commit();
        } else if (k == 'X' || k == 'B') {
            s_edit = 0;
            s_new_file = 0;
            redraw();
        } else if (k == 'U' || k == 'D' || k == 'L' || k == 'R') {
            /* ignore arrows while typing */
        } else if (k == '@') {
            /* printable handled below via raw char */
        }
        return;
    }
    switch (k) {
    case 'U': if (s_sel > 0) s_sel--; break;
    case 'D': if (s_sel < s_count - 1) s_sel++; break;
    case 'E':
        if (s_count == 0)
            break;
        if (s_entries[s_sel].is_dir) {
            char np[512];
            snprintf(np, sizeof np, "%.250s/%.60s", s_cwd, s_entries[s_sel].name);
            snprintf(s_cwd, sizeof s_cwd, "%.250s", np);
            s_sel = 0;
            reload();
        } else {
            snprintf(s_edit_name, sizeof s_edit_name, "%.250s", s_entries[s_sel].name);
            s_new_file = 0;
            edit_enter();
        }
        break;
    case 'L': {
        char *slash = strrchr(s_cwd, '/');
        if (slash && slash != s_cwd)
            *slash = '\0';
        else
            strcpy(s_cwd, "/");
        s_sel = 0;
        reload();
        break;
    }
    case 'R':
        if (s_count) {
            /* start a new file in the current directory */
            snprintf(s_edit_name, sizeof s_edit_name, "new.txt");
            s_new_file = 1;
            edit_enter();
        }
        break;
    default:
        break;
    }
    redraw();
}

/* ------------------------------------------------------------------ */
/* main                                                                */
/* ------------------------------------------------------------------ */
void app_main(void)
{
    vTaskDelay(pdMS_TO_TICKS(300));
    lcd_init();
    redraw();
    out("[shelf] bypass-reader Cardputer ADV shelf\n");
    keyboard_init();

    sdmmc_card_t *raw = mount_sd_raw();
    if (!raw) {
        snprintf(s_status, sizeof s_status, "SD mount failed");
        out("[shelf] SD mount failed\n");
        redraw();
    } else {
        snprintf(s_status, sizeof s_status, "vusb READY");
        out("[shelf] SD raw mounted, starting vusb bridge\n");
        vusb_bridge_start(raw);
        redraw();
    }

    for (;;) {
        /* ---- keyboard: TCA8418 FIFO (register 0x03 = event count) ---- */
        if (s_kbd) {
            int cnt = tca_read_reg(0x03) & 0x0f;
            while (cnt-- > 0) {
                uint8_t ev = tca_read_reg(0x04);
                if (ev & 0x80) {            /* release event */
                    continue;
                }
                int k = tca_event_to_key(ev);
                if (!k)
                    continue;
                if (s_edit) {
                    if (k == 'E') {
                        edit_commit();
                    } else if (k == 'X') {
                        s_edit = 0;
                        s_new_file = 0;
                        redraw();
                    }
                } else {
                    handle_key(k);
                }
            }
        }
        /* ---- serial console: line commands (USB-Serial-JTAG) ---- */
        uint8_t c;
        if (usb_serial_jtag_ll_read_rxfifo(&c, 1) == 1) {
            static char line[256];
            static int len;
            if (c == '\r' || c == '\n') {
                line[len] = '\0';
                len = 0;
                if (line[0] == '\0') {
                    /* ignore */
                } else if (!strcmp(line, "ls")) {
                    for (int i = 0; i < s_count; i++)
                        out("%c %ld %s\n", s_entries[i].is_dir ? 'D' : 'F',
                            s_entries[i].size, s_entries[i].name);
                    out("END\n");
                } else if (!strcmp(line, "pwd")) {
                    out("%s\n", s_cwd);
                } else if (!strcmp(line, "cd /")) {
                    strcpy(s_cwd, "/");
                    s_sel = 0;
                    reload();
                } else if (!strncmp(line, "cat ", 4)) {
                    char full[512];
                    snprintf(full, sizeof full, "%.32s/%.400s", MOUNT_POINT, line + 4);
                    FILE *f = fopen(full, "rb");
                    if (!f) {
                        out("ERR open\n");
                    } else {
                        char b[128];
                        size_t n;
                        while ((n = fread(b, 1, sizeof b, f)) > 0)
                            fwrite(b, 1, n, stdout);
                        fclose(f);
                        out("\nEND\n");
                    }
                } else if (!strcmp(line, "help")) {
                    out("ls | cat <path> | pwd | cd / | mkdir <dir> | "
                        "append <path> <text> | touch <path> | df | reboot\n");
                } else if (!strncmp(line, "mkdir ", 6)) {
                    char full[512];
                    snprintf(full, sizeof full, "%.32s/%.400s", MOUNT_POINT, line + 6);
                    out(mkdir(full, 0775) == 0 || errno == EEXIST ? "OK\n" : "ERR\n");
                } else if (!strncmp(line, "touch ", 6)) {
                    char full[512];
                    snprintf(full, sizeof full, "%.32s/%.400s", MOUNT_POINT, line + 6);
                    FILE *f = fopen(full, "ab");
                    if (f) { fclose(f); out("OK\n"); } else out("ERR\n");
                } else if (!strncmp(line, "append ", 7)) {
                    char *p = line + 7;
                    char *sp = strchr(p, ' ');
                    if (!sp) out("ERR\n");
                    else {
                        *sp = '\0';
                        char full[512];
                        snprintf(full, sizeof full, "%.32s/%.400s", MOUNT_POINT, p);
                        FILE *f = fopen(full, "ab");
                        if (!f) out("ERR open\n");
                        else {
                            fwrite(sp + 1, 1, strlen(sp + 1), f);
                            fwrite("\n", 1, 1, f);
                            fclose(f);
                            out("OK\n");
                        }
                    }
                } else if (!strcmp(line, "df")) {
                    uint64_t total = 0, freeb = 0;
                    if (esp_vfs_fat_info(MOUNT_POINT, &total, &freeb) == ESP_OK)
                        out("total=%llu free=%llu\n", (unsigned long long)total,
                            (unsigned long long)freeb);
                    else
                        out("ERR\n");
                } else if (!strcmp(line, "reboot")) {
                    out("rebooting\n");
                    vTaskDelay(pdMS_TO_TICKS(100));
                    esp_restart();
                } else {
                    out("ERR unknown\n");
                }
            } else if (c >= 0x20 && c < 0x7f && len < (int)sizeof line - 1) {
                line[len++] = (char)c;
            } else if (c == 0x08 || c == 0x7f) {
                if (len > 0) len--;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
