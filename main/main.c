#include <string.h>
#include <time.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_event.h"
#include "esp_wifi.h"
#include "nvs_flash.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_system.h"
#include <hap.h>
#include <hap_apple_servs.h>
#include <hap_apple_chars.h>

#include VARIANT_HEADER

#if HAS_TM1652
#include "esp_sntp.h"
#include "driver/uart.h"
#endif

#if HAS_WEATHER
#include "esp_http_client.h"
#include "esp_crt_bundle.h"
#include "cJSON.h"
#endif

#if HAS_OLED || HAS_BME280
#include "driver/i2c.h"
#endif

#if HAS_MQ135
#include "esp_adc/adc_oneshot.h"
#endif

#define TAG "hk"

/* ── Debug state ─────────────────────────────────────────────── */
static char g_ip[24] = "---";

#if HAS_RELAYS
static bool g_relay_on[8] = {false};
#endif

#if HAS_WEATHER
static struct {
    bool   valid;
    int    temp, tmax, tmin, wind, code;
    time_t updated;
} g_wx;

static const char *wx_code_text(int c);
#endif

/* ── WiFi ────────────────────────────────────────────────────── */

static void wifi_event_handler(void *arg, esp_event_base_t base,
                                int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        ESP_LOGW(TAG, "WiFi lost, reconnecting…");
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e = data;
        snprintf(g_ip, sizeof(g_ip), IPSTR, IP2STR(&e->ip_info.ip));
        ESP_LOGI(TAG, "IP: %s", g_ip);
    }
}

static void wifi_init(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event_handler, NULL));

    wifi_config_t wc = {
        .sta = {
            .ssid     = CONFIG_WIFI_SSID,
            .password = CONFIG_WIFI_PASSWORD,
            .threshold.authmode = WIFI_AUTH_WPA2_PSK,
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wc));
    ESP_ERROR_CHECK(esp_wifi_start());
    esp_wifi_connect();
}

/* ── GPIO ────────────────────────────────────────────────────── */

#if HAS_RELAYS
static void gpio_relay_init(void)
{
    for (int i = 0; i < NUM_RELAYS; i++) {
        gpio_config_t c = {
            .pin_bit_mask = 1ULL << relay_pins[i],
            .mode         = GPIO_MODE_OUTPUT,
            .pull_up_en   = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type    = GPIO_INTR_DISABLE,
        };
        gpio_config(&c);
        gpio_set_level(relay_pins[i], RELAY_ACTIVE_LOW ? 1 : 0);
    }
    gpio_set_direction(STATUS_LED_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_level(STATUS_LED_GPIO, 0);
}
#endif

#if HAS_PRESENCE_SENSOR
static void gpio_presence_init(void)
{
    gpio_config_t c = {
        .pin_bit_mask = 1ULL << LD2410C_OUT_GPIO,
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&c);
}

static void ld2410c_uart_init(void)
{
    uart_config_t cfg = {
        .baud_rate  = LD2410C_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(LD2410C_UART_NUM, 256, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(LD2410C_UART_NUM, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(LD2410C_UART_NUM,
                                 LD2410C_TX_GPIO, LD2410C_RX_GPIO,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
}

static void ld2410c_set_unmanned_delay(uint16_t seconds)
{
    /* LD2410C binary protocol: FD FC FB FA | len(2LE) | cmd(2LE) + params | 04 03 02 01 */
    static const uint8_t enter_cfg[] = {
        0xFD, 0xFC, 0xFB, 0xFA, 0x04, 0x00,
        0xFF, 0x00, 0x01, 0x00,
        0x04, 0x03, 0x02, 0x01,
    };
    static const uint8_t exit_cfg[] = {
        0xFD, 0xFC, 0xFB, 0xFA, 0x02, 0x00,
        0xFE, 0x00,
        0x04, 0x03, 0x02, 0x01,
    };
    uint8_t set_range[] = {
        0xFD, 0xFC, 0xFB, 0xFA, 0x14, 0x00,
        0x60, 0x00,
        0x00, 0x00, 0x08, 0x00, 0x00, 0x00,  /* max moving gate = 8 */
        0x01, 0x00, 0x08, 0x00, 0x00, 0x00,  /* max static gate = 8 */
        0x02, 0x00, (uint8_t)(seconds & 0xFF), (uint8_t)(seconds >> 8), 0x00, 0x00,
        0x04, 0x03, 0x02, 0x01,
    };

    vTaskDelay(pdMS_TO_TICKS(1000)); /* sensor needs ~1 s after power-on */
    uart_write_bytes(LD2410C_UART_NUM, enter_cfg, sizeof(enter_cfg));
    vTaskDelay(pdMS_TO_TICKS(50));
    uart_write_bytes(LD2410C_UART_NUM, set_range, sizeof(set_range));
    vTaskDelay(pdMS_TO_TICKS(50));
    uart_write_bytes(LD2410C_UART_NUM, exit_cfg, sizeof(exit_cfg));
    ESP_LOGI(TAG, "LD2410C: unmanned delay set to %u s", seconds);
}
#endif

/* ── TM1652 display ──────────────────────────────────────────── */

#if HAS_TM1652
/*
 * Single-wire UART protocol: 19200 baud, 8 data bits, odd parity, 1 stop bit.
 * TX only — connect module DIO pin to TM1652_TX_GPIO.
 */

static const uint8_t seg7[10] = {
    0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F
};

static uint8_t tm1652_bright_byte(int level)
{
    uint8_t v = (uint8_t)(level - 1) & 0x0F;
    uint8_t r = 0;
    for (int i = 0; i < 4; i++) r |= ((v >> i) & 1) << (3 - i);
    return 0x10 | r;
}

static void tm1652_init_display(void)
{
    uart_config_t cfg = {
        .baud_rate  = 19200,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_ODD,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(TM1652_UART_NUM, 256, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(TM1652_UART_NUM, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(TM1652_UART_NUM, TM1652_TX_GPIO,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE,
                                 UART_PIN_NO_CHANGE));
    vTaskDelay(pdMS_TO_TICKS(10));

    uint8_t clear[5] = {0x08, 0, 0, 0, 0};
    uart_write_bytes(TM1652_UART_NUM, clear, 5);
    vTaskDelay(pdMS_TO_TICKS(10));

    uint8_t bright[2] = {0x18, tm1652_bright_byte(TM1652_BRIGHTNESS)};
    uart_write_bytes(TM1652_UART_NUM, bright, 2);
    vTaskDelay(pdMS_TO_TICKS(10));
}

static void tm1652_show_clock(int hour, int min, int sec)
{
    uint8_t h1 = (hour >= 10) ? seg7[hour / 10] : 0x00;
    uint8_t h2 = seg7[hour % 10] | (sec % 2 == 0 ? 0x80 : 0x00);
    uint8_t data[5] = {0x08, h1, h2, seg7[min / 10], seg7[min % 10]};
    uart_write_bytes(TM1652_UART_NUM, data, sizeof(data));
}
#endif /* HAS_TM1652 */

/* ── SSD1306 OLED ────────────────────────────────────────────── */

#if HAS_OLED

#define OLED_WIDTH  128
#define OLED_HEIGHT  64
#define OLED_PAGES  (OLED_HEIGHT / 8)

static uint8_t oled_buf[OLED_WIDTH * OLED_PAGES];

/* 5×7 font, column-major, bit 0 = top row, ASCII 32–90 */
static const uint8_t font5x7[59][5] = {
    {0x00,0x00,0x00,0x00,0x00}, /* ' ' */
    {0x00,0x00,0x5F,0x00,0x00}, /* '!' */
    {0x00,0x07,0x00,0x07,0x00}, /* '"' */
    {0x14,0x7F,0x14,0x7F,0x14}, /* '#' */
    {0x24,0x2A,0x7F,0x2A,0x12}, /* '$' */
    {0x23,0x13,0x08,0x64,0x62}, /* '%' */
    {0x36,0x49,0x55,0x22,0x50}, /* '&' */
    {0x00,0x05,0x03,0x00,0x00}, /* '\'' */
    {0x00,0x1C,0x22,0x41,0x00}, /* '(' */
    {0x00,0x41,0x22,0x1C,0x00}, /* ')' */
    {0x08,0x2A,0x1C,0x2A,0x08}, /* '*' */
    {0x08,0x08,0x3E,0x08,0x08}, /* '+' */
    {0x00,0x50,0x30,0x00,0x00}, /* ',' */
    {0x08,0x08,0x08,0x08,0x08}, /* '-' */
    {0x00,0x60,0x60,0x00,0x00}, /* '.' */
    {0x20,0x10,0x08,0x04,0x02}, /* '/' */
    {0x3E,0x51,0x49,0x45,0x3E}, /* '0' */
    {0x00,0x42,0x7F,0x40,0x00}, /* '1' */
    {0x42,0x61,0x51,0x49,0x46}, /* '2' */
    {0x21,0x41,0x45,0x4B,0x31}, /* '3' */
    {0x18,0x14,0x12,0x7F,0x10}, /* '4' */
    {0x27,0x45,0x45,0x45,0x39}, /* '5' */
    {0x3C,0x4A,0x49,0x49,0x30}, /* '6' */
    {0x01,0x71,0x09,0x05,0x03}, /* '7' */
    {0x36,0x49,0x49,0x49,0x36}, /* '8' */
    {0x06,0x49,0x49,0x29,0x1E}, /* '9' */
    {0x00,0x36,0x36,0x00,0x00}, /* ':' */
    {0x00,0x56,0x36,0x00,0x00}, /* ';' */
    {0x00,0x08,0x14,0x22,0x41}, /* '<' */
    {0x14,0x14,0x14,0x14,0x14}, /* '=' */
    {0x41,0x22,0x14,0x08,0x00}, /* '>' */
    {0x02,0x01,0x51,0x09,0x06}, /* '?' */
    {0x32,0x49,0x79,0x41,0x3E}, /* '@' */
    {0x7E,0x11,0x11,0x11,0x7E}, /* 'A' */
    {0x7F,0x49,0x49,0x49,0x36}, /* 'B' */
    {0x3E,0x41,0x41,0x41,0x22}, /* 'C' */
    {0x7F,0x41,0x41,0x22,0x1C}, /* 'D' */
    {0x7F,0x49,0x49,0x49,0x41}, /* 'E' */
    {0x7F,0x09,0x09,0x09,0x01}, /* 'F' */
    {0x3E,0x41,0x49,0x49,0x7A}, /* 'G' */
    {0x7F,0x08,0x08,0x08,0x7F}, /* 'H' */
    {0x00,0x41,0x7F,0x41,0x00}, /* 'I' */
    {0x20,0x40,0x41,0x3F,0x01}, /* 'J' */
    {0x7F,0x08,0x14,0x22,0x41}, /* 'K' */
    {0x7F,0x40,0x40,0x40,0x40}, /* 'L' */
    {0x7F,0x02,0x04,0x02,0x7F}, /* 'M' */
    {0x7F,0x04,0x08,0x10,0x7F}, /* 'N' */
    {0x3E,0x41,0x41,0x41,0x3E}, /* 'O' */
    {0x7F,0x09,0x09,0x09,0x06}, /* 'P' */
    {0x3E,0x41,0x51,0x21,0x5E}, /* 'Q' */
    {0x7F,0x09,0x19,0x29,0x46}, /* 'R' */
    {0x46,0x49,0x49,0x49,0x31}, /* 'S' */
    {0x01,0x01,0x7F,0x01,0x01}, /* 'T' */
    {0x3F,0x40,0x40,0x40,0x3F}, /* 'U' */
    {0x1F,0x20,0x40,0x20,0x1F}, /* 'V' */
    {0x7F,0x20,0x18,0x20,0x7F}, /* 'W' */
    {0x63,0x14,0x08,0x14,0x63}, /* 'X' */
    {0x07,0x08,0x70,0x08,0x07}, /* 'Y' */
    {0x61,0x51,0x49,0x45,0x43}, /* 'Z' */
};

static void oled_cmd(uint8_t c)
{
    uint8_t buf[2] = {0x00, c};
    i2c_master_write_to_device(OLED_I2C_PORT, OLED_I2C_ADDR,
                               buf, sizeof(buf), pdMS_TO_TICKS(100));
}

static void oled_flush(void)
{
    oled_cmd(0x21); oled_cmd(0); oled_cmd(127);
    oled_cmd(0x22); oled_cmd(0); oled_cmd(7);

    i2c_cmd_handle_t h = i2c_cmd_link_create();
    i2c_master_start(h);
    i2c_master_write_byte(h, (OLED_I2C_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(h, 0x40, true);
    i2c_master_write(h, oled_buf, sizeof(oled_buf), true);
    i2c_master_stop(h);
    i2c_master_cmd_begin(OLED_I2C_PORT, h, pdMS_TO_TICKS(500));
    i2c_cmd_link_delete(h);
}

static void oled_pixel(int x, int y)
{
    if (x < 0 || x >= OLED_WIDTH || y < 0 || y >= OLED_HEIGHT) return;
    oled_buf[(y / 8) * OLED_WIDTH + x] |= (1 << (y % 8));
}

static void oled_fill_rect(int x, int y, int w, int h)
{
    for (int py = y; py < y + h; py++)
        for (int px = x; px < x + w; px++)
            oled_pixel(px, py);
}

static void oled_char(int x, int y, char ch, int s)
{
    if (ch < 32 || ch > 90) ch = ' ';
    const uint8_t *g = font5x7[(uint8_t)ch - 32];
    for (int col = 0; col < 5; col++)
        for (int row = 0; row < 7; row++)
            if (g[col] & (1 << row))
                oled_fill_rect(x + col * s, y + row * s, s, s);
}

static void oled_str(int x, int y, const char *s, int scale)
{
    while (*s) { oled_char(x, y, *s++, scale); x += 6 * scale; }
}

static void oled_str_centered(int y, const char *s, int scale)
{
    int w = (int)strlen(s) * 6 * scale - scale;
    int x = (OLED_WIDTH - w) / 2;
    if (x < 0) x = 0;
    oled_str(x, y, s, scale);
}

static void oled_init(void)
{
    i2c_config_t conf = {
        .mode             = I2C_MODE_MASTER,
        .sda_io_num       = OLED_SDA_GPIO,
        .scl_io_num       = OLED_SCL_GPIO,
        .sda_pullup_en    = GPIO_PULLUP_ENABLE,
        .scl_pullup_en    = GPIO_PULLUP_ENABLE,
        .master.clk_speed = 400000,
    };
    ESP_ERROR_CHECK(i2c_param_config(OLED_I2C_PORT, &conf));
    ESP_ERROR_CHECK(i2c_driver_install(OLED_I2C_PORT, I2C_MODE_MASTER, 0, 0, 0));

    static const uint8_t init_seq[] = {
        0xAE,       /* display off */
        0xD5, 0x80, /* clock div */
        0xA8, 0x3F, /* multiplex ratio (63 = 64 rows) */
        0xD3, 0x00, /* display offset */
        0x40,       /* start line 0 */
        0x8D, 0x14, /* charge pump on */
        0x20, 0x00, /* horizontal addressing mode */
        0xA1,       /* segment remap */
        0xC8,       /* COM scan direction */
        0xDA, 0x12, /* COM pins */
        0x81, 0xCF, /* contrast */
        0xD9, 0xF1, /* pre-charge */
        0xDB, 0x40, /* VCOMH */
        0xA4,       /* display from RAM */
        0xA6,       /* normal (non-inverted) */
        0xAF,       /* display on */
    };
    for (size_t i = 0; i < sizeof(init_seq); i++) oled_cmd(init_seq[i]);
    memset(oled_buf, 0, sizeof(oled_buf));
    oled_flush();
}

#if HAS_WEATHER
static void oled_draw_weather(void)
{
    memset(oled_buf, 0, sizeof(oled_buf));
    char line[24];

    /* yellow zone: rows 0-15 */
    oled_str_centered(4, "COOPERSTOWN", 1);

    /* blue zone: rows 16-63 */
    if (!g_wx.valid) {
        oled_str_centered(36, "FETCHING", 1);
        return;
    }

    snprintf(line, sizeof(line), "%dF", g_wx.temp);
    oled_str_centered(17, line, 2);

    oled_str_centered(34, wx_code_text(g_wx.code), 1);

    snprintf(line, sizeof(line), "H:%d L:%d", g_wx.tmax, g_wx.tmin);
    oled_str_centered(43, line, 1);

    snprintf(line, sizeof(line), "WIND %dMPH", g_wx.wind);
    oled_str_centered(54, line, 1);
}
#endif /* HAS_WEATHER */

static TaskHandle_t oled_task_handle;

static void oled_task(void *arg)
{
    oled_flush();
    for (;;) {
#if HAS_WEATHER
        oled_draw_weather();
        oled_flush();
#endif
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(60 * 1000));
    }
}

#endif /* HAS_OLED */

/* ── Clock (NTP + timer) ─────────────────────────────────────── */

#if HAS_TM1652
static esp_timer_handle_t clock_timer;

static void clock_timer_cb(void *arg)
{
    time_t now;
    struct tm t;
    time(&now);
    localtime_r(&now, &t);
    if (t.tm_year < 120) return;
    tm1652_show_clock(t.tm_hour, t.tm_min, t.tm_sec);
}

static void sntp_init_eastern(void)
{
    setenv("TZ", "EST5EDT,M3.2.0,M11.1.0", 1);
    tzset();
    esp_sntp_setoperatingmode(SNTP_OPMODE_POLL);
    esp_sntp_setservername(0, "pool.ntp.org");
    esp_sntp_init();
}
#endif /* HAS_TM1652 */

/* ── HAP callbacks ───────────────────────────────────────────── */

static void blink_task(void *arg)
{
    for (int i = 0; i < 3; i++) {
        gpio_set_level(STATUS_LED_GPIO, 1);
        vTaskDelay(pdMS_TO_TICKS(200));
        gpio_set_level(STATUS_LED_GPIO, 0);
        vTaskDelay(pdMS_TO_TICKS(200));
    }
    vTaskDelete(NULL);
}

static int identify_cb(hap_acc_t *ha)
{
    xTaskCreate(blink_task, "blink", 1024, NULL, 2, NULL);
    return HAP_SUCCESS;
}

#if HAS_RELAYS
static int relay_write_cb(hap_write_data_t write_data[], int count,
                           void *serv_priv, void *write_priv)
{
    int idx = (int)(intptr_t)serv_priv;

    for (int i = 0; i < count; i++) {
        hap_write_data_t *wd = &write_data[i];
        if (!strcmp(hap_char_get_type_uuid(wd->hc), HAP_CHAR_UUID_ON)) {
            bool on = wd->val.b;
            gpio_set_level(relay_pins[idx], on ^ RELAY_ACTIVE_LOW);
            g_relay_on[idx] = on;
            hap_char_update_val(wd->hc, &wd->val);
            *(wd->status) = HAP_STATUS_SUCCESS;
            ESP_LOGI(TAG, "relay %d -> %s", idx, on ? "ON" : "OFF");
        } else {
            *(wd->status) = HAP_STATUS_RES_ABSENT;
        }
    }
    return HAP_SUCCESS;
}
#endif /* HAS_RELAYS */

static void hap_event_cb(hap_event_t event, void *data)
{
    (void)data;
    if (event == HAP_EVENT_CTRL_PAIRED)   ESP_LOGI(TAG, "paired");
    if (event == HAP_EVENT_CTRL_UNPAIRED) ESP_LOGI(TAG, "unpaired");
}

#if HAS_PRESENCE_SENSOR
static int occupancy_read_cb(hap_char_t *hc, hap_status_t *status_code,
                              void *serv_priv, void *read_priv)
{
    static bool g_presence = false;
    if (!strcmp(hap_char_get_type_uuid(hc), HAP_CHAR_UUID_OCCUPANCY_DETECTED)) {
        g_presence = gpio_get_level(LD2410C_OUT_GPIO);
        hap_val_t val = {.u = g_presence ? 1u : 0u};
        hap_char_update_val(hc, &val);
        *status_code = HAP_STATUS_SUCCESS;
    }
    return HAP_SUCCESS;
}

static void presence_task(void *arg)
{
    hap_char_t *hc = (hap_char_t *)arg;
    bool last = false;
    for (;;) {
        bool detected = gpio_get_level(LD2410C_OUT_GPIO);
        if (detected != last) {
            last = detected;
            hap_val_t val = {.u = detected ? 1u : 0u};
            hap_char_update_val(hc, &val);
            ESP_LOGI(TAG, "presence -> %s", detected ? "OCCUPIED" : "CLEAR");
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}
#endif /* HAS_PRESENCE_SENSOR */

/* ── Weather (Open-Meteo) ────────────────────────────────────── */

#if HAS_WEATHER
#define WX_URL  "https://api.open-meteo.com/v1/forecast?" \
                "latitude=" WX_LAT "&longitude=" WX_LON \
                "&current=temperature_2m,weather_code,wind_speed_10m" \
                "&daily=temperature_2m_max,temperature_2m_min" \
                "&temperature_unit=fahrenheit&wind_speed_unit=mph" \
                "&timezone=America/New_York&forecast_days=1"

static char wx_buf[4096];
static size_t wx_len;

static esp_err_t wx_http_evt(esp_http_client_event_t *e)
{
    switch (e->event_id) {
    case HTTP_EVENT_ON_DATA:
        if (wx_len + e->data_len < sizeof(wx_buf)) {
            memcpy(wx_buf + wx_len, e->data, e->data_len);
            wx_len += e->data_len;
        }
        break;
    case HTTP_EVENT_ERROR:
        ESP_LOGW(TAG, "wx HTTP_EVENT_ERROR");
        break;
    case HTTP_EVENT_DISCONNECTED:
        ESP_LOGI(TAG, "wx HTTP_EVENT_DISCONNECTED");
        break;
    default:
        break;
    }
    return ESP_OK;
}

static const char *wx_code_text(int c)
{
    if (c == 0)                 return "CLEAR";
    if (c <= 3)                 return "CLOUDY";
    if (c == 45 || c == 48)     return "FOG";
    if (c >= 51 && c <= 57)     return "DRIZZLE";
    if (c >= 61 && c <= 67)     return "RAIN";
    if (c >= 71 && c <= 77)     return "SNOW";
    if (c >= 80 && c <= 82)     return "SHOWERS";
    if (c >= 85 && c <= 86)     return "SNOW";
    if (c >= 95)                return "STORM";
    return "UNKNOWN";
}

static void wx_fetch(void)
{
    ESP_LOGI(TAG, "wx fetch starting");
    wx_len = 0;
    esp_http_client_config_t cfg = {
        .url               = WX_URL,
        .event_handler     = wx_http_evt,
        .crt_bundle_attach = esp_crt_bundle_attach,
        .timeout_ms        = 10000,
    };
    esp_http_client_handle_t cli = esp_http_client_init(&cfg);
    if (!cli) return;

    esp_err_t err = esp_http_client_perform(cli);
    int status = esp_http_client_get_status_code(cli);
    esp_http_client_cleanup(cli);

    if (err != ESP_OK || status != 200 || wx_len == 0) {
        ESP_LOGW(TAG, "wx fetch err=%d status=%d len=%u", err, status, (unsigned)wx_len);
        return;
    }
    wx_buf[wx_len < sizeof(wx_buf) ? wx_len : sizeof(wx_buf) - 1] = '\0';

    cJSON *root = cJSON_Parse(wx_buf);
    if (!root) { ESP_LOGW(TAG, "wx json parse failed"); return; }

    cJSON *cur = cJSON_GetObjectItem(root, "current");
    cJSON *day = cJSON_GetObjectItem(root, "daily");
    if (cur && day) {
        cJSON *t  = cJSON_GetObjectItem(cur, "temperature_2m");
        cJSON *c  = cJSON_GetObjectItem(cur, "weather_code");
        cJSON *w  = cJSON_GetObjectItem(cur, "wind_speed_10m");
        cJSON *hi = cJSON_GetArrayItem(cJSON_GetObjectItem(day, "temperature_2m_max"), 0);
        cJSON *lo = cJSON_GetArrayItem(cJSON_GetObjectItem(day, "temperature_2m_min"), 0);
        if (cJSON_IsNumber(t) && cJSON_IsNumber(c) && cJSON_IsNumber(w) &&
            cJSON_IsNumber(hi) && cJSON_IsNumber(lo)) {
            g_wx.temp    = (int)t->valuedouble;
            g_wx.code    = (int)c->valuedouble;
            g_wx.wind    = (int)w->valuedouble;
            g_wx.tmax    = (int)hi->valuedouble;
            g_wx.tmin    = (int)lo->valuedouble;
            g_wx.updated = time(NULL);
            g_wx.valid   = true;
            ESP_LOGI(TAG, "wx: %dF %s wind=%dmph H:%d L:%d",
                     g_wx.temp, wx_code_text(g_wx.code), g_wx.wind, g_wx.tmax, g_wx.tmin);
#if HAS_OLED
            if (oled_task_handle) xTaskNotifyGive(oled_task_handle);
#endif
        }
    }
    cJSON_Delete(root);
}

static void wx_task(void *arg)
{
    /* Wait for SNTP, but bail after ~2 min so we still try to fetch even if
     * the clock never syncs — fetch failures retry every 15 min anyway. */
    for (int i = 0; i < 60; i++) {
        time_t now; struct tm tm;
        time(&now); localtime_r(&now, &tm);
        if (tm.tm_year >= 120) break;
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
    for (;;) {
        wx_fetch();
        vTaskDelay(pdMS_TO_TICKS(15 * 60 * 1000));
    }
}
#endif /* HAS_WEATHER */

/* ── DHT11 sensor ────────────────────────────────────────────── */

#if HAS_MQ135

static hap_char_t *g_air_quality_hc;
static adc_oneshot_unit_handle_t g_mq135_adc;

static void mq135_init(void)
{
    adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id = MQ135_ADC_UNIT,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &g_mq135_adc));

    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten    = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(g_mq135_adc, MQ135_ADC_CHANNEL, &chan_cfg));
}

static uint8_t mq135_raw_to_quality(int raw)
{
    if (raw < MQ135_THRESH_EXCELLENT) return 1; /* Excellent */
    if (raw < MQ135_THRESH_GOOD)      return 2; /* Good      */
    if (raw < MQ135_THRESH_FAIR)      return 3; /* Fair      */
    if (raw < MQ135_THRESH_INFERIOR)  return 4; /* Inferior  */
    return 5;                                   /* Poor      */
}

static void mq135_task(void *arg)
{
    /* immediate diagnostic read before warm-up — confirms ADC is working */
    {
        int raw = 0;
        esp_err_t err = adc_oneshot_read(g_mq135_adc, MQ135_ADC_CHANNEL, &raw);
        if (err != ESP_OK)
            ESP_LOGE(TAG, "mq135: ADC read failed at startup: %s", esp_err_to_name(err));
        else
            ESP_LOGI(TAG, "mq135: startup raw=%d (warming up, ignore quality for 30s)", raw);
    }

    vTaskDelay(pdMS_TO_TICKS(30 * 1000));

    for (;;) {
        int sum = 0;
        bool read_ok = true;
        for (int i = 0; i < 8; i++) {
            int raw = 0;
            esp_err_t err = adc_oneshot_read(g_mq135_adc, MQ135_ADC_CHANNEL, &raw);
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "mq135: ADC read error: %s", esp_err_to_name(err));
                read_ok = false;
                break;
            }
            sum += raw;
            vTaskDelay(pdMS_TO_TICKS(50));
        }
        if (!read_ok) { vTaskDelay(pdMS_TO_TICKS(5000)); continue; }

        int avg = sum / 8;
        uint8_t q = mq135_raw_to_quality(avg);
        hap_val_t val = {.u = q};
        hap_char_update_val(g_air_quality_hc, &val);
        ESP_LOGI(TAG, "mq135: raw=%d quality=%u", avg, q);
        vTaskDelay(pdMS_TO_TICKS(30 * 1000));
    }
}

#endif /* HAS_MQ135 */

/* ── DHT11 sensor ────────────────────────────────────────────── */

#if HAS_DHT11

static hap_char_t *g_temp_hc;
static hap_char_t *g_hum_hc;

static void dht_gpio_init(void)
{
    gpio_config_t c = {
        .pin_bit_mask = 1ULL << DHT11_GPIO,
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&c);
}

static int dht_wait_level(int level, int timeout_us)
{
    int64_t start = esp_timer_get_time();
    while (gpio_get_level(DHT11_GPIO) != level) {
        if (esp_timer_get_time() - start > timeout_us) return -1;
    }
    return (int)(esp_timer_get_time() - start);
}

static esp_err_t dht11_read(float *temp_c, float *hum_pct)
{
    uint8_t data[5] = {0};

    gpio_set_direction(DHT11_GPIO, GPIO_MODE_OUTPUT_OD);
    gpio_set_level(DHT11_GPIO, 0);
    vTaskDelay(pdMS_TO_TICKS(20));
    gpio_set_level(DHT11_GPIO, 1);
    esp_rom_delay_us(40);
    gpio_set_direction(DHT11_GPIO, GPIO_MODE_INPUT);

    vTaskSuspendAll();
    esp_err_t err = ESP_OK;

    if (dht_wait_level(0, 100) < 0 ||
        dht_wait_level(1, 100) < 0 ||
        dht_wait_level(0, 100) < 0) {
        err = ESP_ERR_TIMEOUT;
        goto done;
    }

    for (int i = 0; i < 40; i++) {
        if (dht_wait_level(1, 100) < 0) { err = ESP_ERR_TIMEOUT; goto done; }
        int64_t t = esp_timer_get_time();
        if (dht_wait_level(0, 100) < 0) { err = ESP_ERR_TIMEOUT; goto done; }
        data[i / 8] <<= 1;
        if (esp_timer_get_time() - t > 40) data[i / 8] |= 1;
    }

done:
    xTaskResumeAll();
    if (err != ESP_OK) return err;

    if (data[4] != (uint8_t)(data[0] + data[1] + data[2] + data[3]))
        return ESP_ERR_INVALID_CRC;

    *temp_c  = data[2] + data[3] * 0.1f;
    *hum_pct = data[0] + data[1] * 0.1f;
    return ESP_OK;
}

static void dht_task(void *arg)
{
    for (;;) {
        float temp, hum;
        if (dht11_read(&temp, &hum) == ESP_OK) {
            hap_val_t v = {.f = temp};
            hap_char_update_val(g_temp_hc, &v);
            v.f = hum;
            hap_char_update_val(g_hum_hc, &v);
            ESP_LOGI(TAG, "dht11: %.1fC %.1f%%", temp, hum);
        } else {
            ESP_LOGW(TAG, "dht11 read failed");
        }
        vTaskDelay(pdMS_TO_TICKS(10 * 1000));
    }
}

#endif /* HAS_DHT11 */

/* ── BME280 sensor ───────────────────────────────────────────── */

#if HAS_BME280

static hap_char_t *g_bme_temp_hc;
static hap_char_t *g_bme_hum_hc;

static struct {
    uint16_t T1;
    int16_t  T2, T3;
    uint8_t  H1, H3;
    int16_t  H2, H4, H5;
    int8_t   H6;
} bme_cal;

static esp_err_t bme_write_reg(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = {reg, val};
    return i2c_master_write_to_device(BME280_I2C_PORT, BME280_ADDR,
                                      buf, sizeof(buf), pdMS_TO_TICKS(100));
}

static esp_err_t bme_read(uint8_t reg, uint8_t *buf, size_t len)
{
    return i2c_master_write_read_device(BME280_I2C_PORT, BME280_ADDR,
                                        &reg, 1, buf, len, pdMS_TO_TICKS(100));
}

static esp_err_t bme280_init(void)
{
    i2c_config_t conf = {
        .mode             = I2C_MODE_MASTER,
        .sda_io_num       = BME280_SDA_GPIO,
        .scl_io_num       = BME280_SCL_GPIO,
        .sda_pullup_en    = GPIO_PULLUP_ENABLE,
        .scl_pullup_en    = GPIO_PULLUP_ENABLE,
        .master.clk_speed = 100000,
    };
    ESP_ERROR_CHECK(i2c_param_config(BME280_I2C_PORT, &conf));
    ESP_ERROR_CHECK(i2c_driver_install(BME280_I2C_PORT, I2C_MODE_MASTER, 0, 0, 0));

    uint8_t id = 0;
    if (bme_read(0xD0, &id, 1) != ESP_OK) {
        ESP_LOGE(TAG, "bme280: no I2C response");
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "bme280: chip id=0x%02X", id);

    uint8_t t[6];
    if (bme_read(0x88, t, sizeof(t)) != ESP_OK) return ESP_FAIL;
    bme_cal.T1 = (uint16_t)(t[0] | (t[1] << 8));
    bme_cal.T2 = (int16_t)(t[2] | (t[3] << 8));
    bme_cal.T3 = (int16_t)(t[4] | (t[5] << 8));

    uint8_t h1;
    if (bme_read(0xA1, &h1, 1) != ESP_OK) return ESP_FAIL;
    bme_cal.H1 = h1;

    uint8_t h[7];
    if (bme_read(0xE1, h, sizeof(h)) != ESP_OK) return ESP_FAIL;
    bme_cal.H2 = (int16_t)(h[0] | (h[1] << 8));
    bme_cal.H3 = h[2];
    bme_cal.H4 = (int16_t)(((int8_t)h[3] << 4) | (h[4] & 0x0F));
    bme_cal.H5 = (int16_t)(((int8_t)h[5] << 4) | (h[4] >> 4));
    bme_cal.H6 = (int8_t)h[6];

    /* humidity oversampling must be written before ctrl_meas latches it */
    if (bme_write_reg(0xF2, 0x01) != ESP_OK) return ESP_FAIL;
    if (bme_write_reg(0xF4, 0x27) != ESP_OK) return ESP_FAIL;
    return ESP_OK;
}

static esp_err_t bme280_read(float *temp_c, float *hum_pct)
{
    uint8_t d[8];
    if (bme_read(0xF7, d, sizeof(d)) != ESP_OK) return ESP_FAIL;

    int32_t adc_T = ((int32_t)d[3] << 12) | ((int32_t)d[4] << 4) | (d[5] >> 4);
    int32_t adc_H = ((int32_t)d[6] << 8)  | d[7];

    int32_t var1 = ((((adc_T >> 3) - ((int32_t)bme_cal.T1 << 1))) *
                    ((int32_t)bme_cal.T2)) >> 11;
    int32_t var2 = (((((adc_T >> 4) - ((int32_t)bme_cal.T1)) *
                      ((adc_T >> 4) - ((int32_t)bme_cal.T1))) >> 12) *
                    ((int32_t)bme_cal.T3)) >> 14;
    int32_t t_fine = var1 + var2;
    int32_t T = (t_fine * 5 + 128) >> 8;   /* 0.01 °C units */

    int32_t v_x1 = t_fine - 76800;
    v_x1 = (((((adc_H << 14) - (((int32_t)bme_cal.H4) << 20) -
               (((int32_t)bme_cal.H5) * v_x1)) + 16384) >> 15) *
            (((((((v_x1 * ((int32_t)bme_cal.H6)) >> 10) *
                 (((v_x1 * ((int32_t)bme_cal.H3)) >> 11) + 32768)) >> 10) +
               2097152) * ((int32_t)bme_cal.H2) + 8192) >> 14));
    v_x1 -= (((((v_x1 >> 15) * (v_x1 >> 15)) >> 7) *
              ((int32_t)bme_cal.H1)) >> 4);
    if (v_x1 < 0)         v_x1 = 0;
    if (v_x1 > 419430400) v_x1 = 419430400;
    uint32_t H = (uint32_t)(v_x1 >> 12);   /* Q22.10 %RH */

    *temp_c  = T / 100.0f;
    *hum_pct = H / 1024.0f;
    return ESP_OK;
}

static void bme280_task(void *arg)
{
    for (;;) {
        float temp, hum;
        if (bme280_read(&temp, &hum) == ESP_OK) {
            hap_val_t v = {.f = temp};
            hap_char_update_val(g_bme_temp_hc, &v);
            v.f = hum;
            hap_char_update_val(g_bme_hum_hc, &v);
            ESP_LOGI(TAG, "bme280: %.2fC %.1f%%", temp, hum);
        } else {
            ESP_LOGW(TAG, "bme280 read failed");
        }
        vTaskDelay(pdMS_TO_TICKS(30 * 1000));
    }
}

#endif /* HAS_BME280 */

/* ── Boot ────────────────────────────────────────────────────── */

void app_main(void)
{
    esp_err_t r = nvs_flash_init();
    if (r == ESP_ERR_NVS_NO_FREE_PAGES || r == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        r = nvs_flash_init();
    }
    ESP_ERROR_CHECK(r);

#if HAS_RELAYS
    gpio_relay_init();
#else
    gpio_set_direction(STATUS_LED_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_level(STATUS_LED_GPIO, 0);
#endif

#if HAS_PRESENCE_SENSOR
    gpio_presence_init();
    ld2410c_uart_init();
    ld2410c_set_unmanned_delay(10);
#endif

#if HAS_TM1652
    tm1652_init_display();
#endif

#if HAS_OLED
    oled_init();
#endif
#if HAS_DHT11
    dht_gpio_init();
#endif
#if HAS_MQ135
    mq135_init();
#endif
#if HAS_BME280
    if (bme280_init() != ESP_OK)
        ESP_LOGE(TAG, "bme280 init failed — sensor will not report");
#endif

    wifi_init();

#if HAS_TM1652
    sntp_init_eastern();

    esp_timer_create_args_t ta = {.callback = clock_timer_cb, .name = "clock"};
    ESP_ERROR_CHECK(esp_timer_create(&ta, &clock_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(clock_timer, 500 * 1000));
#endif

    hap_init(HAP_TRANSPORT_WIFI);
    hap_register_event_handler(hap_event_cb);

#if HAS_PRESENCE_SENSOR
    hap_char_t *occ_hc = NULL;
#endif

#if HAS_MQ135 && HAS_RELAYS
    /* Bridge mode: sensor and switch appear as separate tiles in HomeKit */
    hap_acc_cfg_t bridge_cfg = {
        .name             = ACCESSORY_NAME,
        .manufacturer     = "DIY",
        .model            = ACCESSORY_MODEL,
        .serial_num       = "000001",
        .fw_rev           = "1.0.0",
        .hw_rev           = NULL,
        .pv               = "1.1.0",
        .cid              = HAP_CID_BRIDGE,
        .identify_routine = identify_cb,
    };
    hap_acc_t *acc = hap_acc_create(&bridge_cfg);
    hap_add_accessory(acc);

    hap_acc_cfg_t aq_acc_cfg = {
        .name             = "Air Quality",
        .manufacturer     = "DIY",
        .model            = ACCESSORY_MODEL,
        .serial_num       = "000002",
        .fw_rev           = "1.0.0",
        .hw_rev           = NULL,
        .pv               = "1.1.0",
        .cid              = HAP_CID_SENSOR,
        .identify_routine = identify_cb,
    };
    hap_acc_t *aq_acc = hap_acc_create(&aq_acc_cfg);
    hap_serv_t *aq_svc = hap_serv_air_quality_sensor_create(0);
    g_air_quality_hc = hap_serv_get_char_by_uuid(aq_svc, HAP_CHAR_UUID_AIR_QUALITY);
    hap_acc_add_serv(aq_acc, aq_svc);
    hap_add_bridged_accessory(aq_acc, hap_get_unique_aid("aq"));

    hap_acc_cfg_t sw_acc_cfg = {
        .name             = "Relay",
        .manufacturer     = "DIY",
        .model            = ACCESSORY_MODEL,
        .serial_num       = "000003",
        .fw_rev           = "1.0.0",
        .hw_rev           = NULL,
        .pv               = "1.1.0",
        .cid              = HAP_CID_SWITCH,
        .identify_routine = identify_cb,
    };
    hap_acc_t *sw_acc = hap_acc_create(&sw_acc_cfg);
    for (int i = 0; i < NUM_RELAYS; i++) {
        char name[32];
        snprintf(name, sizeof(name), "Relay %d", i + 1);
        hap_serv_t *svc = hap_serv_switch_create(false);
        hap_serv_add_char(svc, hap_char_name_create(name));
        hap_serv_set_write_cb(svc, relay_write_cb);
        hap_serv_set_priv(svc, (void *)(intptr_t)i);
        hap_acc_add_serv(sw_acc, svc);
    }
    hap_add_bridged_accessory(sw_acc, hap_get_unique_aid("sw"));

#else
    /* Single-accessory mode */
    hap_acc_cfg_t acc_cfg = {
        .name             = ACCESSORY_NAME,
        .manufacturer     = "DIY",
        .model            = ACCESSORY_MODEL,
        .serial_num       = "000001",
        .fw_rev           = "1.0.0",
        .hw_rev           = NULL,
        .pv               = "1.1.0",
#if HAS_DHT11 || HAS_MQ135 || HAS_BME280
        .cid              = HAP_CID_SENSOR,
#else
        .cid              = HAP_CID_SWITCH,
#endif
        .identify_routine = identify_cb,
    };
    hap_acc_t *acc = hap_acc_create(&acc_cfg);

#if HAS_RELAYS
    for (int i = 0; i < NUM_RELAYS; i++) {
        char name[32];
        snprintf(name, sizeof(name), "Relay %d", i + 1);
        hap_serv_t *svc = hap_serv_switch_create(false);
        hap_serv_add_char(svc, hap_char_name_create(name));
        hap_serv_set_write_cb(svc, relay_write_cb);
        hap_serv_set_priv(svc, (void *)(intptr_t)i);
        hap_acc_add_serv(acc, svc);
    }
#endif

#if HAS_PRESENCE_SENSOR
    hap_serv_t *occ_svc = hap_serv_create(HAP_SERV_UUID_OCCUPANCY_SENSOR);
    occ_hc = hap_char_occupancy_detected_create(0);
    hap_serv_add_char(occ_svc, occ_hc);
    hap_serv_add_char(occ_svc, hap_char_name_create("Presence"));
    hap_serv_set_read_cb(occ_svc, occupancy_read_cb);
    hap_acc_add_serv(acc, occ_svc);
#endif

#if HAS_DHT11
    hap_serv_t *temp_svc = hap_serv_temperature_sensor_create(20.0f);
    hap_serv_add_char(temp_svc, hap_char_name_create("Temperature"));
    g_temp_hc = hap_serv_get_char_by_uuid(temp_svc, HAP_CHAR_UUID_CURRENT_TEMPERATURE);
    hap_acc_add_serv(acc, temp_svc);

    hap_serv_t *hum_svc = hap_serv_humidity_sensor_create(50.0f);
    hap_serv_add_char(hum_svc, hap_char_name_create("Humidity"));
    g_hum_hc = hap_serv_get_char_by_uuid(hum_svc, HAP_CHAR_UUID_CURRENT_RELATIVE_HUMIDITY);
    hap_acc_add_serv(acc, hum_svc);
#endif

#if HAS_MQ135
    hap_serv_t *aq_svc = hap_serv_air_quality_sensor_create(0);
    hap_serv_add_char(aq_svc, hap_char_name_create("Air Quality"));
    g_air_quality_hc = hap_serv_get_char_by_uuid(aq_svc, HAP_CHAR_UUID_AIR_QUALITY);
    hap_acc_add_serv(acc, aq_svc);
#endif

#if HAS_BME280
    hap_serv_t *bme_temp_svc = hap_serv_temperature_sensor_create(20.0f);
    hap_serv_add_char(bme_temp_svc, hap_char_name_create("Temperature"));
    g_bme_temp_hc = hap_serv_get_char_by_uuid(bme_temp_svc, HAP_CHAR_UUID_CURRENT_TEMPERATURE);
    hap_acc_add_serv(acc, bme_temp_svc);

    hap_serv_t *bme_hum_svc = hap_serv_humidity_sensor_create(50.0f);
    hap_serv_add_char(bme_hum_svc, hap_char_name_create("Humidity"));
    g_bme_hum_hc = hap_serv_get_char_by_uuid(bme_hum_svc, HAP_CHAR_UUID_CURRENT_RELATIVE_HUMIDITY);
    hap_acc_add_serv(acc, bme_hum_svc);
#endif

    hap_add_accessory(acc);
#endif /* HAS_MQ135 && HAS_RELAYS */

    hap_set_setup_code("111-22-333"); /* !! change before shipping !! */
    hap_set_setup_id(ACCESSORY_SETUP_ID);

#if HAS_OLED
    xTaskCreate(oled_task, "oled", 4096, NULL, 2, &oled_task_handle);
#endif
#if HAS_WEATHER
    xTaskCreate(wx_task, "wx", 6144, NULL, 3, NULL);
#endif
#if HAS_PRESENCE_SENSOR
    xTaskCreate(presence_task, "presence", 2048, occ_hc, 2, NULL);
#endif
#if HAS_DHT11
    xTaskCreate(dht_task, "dht", 2048, NULL, 3, NULL);
#endif
#if HAS_MQ135
    xTaskCreate(mq135_task, "mq135", 2048, NULL, 3, NULL);
#endif
#if HAS_BME280
    xTaskCreate(bme280_task, "bme280", 2560, NULL, 3, NULL);
#endif

    gpio_set_level(STATUS_LED_GPIO, 1);
    hap_start();
}
