#pragma once

/* ── Feature flags ───────────────────────────────────────────── */
#define HAS_RELAYS           1
#define HAS_PRESENCE_SENSOR  0
#define HAS_TM1652           0
#define HAS_OLED             0
#define HAS_WEATHER          0
#define HAS_DHT11            0
#define HAS_BME280           0

#define NUM_RELAYS       1
#define ACCESSORY_NAME      "ESP32 Switch"
#define ACCESSORY_MODEL     "ESP32-D-v1"
#define ACCESSORY_SETUP_ID  "ES32"

/* GPIO5 -> IN pin on relay module
 * Most relay boards are active-low (LOW signal = relay energised). */
static const int relay_pins[]  = { 5 };
static const int button_pins[] = { 0 };   /* 0 = not wired yet */

#define RELAY_ACTIVE_LOW  1
#define STATUS_LED_GPIO   2               /* built-in blue LED on most ESP32-D dev boards */

/* Reference pin assignments for other peripherals — enable the matching
 * HAS_* flag above (and uncomment) when wiring them up on this board.
 *
 * #define WX_LAT  "42.7006"
 * #define WX_LON  "-74.9243"
 *
 * #define TM1652_TX_GPIO    17
 * #define TM1652_UART_NUM   UART_NUM_1
 * #define TM1652_BRIGHTNESS 4
 *
 * #define OLED_SDA_GPIO     21
 * #define OLED_SCL_GPIO     22
 * #define OLED_I2C_PORT     I2C_NUM_0
 * #define OLED_I2C_ADDR     0x3C
 *
 * #define DHT11_GPIO        13
 *
 * #define LD2410C_OUT_GPIO  14
 * #define LD2410C_TX_GPIO   26
 * #define LD2410C_RX_GPIO   27
 * #define LD2410C_UART_NUM  UART_NUM_2
 * #define LD2410C_BAUD      256000
 */
