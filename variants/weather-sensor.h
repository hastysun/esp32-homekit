#pragma once

/* ── Feature flags ───────────────────────────────────────────── */
#define HAS_RELAYS           0
#define HAS_PRESENCE_SENSOR  0
#define HAS_TM1652           0
#define HAS_EPAPER           0
#define HAS_WEATHER          0
#define HAS_BME280           1

#define ACCESSORY_NAME      "ESP32 Weather"
#define ACCESSORY_MODEL     "ESP32-D-wx1"
#define ACCESSORY_SETUP_ID  "WX01"
#define NUM_RELAYS       0
#define RELAY_ACTIVE_LOW 0
static const int relay_pins[]  = {};
static const int button_pins[] = {};
#define STATUS_LED_GPIO  2

/* BME280 I2C — wire SDA→GPIO21, SCL→GPIO22 */
#define BME280_SDA_GPIO  21
#define BME280_SCL_GPIO  22
#define BME280_I2C_PORT  I2C_NUM_0
#define BME280_ADDR      0x76   /* SDO low; use 0x77 if SDO tied high */
