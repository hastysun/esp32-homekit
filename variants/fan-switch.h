#pragma once

/* ── Feature flags ───────────────────────────────────────────── */
#define HAS_RELAYS           1
#define HAS_PRESENCE_SENSOR  0
#define HAS_TM1652           0
#define HAS_OLED             0
#define HAS_WEATHER          0
#define HAS_DHT11            0
#define HAS_BME280           0

#define ACCESSORY_NAME      "Fan Switch"
#define ACCESSORY_MODEL     "ESP32-D-fan1"
#define ACCESSORY_SETUP_ID  "FAN1"
#define NUM_RELAYS       1

/* Songle SRD-05VDC-SL-C relay module — rated 10A @ 250VAC
 * Wire: ESP32 GPIO5 → relay IN, 5V → VCC, GND → GND
 * High-voltage side: NC/COM/NO screw terminals → fan mains leads
 * Active-low: GPIO LOW = relay energised = fan ON */
static const int relay_pins[]  = { 5 };
static const int button_pins[] = { 0 };

#define RELAY_ACTIVE_LOW  1
#define STATUS_LED_GPIO   2
