#pragma once

/* ── Feature flags ───────────────────────────────────────────── */
#define HAS_RELAYS           1
#define HAS_PRESENCE_SENSOR  0
#define HAS_TM1652           0
#define HAS_OLED             0
#define HAS_WEATHER          0
#define HAS_DHT11            0
#define HAS_MQ135            1
#define HAS_BME280           0

#define ACCESSORY_NAME      "Air Quality"
#define ACCESSORY_MODEL     "ESP32-D-air1"
#define ACCESSORY_SETUP_ID  "AQ01"
#define NUM_RELAYS       1
#define RELAY_ACTIVE_LOW 0
static const int relay_pins[]  = { 5 };
static const int button_pins[] = { 0 };
#define STATUS_LED_GPIO  2

/* MQ135 air quality sensor — analog output only
 *
 * Wiring: VCC → 5 V, GND → GND, AOUT → GPIO34
 *   The heater needs 5 V to reach operating temperature; at 3.3 V
 *   the element under-temps and readings drift unusably.
 *   GPIO34 is ADC1_CH6 (input-only pin, no WiFi conflict with ADC1).
 *   AOUT can swing up to 5 V, which would damage GPIO34 — add a
 *   voltage divider (10 kΩ + 10 kΩ to GND → 2.5 V max at the tap).
 *
 * Warm-up: readings drift for ~20 s after power-on; first stable
 *   data appears around 30 s.  Full factory calibration takes ~24 h.
 *
 * Calibration: MQ135_THRESH_* are empirical — measure the raw ADC
 *   value in clean outdoor air, set EXCELLENT to ~2× that reading,
 *   then space the remaining thresholds evenly. */
#define MQ135_ADC_CHANNEL   ADC_CHANNEL_6   /* GPIO34 */
#define MQ135_ADC_UNIT      ADC_UNIT_1

/* Raw 12-bit ADC thresholds → HomeKit air quality level (1–5).
 * TODO: calibrate these after running in known-clean air. */
#define MQ135_THRESH_EXCELLENT   114   /* below → HAP AQ Excellent (1) — ~2× clean-air baseline */
#define MQ135_THRESH_GOOD        205   /* below → Good          (2) */
#define MQ135_THRESH_FAIR        348   /* below → Fair          (3) */
#define MQ135_THRESH_INFERIOR    533   /* below → Inferior      (4) */
                                       /* above → Poor          (5) */
