# HomeKit Sensor Integration Reference

Sensor → HAP service mapping for this project. All services below are available in
`components/esp-homekit-sdk/components/homekit/esp_hap_apple_profiles/include/hap_apple_servs.h`.

---

## Environmental (I2C / SPI)

| Sensor | HAP Service | Notes |
|---|---|---|
| BME280 | `hap_serv_temperature_sensor_create` + `hap_serv_humidity_sensor_create` | Two services on one accessory; variant header in `variants/weather-sensor.h` |
| BMP280 | `hap_serv_temperature_sensor_create` | No humidity |
| SHT31 / SHT40 | temperature + humidity sensors | Same pattern as BME280 |
| SGP30 / CCS811 | `hap_serv_air_quality_sensor_create(uint8_t air_quality)` | CO2/VOC → `HAP_AIR_QUALITY_*` enum |
| MH-Z19 / SCD40 | `hap_serv_carbon_dioxide_sensor_create(uint8_t detected)` | Boolean detected; ppm available as optional characteristic |

## Digital GPIO sensors

| Sensor | HAP Service | Notes |
|---|---|---|
| PIR (HC-SR501) | `hap_serv_motion_sensor_create(bool motion_detected)` | One GPIO interrupt |
| Reed switch / door contact | `hap_serv_contact_sensor_create(uint8_t state)` | `0`=closed, `1`=open |
| Water / flood sensor | `hap_serv_leak_sensor_create(uint8_t leak_detected)` | `0`=dry, `1`=leak |
| Smoke detector breakout | `hap_serv_smoke_sensor_create(uint8_t smoke_detected)` | Same pattern as leak |
| MQ-7 CO module | `hap_serv_carbon_monoxide_sensor_create(uint8_t co_detected)` | ADC threshold → boolean |
| Microwave / mmWave presence (LD2410, HLK-LD2450) | `hap_serv_occupancy_sensor_create(uint8_t occupancy_detected)` | Presence vs. motion |

## Actuators

| Device | HAP Service | Notes |
|---|---|---|
| Relay + solenoid valve | `hap_serv_valve_create(active, in_use, valve_type)` | `valve_type`: `0`=generic, `1`=irrigation, `2`=shower |
| Dimmer / LED strip (PWM) | `hap_serv_lightbulb_create(bool on)` + `hap_char_brightness_create` | Add brightness char after service creation |
| Servo-driven blind / curtain | `hap_serv_window_covering_create(targ_pos, curr_pos, pos_state)` | Position 0–100 % |
| Garage door + reed switches | `hap_serv_garage_door_opener_create(curr_door_state, targ_door_state, obstr_detect)` | Needs current + target state + obstruction GPIO |

---

## Adding a new sensor — checklist

1. Add feature flag + pin defines to `variants/<name>.h` (copy `default.h` as a starting point)
2. In `main.c`, read the sensor on a `esp_timer` callback (no `vTaskDelay`)
3. Call `hap_serv_<type>_create(...)` and `hap_add_serv(accessory, service)`
4. Update the characteristic value with `hap_char_update_val(char_handle, &val)` each timer tick
5. Build with `make build VARIANT=<name>`
