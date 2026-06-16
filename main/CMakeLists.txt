idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES esp_hap_core esp_hap_apple_profiles nvs_flash esp_wifi esp_event driver esp_timer lwip esp_http_client esp-tls json esp_adc
)

if(NOT DEFINED VARIANT)
    set(VARIANT "default")
endif()

target_compile_definitions(${COMPONENT_LIB} PRIVATE
    VARIANT_HEADER="${CMAKE_SOURCE_DIR}/variants/${VARIANT}.h"
)
