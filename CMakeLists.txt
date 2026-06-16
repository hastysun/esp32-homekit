cmake_minimum_required(VERSION 3.16)

if(NOT DEFINED VARIANT)
    set(VARIANT "default")
endif()

set(EXTRA_COMPONENT_DIRS
    ${CMAKE_SOURCE_DIR}/components/esp-homekit-sdk/components
    ${CMAKE_SOURCE_DIR}/components/esp-homekit-sdk/components/homekit
)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(homekit-device)
