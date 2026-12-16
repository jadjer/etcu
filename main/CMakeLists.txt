cmake_minimum_required(VERSION 3.28)

string(TIMESTAMP BUILD_DATE "%Y-%m-%d")

set(BOARD_VERSION "v1.0")
set(INCLUDE_DIRS "include")
set(SOURCES "src/app_main.cpp" "src/etcu/bluetooth.cpp" "src/etcu/platform/ota.cpp")

set(MODULE_SOURCES
        "include/etcu/application.ixx"
        "include/etcu/application/configuration.ixx"
        "include/etcu/application/controller.ixx"
        "include/etcu/application/cruise.ixx"
        "include/etcu/application/mode.ixx"
        "include/etcu/application/ota.ixx"
        "include/etcu/application/reporting.ixx"
        "include/etcu/application/safety.ixx"
        "include/etcu/application/system.ixx"
        "include/etcu/application/telemetry.ixx"
        "include/etcu/bluetooth.ixx"
        "include/etcu/common.ixx"
        "include/etcu/config.ixx"
        "include/etcu/device.ixx"
        "include/etcu/device/accelerator.ixx"
        "include/etcu/device/button.ixx"
        "include/etcu/device/concepts.ixx"
        "include/etcu/device/ecu.ixx"
        "include/etcu/device/indicator.ixx"
        "include/etcu/device/servo.ixx"
        "include/etcu/device/switches.ixx"
        "include/etcu/driver.ixx"
        "include/etcu/driver/adc.ixx"
        "include/etcu/driver/gpio.ixx"
        "include/etcu/driver/uart.ixx"
        "include/etcu/platform.ixx"
        "include/etcu/platform/constants.ixx"
        "include/etcu/platform/errors.ixx"
        "include/etcu/platform/logging.ixx"
        "include/etcu/platform/ota.ixx"
        "include/etcu/platform/storage.ixx"
        "include/etcu/platform/sync.ixx"
        "include/etcu/type.ixx"
        "include/etcu/type/core.ixx"
        "include/etcu/type/model.ixx"
)

set(REQUIRES
        "esp_adc"
        "esp_driver_gpio"
        "esp_driver_uart"
        "esp_timer"
        "esp_system"
        "log"
        "nvs_flash"
        "app_update"
)

idf_component_register(INCLUDE_DIRS ${INCLUDE_DIRS} SRCS ${SOURCES} REQUIRES ${REQUIRES})

set_target_properties(${COMPONENT_LIB} PROPERTIES CXX_SCAN_FOR_MODULES ON)

target_sources(${COMPONENT_LIB} PRIVATE
        FILE_SET CXX_MODULES
        BASE_DIRS include
        FILES ${MODULE_SOURCES}
)

target_compile_definitions(${COMPONENT_LIB} PRIVATE
        -DFW_VERSION="${CMAKE_PROJECT_VERSION}"
        -DBOARD_VERSION="${BOARD_VERSION}"
        -DBUILD_DATE="${BUILD_DATE}"
)
