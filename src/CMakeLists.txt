# This file was automatically generated for projects
# without default 'CMakeLists.txt' file.

FILE(GLOB_RECURSE app_sources ${CMAKE_SOURCE_DIR}/src/*.*)

set(COMMON_SRCS
    "common/spp_core.c"
)

set(COMMON_INCS
    "common"
)

set(BOARD_ROLE_ENV $ENV{BOARD_ROLE})
string(TOUPPER "${BOARD_ROLE_ENV}" BOARD_ROLE_UPPER)

if(BOARD_ROLE_UPPER STREQUAL "THIGH")
  set(BOARD_ROLE "SENSOR")
  set(DEFAULT_BT_NAME "ESP32_IMU_THIGH")
elseif(BOARD_ROLE_UPPER STREQUAL "KNEE")
  set(BOARD_ROLE "SENSOR")
  set(DEFAULT_BT_NAME "ESP32_IMU_KNEE")
elseif(BOARD_ROLE_UPPER STREQUAL "FOOT")
  set(BOARD_ROLE "SENSOR")
  set(DEFAULT_BT_NAME "ESP32_IMU_FOOT")
elseif(BOARD_ROLE_UPPER STREQUAL "CENTRAL")
  set(BOARD_ROLE "CENTRAL")
  set(DEFAULT_BT_NAME "ESP32_CENTRAL_SPP")
else()
    message(FATAL_ERROR "Zdefiniuj ROLE_SENSOR lub ROLE_CENTRAL w platformio.ini")
endif()

set(BT_DEVICE_NAME "${DEFAULT_BT_NAME}" CACHE STRING "Bluetooth Classic device name")

if(BOARD_ROLE STREQUAL "SENSOR")
    list(APPEND APP_SRCS
        "sensor/main.c"
        "sensor/sensor_bt.c"
        "sensor/mahony.c"
        "sensor/mpu6050_imu.c"
        "sensor/tasks/imu_acquire_task.c"
        "sensor/tasks/imu_filter_task.c"
        "sensor/tasks/spp_task.c"
    )
    list(APPEND APP_INCS
        "sensor"
    )
elseif(BOARD_ROLE STREQUAL "CENTRAL")
    list(APPEND APP_SRCS
        "central/main.c"
        "central/link_rx.c"
        "central/tasks/tx_task.c"
    )
    list(APPEND APP_INCS
        "central"
    )
else()
    message(FATAL_ERROR "Zdefiniuj ROLE_SENSOR lub ROLE_CENTRAL w platformio.ini")
endif()

idf_component_register(
    SRCS
        ${COMMON_SRCS}
        ${APP_SRCS}
    INCLUDE_DIRS
        "."
        ${COMMON_INCS}
        ${APP_INCS}
    REQUIRES esp_driver_i2c bt
)
