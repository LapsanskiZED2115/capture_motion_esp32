#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "imu_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*sensor_bt_cal_cmd_cb_t)(void);

typedef struct {
    const char *device_name;
    const char *service_name;
    const char *target_central_name;
    sensor_bt_cal_cmd_cb_t on_cal_cmd;
} sensor_bt_config_t;

esp_err_t sensor_bt_init(const sensor_bt_config_t *cfg);
bool sensor_bt_is_connected(void);
esp_err_t sensor_bt_request_scan(uint32_t duration_1280ms);
esp_err_t sensor_bt_send_sample(const imu_sample_t *sample);

/* Reconnection support */
void sensor_bt_reconnection_enable(bool enable);
bool sensor_bt_reconnection_is_enabled(void);
bool sensor_bt_should_attempt_reconnect(void);
void sensor_bt_on_reconnect_failure(void);
void sensor_bt_set_max_reconnect_backoff(uint32_t max_ms);
uint32_t sensor_bt_get_reconnect_backoff(void);
bool sensor_bt_was_ever_connected(void);

#ifdef __cplusplus
}
#endif