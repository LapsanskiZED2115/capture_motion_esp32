#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef bool (*imu_task_is_connected_cb_t)(void);

typedef struct {
    QueueHandle_t tx_queue;
    imu_task_is_connected_cb_t is_connected_cb;
    uint8_t node_id;
    uint32_t period_ms;
    uint32_t send_every_n_samples;
    float default_dt;
    UBaseType_t priority;
    uint32_t stack_size;
} imu_task_config_t;

esp_err_t imu_task_start(const imu_task_config_t *cfg);
void imu_task_request_calibration(bool require_stationary);

#ifdef __cplusplus
}
#endif
