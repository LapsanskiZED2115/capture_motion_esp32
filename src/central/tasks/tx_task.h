#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    int uart_port;
    int64_t sync_tolerance_us;
    uint32_t poll_period_ms;
    bool require_all_sensors;
    UBaseType_t priority;
    uint32_t stack_size;
} tx_task_config_t;

esp_err_t tx_task_start(const tx_task_config_t *cfg);

#ifdef __cplusplus
}
#endif
