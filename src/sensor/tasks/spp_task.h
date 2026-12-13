#pragma once

#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    QueueHandle_t tx_queue;
    uint32_t scan_interval_ms;
    uint32_t scan_duration_1280ms;
    uint32_t rx_poll_ms;
    UBaseType_t priority;
    uint32_t stack_size;
} spp_task_config_t;

esp_err_t spp_task_start(const spp_task_config_t *cfg);

/**
 * Set SPP task priority dynamically
 * @param priority New priority value
 */
void spp_task_set_priority(UBaseType_t priority);

#ifdef __cplusplus
}
#endif
