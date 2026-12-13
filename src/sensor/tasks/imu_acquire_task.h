#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * IMU acquire task configuration
 * - Reads raw sensor data at fixed intervals
 * - Priority should be highest (8) to minimize sampling jitter
 * - Does NOT perform filtering or Bluetooth transmission
 */
typedef struct {
    QueueHandle_t tx_queue;         /**< Queue for sending raw samples to filter task */
    uint8_t node_id;                /**< Node identifier for the sensor */
    uint32_t period_ms;             /**< Sampling period in milliseconds */
    UBaseType_t priority;           /**< Task priority (default: 8) */
    uint32_t stack_size;            /**< Stack size in bytes */
} imu_acquire_config_t;

/**
 * Start the IMU acquire task
 * @param cfg Configuration structure
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t imu_acquire_start(const imu_acquire_config_t *cfg);

/**
 * Stop the IMU acquire task
 * This is a cooperative stop - task will finish current cycle and exit
 */
void imu_acquire_stop(void);

#ifdef __cplusplus
}
#endif