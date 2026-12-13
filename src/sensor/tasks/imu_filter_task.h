#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef bool (*imu_filter_is_connected_cb_t)(void);

/**
 * IMU filter task configuration
 * - Receives raw samples from acquire task
 * - Applies Mahony filter
 * - Sends filtered samples to SPP task
 */
typedef struct {
    QueueHandle_t rx_queue;         /**< Queue for receiving raw samples from acquire task */
    QueueHandle_t tx_queue;         /**< Queue for sending filtered samples to SPP task */
    imu_filter_is_connected_cb_t is_connected_cb;
    uint8_t node_id;                /**< Node identifier */
    uint32_t send_every_n_samples;  /**< Send only every Nth sample */
    float default_dt;               /**< Default delta time for filter (used when dt clamped) */
    UBaseType_t priority;           /**< Task priority (default: 7) */
    uint32_t stack_size;            /**< Stack size in bytes */
} imu_filter_config_t;

/**
 * Start the IMU filter task
 * @param cfg Configuration structure
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t imu_filter_start(const imu_filter_config_t *cfg);

/**
 * Request calibration from remote station
 * @param require_stationary Whether to require stationary state during calibration
 */
void imu_filter_request_calibration(bool require_stationary);

#ifdef __cplusplus
}
#endif