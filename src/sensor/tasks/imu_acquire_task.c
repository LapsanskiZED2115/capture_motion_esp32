#include "imu_acquire_task.h"

#include "freertos/task.h"
#include "esp_log.h"

#include "mpu6050_imu.h"

static const char *TAG = "IMU_ACQUIRE";

static imu_acquire_config_t s_cfg;
static volatile bool s_should_run = false;

void imu_acquire_task(void *pvParameters)
{
    (void)pvParameters;
    imu_sample_t sample;
    TickType_t last_wake = xTaskGetTickCount();

    s_should_run = true;

    while (s_should_run) {
        if (mpu6050_imu_read(&sample) == ESP_OK) {
            /* Send raw sample to filter task (non-blocking) */
            if (xQueueSend(s_cfg.tx_queue, &sample, 0) != pdTRUE) {
                ESP_LOGW(TAG, "Filter queue full, dropping raw sample");
            }
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(s_cfg.period_ms));
    }
}

esp_err_t imu_acquire_start(const imu_acquire_config_t *cfg)
{
    if (cfg == NULL || cfg->tx_queue == NULL || cfg->period_ms == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    s_cfg = *cfg;
    if (s_cfg.priority == 0) {
        s_cfg.priority = 8; /* Default high priority for timing */
    }
    if (s_cfg.stack_size == 0) {
        s_cfg.stack_size = 4096;
    }

    BaseType_t ok = xTaskCreate(imu_acquire_task, "imu_acquire",
                                s_cfg.stack_size,
                                NULL, s_cfg.priority, NULL);
    return (ok == pdPASS) ? ESP_OK : ESP_ERR_NO_MEM;
}

void imu_acquire_stop(void)
{
    s_should_run = false;
}