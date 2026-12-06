#include "spp_task.h"

#include "freertos/task.h"
#include "esp_log.h"

#include "imu_types.h"
#include "sensor_bt.h"

static const char *TAG = "SPP_TASK";

static spp_task_config_t s_cfg;

static void ensure_central_connection(TickType_t *last_scan_tick)
{
    TickType_t now = xTaskGetTickCount();
    if ((now - *last_scan_tick) < pdMS_TO_TICKS(s_cfg.scan_interval_ms)) {
        vTaskDelay(pdMS_TO_TICKS(100));
        return;
    }

    *last_scan_tick = now;
    ESP_LOGI(TAG, "SPP disconnected, scanning for central");
    esp_err_t err = sensor_bt_request_scan(s_cfg.scan_duration_1280ms);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "SPP scan request failed: %s", esp_err_to_name(err));
    }
}

static void dispatch_queued_sample(void)
{
    imu_sample_t sample;
    if (xQueueReceive(s_cfg.tx_queue, &sample, pdMS_TO_TICKS(s_cfg.rx_poll_ms)) != pdTRUE) {
        return;
    }

    if (!sensor_bt_is_connected()) {
        return;
    }

    esp_err_t err = sensor_bt_send_sample_json(&sample);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Failed to send seq=%lu: %s",
                 (unsigned long)sample.seq, esp_err_to_name(err));
    }
}

static void spp_sender_task(void *pvParameters)
{
    (void)pvParameters;
    TickType_t last_scan_tick = xTaskGetTickCount() - pdMS_TO_TICKS(s_cfg.scan_interval_ms);

    while (true) {
        if (!sensor_bt_is_connected()) {
            ensure_central_connection(&last_scan_tick);
            continue;
        }
        dispatch_queued_sample();
    }
}

esp_err_t spp_task_start(const spp_task_config_t *cfg)
{
    if (cfg == NULL || cfg->tx_queue == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    s_cfg = *cfg;
    if (s_cfg.scan_interval_ms == 0) {
        s_cfg.scan_interval_ms = 5000U;
    }
    if (s_cfg.scan_duration_1280ms == 0) {
        s_cfg.scan_duration_1280ms = 8U;
    }
    if (s_cfg.rx_poll_ms == 0) {
        s_cfg.rx_poll_ms = 50U;
    }

    BaseType_t ok = xTaskCreate(spp_sender_task, "spp_send",
                                s_cfg.stack_size ? s_cfg.stack_size : 4096,
                                NULL, s_cfg.priority ? s_cfg.priority : 5, NULL);
    return (ok == pdPASS) ? ESP_OK : ESP_ERR_NO_MEM;
}
