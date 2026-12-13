#include "spp_task.h"

#include "esp_log.h"

#include "imu_types.h"
#include "sensor_bt.h"

static const char *TAG = "SPP_TASK";

static spp_task_config_t s_cfg;
static TaskHandle_t s_task_handle = NULL;

static void ensure_central_connection(TickType_t *last_scan_tick)
{
    TickType_t now = xTaskGetTickCount();
    if ((now - *last_scan_tick) < pdMS_TO_TICKS(s_cfg.scan_interval_ms)) {
        vTaskDelay(pdMS_TO_TICKS(100));
        return;
    }

    *last_scan_tick = now;

    if (!sensor_bt_reconnection_is_enabled()) {
        return;
    }

    if (!sensor_bt_should_attempt_reconnect()) {
        return;
    }

    if (sensor_bt_was_ever_connected()) {
        ESP_LOGI(TAG, "SPP disconnected, scanning for central");
    } else {
        ESP_LOGI(TAG, "Scanning for central (first connection)");
    }

    esp_err_t err = sensor_bt_request_scan(s_cfg.scan_duration_1280ms);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "SPP scan request failed: %s", esp_err_to_name(err));
        sensor_bt_on_reconnect_failure();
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

    esp_err_t err = sensor_bt_send_sample(&sample);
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

        /* Boost priority when connected and data available */
        UBaseType_t original_priority = uxTaskPriorityGet(NULL);
        if (uxQueueMessagesWaiting(s_cfg.tx_queue) > 0) {
            vTaskPrioritySet(NULL, s_cfg.priority + 1);  /* Boost by 1 */
        } else {
            vTaskPrioritySet(NULL, s_cfg.priority);       /* Normal priority */
        }

        dispatch_queued_sample();

        /* Restore original priority after processing */
        vTaskPrioritySet(NULL, original_priority);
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
                                NULL, s_cfg.priority ? s_cfg.priority : 5, &s_task_handle);
    return (ok == pdPASS) ? ESP_OK : ESP_ERR_NO_MEM;
}

void spp_task_set_priority(UBaseType_t priority)
{
    if (s_task_handle != NULL) {
        vTaskPrioritySet(s_task_handle, priority);
    }
}
