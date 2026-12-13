#include "imu_filter_task.h"

#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "imu_types.h"
#include "mahony.h"

static const char *TAG = "IMU_FILTER";

typedef enum {
    IMU_STATE_CALIBRATING = 0,
    IMU_STATE_READY,
    IMU_STATE_STREAMING,
} imu_filter_state_t;

static imu_filter_config_t s_cfg;
static volatile imu_filter_state_t s_state = IMU_STATE_CALIBRATING;
static volatile bool s_cal_req_pending = false;
static volatile bool s_cal_req_stationary = true;

static bool is_link_connected(void)
{
    return (s_cfg.is_connected_cb != NULL) && s_cfg.is_connected_cb();
}

static void apply_pending_calibration_request(void)
{
    if (!s_cal_req_pending) {
        return;
    }
    s_cal_req_pending = false;
    mahony_request_calibration(s_cfg.node_id, s_cal_req_stationary);
    s_state = IMU_STATE_CALIBRATING;
}

static void imu_filter_task(void *pvParameters)
{
    (void)pvParameters;

    uint32_t decimation_cnt = 0;
    uint32_t sent_seq = 0;
    int64_t last_time_us = esp_timer_get_time();

    s_state = IMU_STATE_CALIBRATING;
    s_cal_req_pending = false;

    while (true) {
        apply_pending_calibration_request();

        /* Receive raw sample from acquire task */
        imu_sample_t raw_sample;
        if (xQueueReceive(s_cfg.rx_queue, &raw_sample, pdMS_TO_TICKS(100)) != pdTRUE) {
            continue;
        }

        /* Compute dt from timestamps (more accurate than tick counts) */
        int64_t now_us = esp_timer_get_time();
        float dt = (float)(now_us - last_time_us) / 1000000.0f;
        last_time_us = now_us;

        /* Clamp dt for Mahony stability (min 5ms, max 100ms) */
        if (dt < 0.005f) {
            dt = 0.005f;
        } else if (dt > 0.1f) {
            dt = s_cfg.default_dt;
        }

        /* Update Mahony filter with raw IMU data */
        mahony_update(raw_sample.ax, raw_sample.ay, raw_sample.az,
                      raw_sample.gx, raw_sample.gy, raw_sample.gz, dt);

        /* Determine next state based on connection status */
        imu_filter_state_t next_state = is_link_connected() ? IMU_STATE_STREAMING : IMU_STATE_READY;

        if (s_state == IMU_STATE_CALIBRATING) {
            /* Run calibration step */
            mahony_cal_state_t cal = mahony_step_calibration(
                s_cfg.node_id,
                raw_sample.ax, raw_sample.ay, raw_sample.az,
                raw_sample.gx, raw_sample.gy, raw_sample.gz);

            if (cal == MAHONY_CAL_DONE) {
                next_state = is_link_connected() ? IMU_STATE_STREAMING : IMU_STATE_READY;
            } else if (cal == MAHONY_CAL_FAILED) {
                mahony_request_calibration(s_cfg.node_id, true);
                next_state = IMU_STATE_CALIBRATING;
            }
            s_state = next_state;
        } else {
            s_state = next_state;
        }

        /* Send decimated samples to SPP task */
        if (s_state == IMU_STATE_STREAMING) {
            if (++decimation_cnt >= s_cfg.send_every_n_samples) {
                decimation_cnt = 0;

                imu_sample_t filtered;
                mahony_fill_sample(&filtered);
                filtered.node_id = s_cfg.node_id;
                filtered.seq = sent_seq++;
                filtered.timestamp_ms = (uint32_t)(now_us / 1000ULL);

                if (xQueueSend(s_cfg.tx_queue, &filtered, 0) != pdTRUE) {
                    ESP_LOGW(TAG, "SPP queue full, dropped seq=%lu", (unsigned long)filtered.seq);
                }
            }
        }
    }
}

esp_err_t imu_filter_start(const imu_filter_config_t *cfg)
{
    if (cfg == NULL || cfg->rx_queue == NULL || cfg->tx_queue == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    s_cfg = *cfg;
    if (s_cfg.default_dt <= 0.0f) {
        s_cfg.default_dt = (float)s_cfg.send_every_n_samples * 10.0f / 1000.0f;
    }
    if (s_cfg.priority == 0) {
        s_cfg.priority = 7; /* High priority, but lower than acquire */
    }
    if (s_cfg.stack_size == 0) {
        s_cfg.stack_size = 4096;
    }

    BaseType_t ok = xTaskCreate(imu_filter_task, "imu_filter",
                                s_cfg.stack_size,
                                NULL, s_cfg.priority, NULL);
    return (ok == pdPASS) ? ESP_OK : ESP_ERR_NO_MEM;
}

void imu_filter_request_calibration(bool require_stationary)
{
    s_cal_req_stationary = require_stationary;
    s_cal_req_pending = true;
}