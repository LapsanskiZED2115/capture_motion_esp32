#include "imu_task.h"

#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "imu_types.h"
#include "mpu6050_imu.h"
#include "mahony.h"

static const char *TAG = "IMU_TASK";

typedef enum {
    IMU_STATE_CALIBRATING = 0,
    IMU_STATE_READY,
    IMU_STATE_STREAMING,
} imu_task_state_t;

static imu_task_config_t s_cfg;
static volatile imu_task_state_t s_state = IMU_STATE_CALIBRATING;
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

static float compute_clamped_dt_sec(int64_t now_us, int64_t *last_time_us)
{
    float dt = (float)(now_us - *last_time_us) / 1000000.0f;
    *last_time_us = now_us;
    return (dt > 0.0f && dt <= 0.1f) ? dt : s_cfg.default_dt;
}

static imu_task_state_t step_calibration(const imu_sample_t *sample)
{
    mahony_cal_state_t cal = mahony_step_calibration(
        s_cfg.node_id, sample->ax, sample->ay, sample->az,
        sample->gx, sample->gy, sample->gz);

    if (cal == MAHONY_CAL_DONE) {
        return is_link_connected() ? IMU_STATE_STREAMING : IMU_STATE_READY;
    }
    if (cal == MAHONY_CAL_FAILED) {
        mahony_request_calibration(s_cfg.node_id, true);
    }
    return IMU_STATE_CALIBRATING;
}

static void enqueue_decimated_sample(imu_sample_t *sample, uint32_t now_ms,
                                     uint32_t *decimation_cnt, uint32_t *sent_seq)
{
    if (++(*decimation_cnt) < s_cfg.send_every_n_samples) {
        return;
    }

    *decimation_cnt = 0;
    mahony_fill_sample(sample);
    sample->node_id = s_cfg.node_id;
    sample->seq = (*sent_seq)++;
    sample->timestamp_ms = now_ms;

    if (xQueueSend(s_cfg.tx_queue, sample, 0) != pdTRUE) {
        ESP_LOGW(TAG, "Queue full, dropped seq=%lu", (unsigned long)sample->seq);
    }
}

static imu_task_state_t step_active_imu(imu_sample_t *sample, float dt, uint32_t now_ms,
                                    uint32_t *decimation_cnt, uint32_t *sent_seq)
{
    mahony_update(sample->ax, sample->ay, sample->az,
                  sample->gx, sample->gy, sample->gz, dt);

    imu_task_state_t next_state = is_link_connected() ? IMU_STATE_STREAMING : IMU_STATE_READY;
    if (next_state == IMU_STATE_STREAMING) {
        enqueue_decimated_sample(sample, now_ms, decimation_cnt, sent_seq);
    }
    return next_state;
}

static void imu_producer_task(void *pvParameters)
{
    (void)pvParameters;
    imu_sample_t sample;
    uint32_t decimation_cnt = 0;
    uint32_t sent_seq = 0;
    int64_t last_time_us = esp_timer_get_time();
    TickType_t last_wake = xTaskGetTickCount();

    while (true) {
        apply_pending_calibration_request();

        if (mpu6050_imu_read(&sample) == ESP_OK) {
            int64_t now_us = esp_timer_get_time();
            float dt = compute_clamped_dt_sec(now_us, &last_time_us);

            s_state = (s_state == IMU_STATE_CALIBRATING)
                          ? step_calibration(&sample)
                          : step_active_imu(&sample, dt, (uint32_t)(now_us / 1000ULL),
                                            &decimation_cnt, &sent_seq);
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(s_cfg.period_ms));
    }
}

void imu_task_request_calibration(bool require_stationary)
{
    s_cal_req_stationary = require_stationary;
    s_cal_req_pending = true;
}

esp_err_t imu_task_start(const imu_task_config_t *cfg)
{
    if (cfg == NULL || cfg->tx_queue == NULL || cfg->period_ms == 0 || cfg->send_every_n_samples == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    s_cfg = *cfg;
    if (s_cfg.default_dt <= 0.0f) {
        s_cfg.default_dt = (float)s_cfg.period_ms / 1000.0f;
    }

    s_state = IMU_STATE_CALIBRATING;
    s_cal_req_pending = false;

    BaseType_t ok = xTaskCreate(imu_producer_task, "imu_prod",
                                s_cfg.stack_size ? s_cfg.stack_size : 4096,
                                NULL, s_cfg.priority ? s_cfg.priority : 6, NULL);
    return (ok == pdPASS) ? ESP_OK : ESP_ERR_NO_MEM;
}
