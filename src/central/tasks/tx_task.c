#include "tx_task.h"

#include <stdio.h>
#include "freertos/task.h"
#include "driver/uart.h"
#include "link_rx.h"

#define UART_FRAME_BUF_SIZE 320U
#define DEFAULT_POLL_PERIOD_MS 20U
#define DEFAULT_SYNC_TOLERANCE_MS 4LL
#define DEFAULT_STACK_SIZE 4096U
#define DEFAULT_PRIORITY 6U

static tx_task_config_t s_cfg;

static void write_sensor_samples(char *buf, size_t buf_size, const imu_sample_t *sample, uint8_t mask, size_t idx)
{
    bool present = (mask & (1U << idx)) != 0;

    if (present) {
        snprintf(buf, buf_size,
            "\"s%zu\":[%.4f,%.4f,%.4f,%.4f]",
            idx + 1,
            sample->qw, sample->qx, sample->qy, sample->qz);
    } else {
        snprintf(buf, buf_size,
            "\"s%zu\":null",
            idx + 1);
    }
}

static void write_synced_frame_uart(int uart_port, const central_synced_frame_t *frame,
                                    char *buf, size_t buf_size)
{
    int written = snprintf(
        buf,
        buf_size,
        "{\"ts_ms\":%lld,\"mask\":%u,",
        (long long)frame->ref_ts_ms,
        (unsigned)frame->present_mask
    );

    if (written <= 0 || (size_t)written >= buf_size) {
        return;
    }

    size_t pos = (size_t)written;
    size_t remaining = buf_size - pos;

    /* Write s1 */
    write_sensor_samples(buf + pos, remaining, &frame->samples[0], frame->present_mask, 0);
    if (pos >= remaining) return;
    pos += strlen(buf + pos);
    remaining = buf_size - pos;

    if (pos < remaining && remaining > 1) {
        buf[pos++] = ',';
        buf[pos] = '\0';
        remaining--;
    }

    /* Write s2 */
    write_sensor_samples(buf + pos, remaining, &frame->samples[1], frame->present_mask, 1);
    if (pos >= remaining) return;
    pos += strlen(buf + pos);
    remaining = buf_size - pos;

    if (pos < remaining && remaining > 1) {
        buf[pos++] = ',';
        buf[pos] = '\0';
        remaining--;
    }

    /* Write s3 */
    write_sensor_samples(buf + pos, remaining, &frame->samples[2], frame->present_mask, 2);
    if (pos >= remaining) return;
    pos += strlen(buf + pos);
    remaining = buf_size - pos;

    if (pos < remaining && remaining > 1) {
        buf[pos++] = '}';
        buf[pos] = '\0';
        remaining--;
    }

    if (pos < remaining && remaining > 1) {
        buf[pos++] = '\r';
        buf[pos++] = '\n';
        buf[pos] = '\0';
    }

    uart_write_bytes(uart_port, buf, pos);
}

static void dispatch_next_synced_frame(char *line_buf, size_t buf_size)
{
    central_synced_frame_t frame;
    if (link_rx_pop_frame(&frame, s_cfg.require_all_sensors) != ESP_OK) {
        return;
    }

    write_synced_frame_uart(s_cfg.uart_port, &frame, line_buf, buf_size);
}

static void uart_tx_loop_task(void *pvParameters)
{
    (void)pvParameters;
    char line_buf[UART_FRAME_BUF_SIZE];
    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period_ticks = pdMS_TO_TICKS(s_cfg.poll_period_ms);

    while (true) {
        dispatch_next_synced_frame(line_buf, sizeof(line_buf));
        vTaskDelayUntil(&last_wake, period_ticks);
    }
}

esp_err_t tx_task_start(const tx_task_config_t *cfg)
{
    if (cfg == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    s_cfg = *cfg;
    if (s_cfg.poll_period_ms == 0U) {
        s_cfg.poll_period_ms = DEFAULT_POLL_PERIOD_MS;
    }
    if (s_cfg.sync_tolerance_us <= 0) {
        s_cfg.sync_tolerance_us = DEFAULT_SYNC_TOLERANCE_MS;
    }
    if (s_cfg.stack_size == 0U) {
        s_cfg.stack_size = DEFAULT_STACK_SIZE;
    }
    if (s_cfg.priority == 0U) {
        s_cfg.priority = DEFAULT_PRIORITY;
    }

    esp_err_t err = link_rx_init(s_cfg.sync_tolerance_us);
    if (err != ESP_OK) {
        return err;
    }

    BaseType_t created = xTaskCreate(
        uart_tx_loop_task,
        "central_tx",
        s_cfg.stack_size,
        NULL,
        s_cfg.priority,
        NULL
    );

    return (created == pdPASS) ? ESP_OK : ESP_ERR_NO_MEM;
}