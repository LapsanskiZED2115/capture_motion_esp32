#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "imu_types.h"
#include "link_rx.h"
#include "spp_core.h"
#include "tasks/tx_task.h"
#include "mocap_protocol.h"

#define CENTRAL_UART_PORT        UART_NUM_0
#define CENTRAL_UART_BAUD        115200
#define CENTRAL_UART_RX_BUF_SIZE 4096

#define CENTRAL_SPP_SERVICE_NAME "SPP_IMU_LINK"
#define CENTRAL_SYNC_TOL_MS      15LL   // 15 ms tolerancji (dla 50 Hz okres wynosi 20 ms)
#define CENTRAL_POLL_PERIOD_MS   20U
#define CENTRAL_REQUIRE_ALL      false  // Partial frames OK - allow missing sensors
#define CENTRAL_TX_PRIORITY      6U
#define CENTRAL_TX_STACK_SIZE    4096U

#ifndef BT_DEVICE_NAME
#define BT_DEVICE_NAME "ESP32_CENTRAL_SPP"
#endif

static const char *TAG = "CENTRAL_MAIN";

typedef enum {
    CENTRAL_LINK_DISCONNECTED = 0,
    CENTRAL_LINK_CONNECTED,
    CENTRAL_LINK_SYNCING,
} central_link_state_t;

typedef struct {
    bool in_use;
    uint32_t handle;
    uint8_t bda[ESP_BD_ADDR_LEN];
    central_link_state_t state;
    uint8_t stream_buf[sizeof(mocap_wire_packet_t) * 4U];
    size_t stream_len;

    // Synchronizacja czasu
    int64_t clock_offset_ms; // central_ms = sensor_ms + clock_offset_ms
    int64_t best_rtt_ms;
    bool synced;
    uint8_t sync_burst_left;
    uint8_t sync_attempts;   // Count of sync attempts after reconnect
} central_link_ctx_t;

static central_link_ctx_t s_ctx[CENTRAL_SENSOR_COUNT];

static central_link_ctx_t *get_or_alloc_ctx(uint32_t handle, bool create)
{
    central_link_ctx_t *free_ctx = NULL;
    for (size_t i = 0; i < CENTRAL_SENSOR_COUNT; ++i) {
        if (s_ctx[i].in_use && s_ctx[i].handle == handle) {
            return &s_ctx[i];
        }
        if (!s_ctx[i].in_use && free_ctx == NULL) {
            free_ctx = &s_ctx[i];
        }
    }
    if (create && free_ctx != NULL) {
        memset(free_ctx, 0, sizeof(*free_ctx));
        free_ctx->in_use = true;
        free_ctx->handle = handle;
        free_ctx->best_rtt_ms = INT64_MAX;
        free_ctx->sync_burst_left = 5;
        free_ctx->sync_attempts = 0;
        return free_ctx;
    }
    return NULL;
}

static void send_sync_req(uint32_t handle)
{
    mocap_sync_payload_t req = {
        .t1_central_ms = esp_timer_get_time() / 1000LL,
        .t2_sensor_ms = 0,
    };
    mocap_wire_packet_t pkt;
    mocap_build_packet(&pkt, MOCAP_PKT_SYNC_REQ, &req, sizeof(req));
    spp_core_write(handle, (const uint8_t *)&pkt, sizeof(pkt));
}

static void broadcast_calibration_cmd(void)
{
    uint8_t cmd = 'C';
    mocap_wire_packet_t pkt;
    mocap_build_packet(&pkt, MOCAP_PKT_CMD, &cmd, sizeof(cmd));

    for (size_t i = 0; i < CENTRAL_SENSOR_COUNT; ++i) {
        if (s_ctx[i].in_use) {
            spp_core_write(s_ctx[i].handle, (const uint8_t *)&pkt, sizeof(pkt));
        }
    }
    ESP_LOGI(TAG, "Rozesłano komendę kalibracji 'C' do podłączonych czujników");
}

static void handle_spp_connection(uint32_t handle, const uint8_t *bda,
                                  bool connected, bool is_server_side)
{
    (void)is_server_side;

    if (connected) {
        central_link_ctx_t *ctx = get_or_alloc_ctx(handle, true);
        if (ctx != NULL) {
            memcpy(ctx->bda, bda, ESP_BD_ADDR_LEN);
            ctx->state = CENTRAL_LINK_SYNCING;
            ctx->sync_burst_left = 5;
            ctx->sync_attempts = 0;
            ESP_LOGI(TAG, "SPP handle=%lu [%02X:%02X:%02X:%02X:%02X:%02X] connected (syncing)",
                     (unsigned long)handle,
                     bda[0], bda[1], bda[2], bda[3], bda[4], bda[5]);
        }
        return;
    }

    central_link_ctx_t *ctx = get_or_alloc_ctx(handle, false);
    if (ctx != NULL) {
        ESP_LOGW(TAG, "SPP handle=%lu [%02X:%02X:%02X:%02X:%02X:%02X] disconnected",
                 (unsigned long)handle,
                 bda[0], bda[1], bda[2], bda[3], bda[4], bda[5]);
        ctx->in_use = false;
    }
}

static void handle_packet(central_link_ctx_t *ctx, const mocap_wire_packet_t *pkt)
{
    if (pkt->type == MOCAP_PKT_SYNC_RESP && pkt->payload_len == sizeof(mocap_sync_payload_t)) {
        int64_t t3_ms = esp_timer_get_time() / 1000LL;
        mocap_sync_payload_t resp;
        memcpy(&resp, pkt->payload, sizeof(resp));

        int64_t rtt = t3_ms - resp.t1_central_ms;
        if (rtt >= 0 && rtt < 200) {
            int64_t offset = ((resp.t1_central_ms + t3_ms) / 2) - resp.t2_sensor_ms;
            if (!ctx->synced || rtt <= ctx->best_rtt_ms + 2) {
                if (rtt < ctx->best_rtt_ms) {
                    ctx->best_rtt_ms = rtt;
                }
                ctx->clock_offset_ms = offset;
                ctx->synced = true;
                ctx->state = CENTRAL_LINK_CONNECTED;
            }
            ESP_LOGI(TAG, "Sync handle=%lu: RTT=%lld ms, offset=%lld ms",
                     (unsigned long)ctx->handle, (long long)rtt,
                     (long long)ctx->clock_offset_ms);

            ctx->sync_burst_left = 0;  // Sync successful, stop burst
            ctx->sync_attempts = 0;
        }
        return;
    }

    if (pkt->type == MOCAP_PKT_DATA && pkt->payload_len == sizeof(imu_sample_t)) {
        imu_sample_t sample;
        memcpy(&sample, pkt->payload, sizeof(sample));

        int64_t synced_ts_ms = (int64_t)sample.timestamp_ms + ctx->clock_offset_ms;
        sample.timestamp_ms = (uint32_t)synced_ts_ms;

        link_rx_push_sample(&sample);
    }
}

static void handle_spp_rx(uint32_t handle, const uint8_t *bda,
                          const uint8_t *data, size_t len)
{
    (void)bda;
    if (data == NULL || len == 0U) {
        return;
    }

    central_link_ctx_t *ctx = get_or_alloc_ctx(handle, true);
    if (ctx == NULL) {
        return;
    }

    if (len > sizeof(ctx->stream_buf) - ctx->stream_len) {
        ctx->stream_len = 0U;
    }
    memcpy(&ctx->stream_buf[ctx->stream_len], data, len);
    ctx->stream_len += len;

    size_t offset = 0U;
    while (offset + sizeof(mocap_wire_packet_t) <= ctx->stream_len) {
        if (ctx->stream_buf[offset] != MOCAP_SYNC_0 || ctx->stream_buf[offset + 1U] != MOCAP_SYNC_1) {
            offset++;
            continue;
        }

        mocap_wire_packet_t pkt;
        memcpy(&pkt, &ctx->stream_buf[offset], sizeof(pkt));
        uint8_t expected = mocap_calc_xor((const uint8_t *)&pkt,
                                          sizeof(pkt) - sizeof(pkt.checksum));
        if (expected == pkt.checksum) {
            handle_packet(ctx, &pkt);
        }
        offset += sizeof(mocap_wire_packet_t);
    }

    if (offset > 0U) {
        memmove(ctx->stream_buf, &ctx->stream_buf[offset], ctx->stream_len - offset);
        ctx->stream_len -= offset;
    }
}

static void time_sync_and_ctrl_task(void *pvParameters)
{
    (void)pvParameters;
    uint32_t tick_div = 0;
    uint8_t rx_byte = 0;

    while (true) {
        for (size_t i = 0; i < CENTRAL_SENSOR_COUNT; ++i) {
            if (!s_ctx[i].in_use || s_ctx[i].state == CENTRAL_LINK_DISCONNECTED) {
                continue;
            }

            if (s_ctx[i].sync_burst_left > 0) {
                send_sync_req(s_ctx[i].handle);
                s_ctx[i].sync_burst_left--;
                if (s_ctx[i].sync_burst_left == 0 && !s_ctx[i].synced) {
                    /* Sync failed after burst */
                    ESP_LOGW(TAG, "Sync failed after %d attempts for handle=%lu",
                             CENTRAL_SENSOR_COUNT, (unsigned long)s_ctx[i].handle);
                }
            } else if ((tick_div % 30U) == 0U) {
                send_sync_req(s_ctx[i].handle);
                s_ctx[i].sync_attempts++;
                if (s_ctx[i].sync_attempts > 10) {
                    ESP_LOGW(TAG, "No sync response from handle=%lu, may be disconnected",
                             (unsigned long)s_ctx[i].handle);
                }
            }
        }

        while (uart_read_bytes(CENTRAL_UART_PORT, &rx_byte, 1, 0) == 1) {
            if (rx_byte == 'C' || rx_byte == 'c') {
                broadcast_calibration_cmd();
            }
        }

        tick_div++;
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

static esp_err_t init_uart_link(void)
{
    const uart_config_t cfg = {
        .baud_rate = CENTRAL_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    esp_err_t err = uart_driver_install(CENTRAL_UART_PORT, CENTRAL_UART_RX_BUF_SIZE, 0, 0, NULL, 0);
    if (err != ESP_OK) {
        return err;
    }
    return uart_param_config(CENTRAL_UART_PORT, &cfg);
}

static esp_err_t start_spp_server(void)
{
    const spp_core_config_t cfg = {
        .role = SPP_CORE_ROLE_SERVER,
        .device_name = BT_DEVICE_NAME,
        .service_name = CENTRAL_SPP_SERVICE_NAME,
        .target_remote_name = NULL,
        .auto_accept_ssp = true,
        .on_rx = handle_spp_rx,
        .on_conn = handle_spp_connection,
        .on_auth = NULL,
    };

    esp_err_t err = spp_core_init(&cfg);
    if (err != ESP_OK) {
        return err;
    }
    return spp_core_set_discoverable(true, true);
}

void app_main(void)
{
    ESP_ERROR_CHECK(init_uart_link());
    ESP_ERROR_CHECK(start_spp_server());

    xTaskCreate(time_sync_and_ctrl_task, "sync_ctrl", 3072, NULL, 5, NULL);

    const tx_task_config_t tx_cfg = {
        .uart_port = CENTRAL_UART_PORT,
        .sync_tolerance_us = CENTRAL_SYNC_TOL_MS,
        .poll_period_ms = CENTRAL_POLL_PERIOD_MS,
        .require_all_sensors = CENTRAL_REQUIRE_ALL,
        .priority = CENTRAL_TX_PRIORITY,
        .stack_size = CENTRAL_TX_STACK_SIZE,
    };
    ESP_ERROR_CHECK(tx_task_start(&tx_cfg));
}