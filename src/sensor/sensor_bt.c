#include "sensor_bt.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "spp_core.h"
#include "mocap_protocol.h"

static const char *TAG = "SENSOR_BT";

static volatile bool s_connected = false;
static volatile uint32_t s_handle = 0;
static sensor_bt_cal_cmd_cb_t s_on_cal_cmd = NULL;

static uint8_t s_rx_buf[sizeof(mocap_wire_packet_t) * 2U];
static size_t s_rx_len = 0;

/* Reconnection state */
typedef struct {
    bool enabled;
    bool was_ever_connected;
    TickType_t disconnect_time;
    uint32_t scan_backoff_ms;
    uint32_t max_backoff_ms;
    uint8_t sync_attempts;
} reconnection_state_t;

static reconnection_state_t s_reconn = {
    .enabled = true,
    .was_ever_connected = false,
    .disconnect_time = 0,
    .scan_backoff_ms = 1000,
    .max_backoff_ms = 30000,
    .sync_attempts = 5,
};

static void handle_conn(uint32_t handle, const uint8_t *bda, bool connected, bool is_server_side)
{
    (void)bda;
    (void)is_server_side;

    if (connected) {
        s_rx_len = 0;
        s_handle = handle;
        s_connected = true;
        s_reconn.scan_backoff_ms = 1000;
        s_reconn.sync_attempts = 5;
        s_reconn.was_ever_connected = true;
        ESP_LOGI(TAG, "Połączono z centralą (handle=%lu)", (unsigned long)handle);
        return;
    }

    s_handle = 0;
    s_connected = false;
    s_rx_len = 0;
    s_reconn.disconnect_time = xTaskGetTickCount();
    ESP_LOGW(TAG, "Rozłączono z centralą (handle=%lu)", (unsigned long)handle);
}

static void process_incoming_packet(const mocap_wire_packet_t *pkt)
{
    if (pkt->type != MOCAP_PKT_SYNC_REQ || pkt->payload_len != sizeof(mocap_sync_payload_t)) {
        if (pkt->type == MOCAP_PKT_CMD && pkt->payload_len >= 1 && pkt->payload[0] == 'C' && s_on_cal_cmd != NULL) {
            ESP_LOGI(TAG, "Odebrano komendę CAL z centrali");
            s_on_cal_cmd();
        }
        return;
    }

    mocap_sync_payload_t sync_data;
    memcpy(&sync_data, pkt->payload, sizeof(sync_data));
    sync_data.t2_sensor_ms = esp_timer_get_time() / 1000LL;

    mocap_wire_packet_t resp;
    mocap_build_packet(&resp, MOCAP_PKT_SYNC_RESP, &sync_data, sizeof(sync_data));

    if (s_connected && s_handle != 0) {
        spp_core_write(s_handle, (const uint8_t *)&resp, sizeof(resp));
    }
}

static void handle_rx(uint32_t handle, const uint8_t *bda, const uint8_t *data, size_t len)
{
    (void)handle;
    (void)bda;

    if (data == NULL || len == 0) {
        return;
    }

    if (len > sizeof(s_rx_buf) - s_rx_len) {
        s_rx_len = 0;
    }

    memcpy(&s_rx_buf[s_rx_len], data, len);
    s_rx_len += len;

    size_t offset = 0;
    while (offset + sizeof(mocap_wire_packet_t) <= s_rx_len) {
        if (s_rx_buf[offset] != MOCAP_SYNC_0 || s_rx_buf[offset + 1] != MOCAP_SYNC_1) {
            offset++;
            continue;
        }

        mocap_wire_packet_t pkt;
        memcpy(&pkt, &s_rx_buf[offset], sizeof(pkt));
        uint8_t expected = mocap_calc_xor((const uint8_t *)&pkt, sizeof(pkt) - sizeof(pkt.checksum));

        if (expected == pkt.checksum) {
            process_incoming_packet(&pkt);
        }

        offset += sizeof(mocap_wire_packet_t);
    }

    if (offset > 0) {
        memmove(s_rx_buf, &s_rx_buf[offset], s_rx_len - offset);
        s_rx_len -= offset;
    }
}

esp_err_t sensor_bt_init(const sensor_bt_config_t *cfg)
{
    if (cfg == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    s_on_cal_cmd = cfg->on_cal_cmd;

    spp_core_config_t core_cfg = {
        .role = SPP_CORE_ROLE_CLIENT,
        .device_name = cfg->device_name ? cfg->device_name : "ESP32_IMU_SENSOR",
        .service_name = cfg->service_name ? cfg->service_name : "SPP_IMU_LINK",
        .target_remote_name = cfg->target_central_name ? cfg->target_central_name : "ESP32_CENTRAL_SPP",
        .auto_accept_ssp = true,
        .on_rx = handle_rx,
        .on_conn = handle_conn,
        .on_auth = NULL,
    };

    return spp_core_init(&core_cfg);
}

bool sensor_bt_is_connected(void)
{
    return s_connected && (s_handle != 0);
}

esp_err_t sensor_bt_request_scan(uint32_t duration_1280ms)
{
    if (s_connected) {
        return ESP_OK;
    }

    return spp_core_start_discovery(duration_1280ms);
}

esp_err_t sensor_bt_send_sample(const imu_sample_t *sample)
{
    if (sample == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (!sensor_bt_is_connected()) {
        return ESP_ERR_INVALID_STATE;
    }

    mocap_wire_packet_t pkt;
    mocap_build_packet(&pkt, MOCAP_PKT_DATA, sample, sizeof(imu_sample_t));

    return spp_core_write(s_handle, (const uint8_t *)&pkt, sizeof(pkt));
}

/* Reconnection support */

void sensor_bt_reconnection_enable(bool enable)
{
    s_reconn.enabled = enable;
    if (enable) {
        s_reconn.scan_backoff_ms = 1000;
    }
}

bool sensor_bt_reconnection_is_enabled(void)
{
    return s_reconn.enabled;
}

bool sensor_bt_should_attempt_reconnect(void)
{
    if (!s_reconn.enabled) {
        return false;
    }

    if (s_connected) {
        return false;
    }

    TickType_t now = xTaskGetTickCount();
    TickType_t elapsed = now - s_reconn.disconnect_time;

    return elapsed >= pdMS_TO_TICKS(s_reconn.scan_backoff_ms);
}

void sensor_bt_on_reconnect_failure(void)
{
    if (s_reconn.scan_backoff_ms < s_reconn.max_backoff_ms) {
        s_reconn.scan_backoff_ms *= 2;
        if (s_reconn.scan_backoff_ms > s_reconn.max_backoff_ms) {
            s_reconn.scan_backoff_ms = s_reconn.max_backoff_ms;
        }
        ESP_LOGI(TAG, "Reconnect backoff increased to %lu ms", (unsigned long)s_reconn.scan_backoff_ms);
    }
}

void sensor_bt_set_max_reconnect_backoff(uint32_t max_ms)
{
    s_reconn.max_backoff_ms = max_ms;
}

uint32_t sensor_bt_get_reconnect_backoff(void)
{
    return s_reconn.scan_backoff_ms;
}

bool sensor_bt_was_ever_connected(void)
{
    return s_reconn.was_ever_connected;
}
