#include "sensor_bt.h"

#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "spp_core.h"

static const char *TAG = "SENSOR_BT";

static volatile bool s_connected = false;
static volatile uint32_t s_handle = 0;
static sensor_bt_cal_cmd_cb_t s_on_cal_cmd = NULL;

static void handle_conn(uint32_t handle, const uint8_t *bda, bool connected, bool is_server_side)
{
    (void)bda;
    (void)is_server_side;
    if (connected) {
        s_handle = handle;
        s_connected = true;
        ESP_LOGI(TAG, "Połączono z centralą (handle=%lu)", (unsigned long)handle);
    } else {
        s_handle = 0;
        s_connected = false;
        ESP_LOGW(TAG, "Rozłączono z centralą");
    }
}

static void handle_rx(uint32_t handle, const uint8_t *bda, const uint8_t *data, size_t len)
{
    (void)handle;
    (void)bda;
    if (data != NULL && len >= 3 && strncmp((const char *)data, "CAL", 3) == 0) {
        ESP_LOGI(TAG, "Odebrano komendę CAL z centrali");
        if (s_on_cal_cmd != NULL) {
            s_on_cal_cmd();
        }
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

esp_err_t sensor_bt_send_sample_json(const imu_sample_t *sample)
{
    if (sample == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!sensor_bt_is_connected()) {
        return ESP_ERR_INVALID_STATE;
    }

    char line[192];
    int len = snprintf(
        line,
        sizeof(line),
        "{\"node\":%u,\"seq\":%lu,\"ts\":%lu,\"roll\":%.2f,\"pitch\":%.2f,\"yaw\":%.2f}\r\n",
        (unsigned)sample->node_id,
        (unsigned long)sample->seq,
        (unsigned long)sample->timestamp_ms,
        sample->roll,
        sample->pitch,
        sample->yaw
    );
    if (len <= 0 || len >= (int)sizeof(line)) {
        return ESP_ERR_INVALID_SIZE;
    }

    return spp_core_write(s_handle, (const uint8_t *)line, (size_t)len);
}
