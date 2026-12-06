#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "driver/uart.h"
#include "esp_err.h"
#include "esp_log.h"

#include "imu_types.h"
#include "link_rx.h"
#include "spp_core.h"
#include "tasks/tx_task.h"

#define CENTRAL_UART_PORT        UART_NUM_0
#define CENTRAL_UART_BAUD        115200
#define CENTRAL_UART_RX_BUF_SIZE 4096

#define CENTRAL_SPP_SERVICE_NAME "SPP_IMU_LINK"
#define CENTRAL_SYNC_TOL_MS      4LL
#define CENTRAL_POLL_PERIOD_MS   20U
#define CENTRAL_REQUIRE_ALL      true
#define CENTRAL_TX_PRIORITY      6U
#define CENTRAL_TX_STACK_SIZE    4096U

#ifndef BT_DEVICE_NAME
#define BT_DEVICE_NAME "ESP32_CENTRAL_SPP"
#endif

#define WIRE_SYNC_0 0xAAU
#define WIRE_SYNC_1 0x55U

typedef struct __attribute__((packed)) {
    uint8_t sync0;
    uint8_t sync1;
    imu_sample_t sample;
    uint8_t checksum;
} wire_sample_packet_t;

static const char *TAG = "CENTRAL_MAIN";

static uint8_t compute_packet_xor(const uint8_t *data, size_t len)
{
    uint8_t acc = 0U;
    for (size_t i = 0; i < len; ++i) {
        acc ^= data[i];
    }
    return acc;
}

static void handle_spp_connection(uint32_t handle, const uint8_t *bda,
                                  bool connected, bool is_server_side)
{
    (void)is_server_side;
    ESP_LOGI(TAG, "SPP handle=%lu [%02X:%02X:%02X:%02X:%02X:%02X] %s",
             (unsigned long)handle,
             bda[0], bda[1], bda[2], bda[3], bda[4], bda[5],
             connected ? "connected" : "disconnected");
}

static void handle_spp_rx(uint32_t handle, const uint8_t *bda,
                          const uint8_t *data, size_t len)
{
    (void)handle;
    (void)bda;
    if (data == NULL || len == 0U) {
        return;
    }

    static uint8_t stream_buf[sizeof(wire_sample_packet_t) * 4U];
    static size_t stream_len = 0U;

    if (len > sizeof(stream_buf) - stream_len) {
        stream_len = 0U;
    }
    memcpy(&stream_buf[stream_len], data, len);
    stream_len += len;

    size_t offset = 0U;
    while (offset + sizeof(wire_sample_packet_t) <= stream_len) {
        if (stream_buf[offset] != WIRE_SYNC_0 || stream_buf[offset + 1U] != WIRE_SYNC_1) {
            offset++;
            continue;
        }

        wire_sample_packet_t pkt;
        memcpy(&pkt, &stream_buf[offset], sizeof(pkt));
        uint8_t expected = compute_packet_xor((const uint8_t *)&pkt,
                                              sizeof(pkt) - sizeof(pkt.checksum));
        if (expected == pkt.checksum) {
            imu_sample_t sample = pkt.sample;
            link_rx_push_sample(&sample);
        }
        offset += sizeof(wire_sample_packet_t);
    }

    if (offset > 0U) {
        memmove(stream_buf, &stream_buf[offset], stream_len - offset);
        stream_len -= offset;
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
