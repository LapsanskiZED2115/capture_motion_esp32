#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "esp_err.h"

#include "imu_types.h"
#include "mpu6050_imu.h"
#include "mahony.h"
#include "sensor_bt.h"
#include "tasks/imu_task.h"
#include "tasks/spp_task.h"

#ifndef LOCAL_NODE_ID
#define LOCAL_NODE_ID           1U      // 1 = udo, 2 = kolano, 3 = stopa
#endif

#define SAMPLE_QUEUE_LEN        32U
#define IMU_PERIOD_MS           10U     // 100 Hz próbkowania i filtracji
#define SEND_EVERY_N_SAMPLES    2U      // 100 Hz / 2 = 50 Hz wysyłki po SPP
#define DEFAULT_DT              ((float)IMU_PERIOD_MS / 1000.0f)

#define SPP_SCAN_INTERVAL_MS     (4000U + LOCAL_NODE_ID * 600U)
#define SPP_SCAN_DURATION_1280MS 6U
#define SPP_RX_POLL_MS           50U

#define IMU_TASK_PRIORITY       6U
#define IMU_TASK_STACK_SIZE     4096U
#define SPP_TASK_PRIORITY       5U
#define SPP_TASK_STACK_SIZE     4096U

static void on_remote_calibration_request(void)
{
    imu_task_request_calibration(false);
}

static esp_err_t init_sensor_and_filter(void)
{
    esp_err_t err = mpu6050_imu_init(LOCAL_NODE_ID);
    if (err != ESP_OK) {
        return err;
    }

    mahony_init();
    mahony_request_calibration(LOCAL_NODE_ID, true);
    return ESP_OK;
}

static esp_err_t init_bluetooth(void)
{
#ifdef BT_DEVICE_NAME
    const char *dev_name = BT_DEVICE_NAME;
#else
    static char dev_name[32];
    snprintf(dev_name, sizeof(dev_name), "ESP32_IMU_%u", (unsigned)LOCAL_NODE_ID);
#endif

    const sensor_bt_config_t bt_cfg = {
        .device_name = dev_name,
        .service_name = "SPP_IMU_LINK",
        .target_central_name = "ESP32_CENTRAL_SPP",
        .on_cal_cmd = on_remote_calibration_request,
    };
    return sensor_bt_init(&bt_cfg);
}

static esp_err_t start_tasks(QueueHandle_t tx_queue)
{
    esp_err_t err;
    const imu_task_config_t imu_cfg = {
        .tx_queue = tx_queue,
        .is_connected_cb = sensor_bt_is_connected,
        .node_id = LOCAL_NODE_ID,
        .period_ms = IMU_PERIOD_MS,
        .send_every_n_samples = SEND_EVERY_N_SAMPLES,
        .default_dt = DEFAULT_DT,
        .priority = IMU_TASK_PRIORITY,
        .stack_size = IMU_TASK_STACK_SIZE,
    };
    err = imu_task_start(&imu_cfg);
    if (err != ESP_OK) {
        return err;
    }

    const spp_task_config_t spp_cfg = {
        .tx_queue = tx_queue,
        .scan_interval_ms = SPP_SCAN_INTERVAL_MS,
        .scan_duration_1280ms = SPP_SCAN_DURATION_1280MS,
        .rx_poll_ms = SPP_RX_POLL_MS,
        .priority = SPP_TASK_PRIORITY,
        .stack_size = SPP_TASK_STACK_SIZE,
    };
    return spp_task_start(&spp_cfg);
}

void app_main(void)
{
    QueueHandle_t tx_queue = xQueueCreate(SAMPLE_QUEUE_LEN, sizeof(imu_sample_t));
    configASSERT(tx_queue != NULL);

    ESP_ERROR_CHECK(init_sensor_and_filter());
    ESP_ERROR_CHECK(init_bluetooth());
    ESP_ERROR_CHECK(start_tasks(tx_queue));
}