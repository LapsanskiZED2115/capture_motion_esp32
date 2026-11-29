#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "imu_types.h"
#include "mpu6050_imu.h"
#include "mahony.h"
#include "bluetooth_spp.h"
#include "link_rx.h"

#include "device_mac.h"

static const char *TAG = "MAIN";

#define LOCAL_NODE_ID         0U
#define SAMPLE_QUEUE_LEN      32U
#define IMU_PERIOD_MS         10U     
//ile miliseknd mija pomeidzy meidzy jednym odczytem czujnika a kolejnym (100Hz)
//co ile ms czytasz czujnik i liczysz mahonego (100 razy na skeuden 10U)
#define SEND_EVERY_N_SAMPLES  10U    
//co ktora probke jest wysyalny na bluetooth 
#define DEFAULT_DT (IMU_PERIOD_MS / 1000.0f)

static QueueHandle_t s_tx_queue = NULL;


static void imu_producer_task(void *pvParameters)
{
    (void)pvParameters;
    imu_sample_t sample;
    uint32_t sample_counter = 0;
    uint32_t sent_seq = 0;
    int64_t last_time_us = esp_timer_get_time();
    TickType_t last_wake_time = xTaskGetTickCount();

    while (true) {
        if (mpu6050_imu_read(&sample) == ESP_OK) {

            int64_t now_us = esp_timer_get_time();
            float dt = (now_us - last_time_us) / 1000000.0f;
            //1000000, poniewaz esp_timer_get_time() zwraca czas w mikrosekundach a my chcemy w sekundach

            last_time_us = now_us;
            if (dt <= 0.0f || dt > 0.1f) dt = DEFAULT_DT;

            mahony_update(sample.ax, sample.ay, sample.az,
                          sample.gx, sample.gy, sample.gz, dt);

            if (++sample_counter >= SEND_EVERY_N_SAMPLES) {
                sample_counter = 0;

                mahony_fill_sample(&sample);
                sample.seq = sent_seq++;

                if (sample.seq % 2 == 0) {
                    printf("roll=%.2f pitch=%.2f yaw=%.2f\n", sample.roll, sample.pitch, sample.yaw);
                }

                if (xQueueSend(s_tx_queue, &sample, 0) != pdTRUE) {
                    ESP_LOGW(TAG, "Kolejka nadawcza pełna, pominięto próbkę seq=%lu", (unsigned long)sample.seq);
                }
            }
        }

        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(IMU_PERIOD_MS));
    }
}






static void spp_sender_task(void *pvParameters)
{
    (void)pvParameters;
    imu_sample_t sample;

    while (true) {
        if (xQueueReceive(s_tx_queue, &sample, portMAX_DELAY) == pdTRUE) {
            if (bt_spp_is_connected()) {
                bt_spp_send_sample_json(&sample);
            }
        }
    }
}

void app_main(void)
{
    s_tx_queue = xQueueCreate(SAMPLE_QUEUE_LEN, sizeof(imu_sample_t));
    configASSERT(s_tx_queue != NULL);

    ESP_ERROR_CHECK(mpu6050_imu_init(LOCAL_NODE_ID));

    mahony_init();
    mahony_calibrate(LOCAL_NODE_ID);

    bt_spp_config_t spp_cfg = {
        .device_name = "ESP32_MPU6050_SPP",
        .service_name = "SPP_IMU_STREAM",
    };
    ESP_ERROR_CHECK(bt_spp_init(&spp_cfg));
    ESP_ERROR_CHECK(link_rx_init(s_tx_queue));

    device_mac_print();
    xTaskCreate(imu_producer_task, "imu_prod", 4096, NULL, 6, NULL);
    xTaskCreate(spp_sender_task, "spp_send", 4096, NULL, 5, NULL);
}