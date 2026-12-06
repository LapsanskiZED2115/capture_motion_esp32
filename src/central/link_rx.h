#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "imu_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CENTRAL_SENSOR_COUNT 3U

typedef enum {
    CENTRAL_ROLE_UNKNOWN = 0,
    CENTRAL_ROLE_THIGH   = 1,
    CENTRAL_ROLE_KNEE    = 2,
    CENTRAL_ROLE_FOOT    = 3,
} central_sensor_role_t;

typedef struct {
    int64_t ref_ts_ms;
    uint8_t present_mask;
    imu_sample_t samples[CENTRAL_SENSOR_COUNT];
} central_synced_frame_t;

esp_err_t link_rx_init(int64_t tolerance_ms);
esp_err_t link_rx_push_sample(const imu_sample_t *sample);
esp_err_t link_rx_pop_frame(central_synced_frame_t *out_frame, bool require_all);

#ifdef __cplusplus
}
#endif
