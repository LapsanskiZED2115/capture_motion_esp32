#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "imu_types.h"

typedef enum {
    MAHONY_CAL_IDLE = 0,
    MAHONY_CAL_WAIT_STILL,
    MAHONY_CAL_COLLECTING,
    MAHONY_CAL_DONE,
    MAHONY_CAL_FAILED,
} mahony_cal_state_t;

void mahony_init(void);

void mahony_request_calibration(uint8_t node_id, bool require_stationary);

mahony_cal_state_t mahony_step_calibration(uint8_t node_id, float ax, float ay, float az,
                                           float gx, float gy, float gz);

mahony_cal_state_t mahony_get_cal_state(void);
bool mahony_is_stationary(float ax, float ay, float az, float gx, float gy, float gz);

void mahony_update(float ax, float ay, float az, float gx, float gy, float gz, float dt);
void mahony_fill_sample(imu_sample_t *out);
