#pragma once
#include <stdint.h>
#include "imu_types.h"

void mahony_init(void);

void mahony_calibrate(uint8_t node_id);

void mahony_update(float ax, float ay, float az, float gx, float gy, float gz, float dt);

void mahony_fill_sample(imu_sample_t *out);