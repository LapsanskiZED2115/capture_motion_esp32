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

/**
 * Initialize the Mahony filter state
 * Must be called before any other Mahony functions
 */
void mahony_init(void);

/**
 * Request calibration with optional stationary requirement
 * @param node_id Node identifier
 * @param require_stationary If true, calibration requires the sensor to be stationary
 */
void mahony_request_calibration(uint8_t node_id, bool require_stationary);

/**
 * Perform one step of the calibration process
 * @param node_id Node identifier
 * @param ax, ay, az Accelerometer values in g
 * @param gx, gy, gz Gyroscope values in deg/s
 * @return Current calibration state
 */
mahony_cal_state_t mahony_step_calibration(uint8_t node_id, float ax, float ay, float az,
                                           float gx, float gy, float gz);

/**
 * Get current calibration state
 * @return Current calibration state
 */
mahony_cal_state_t mahony_get_cal_state(void);

/**
 * Check if the sensor is stationary based on accelerometer and gyroscope values
 * @param ax, ay, az Accelerometer values in g
 * @param gx, gy, gz Gyroscope values in deg/s
 * @return true if stationary, false otherwise
 */
bool mahony_is_stationary(float ax, float ay, float az, float gx, float gy, float gz);

/**
 * Update Mahony filter with IMU data
 * Bounded execution time - all paths execute in constant time
 * @param ax, ay, az Accelerometer values in g (normalized if norm in [0.85, 1.15])
 * @param gx, gy, gz Gyroscope values in deg/s
 * @param dt Time delta in seconds (clamped to [0.005, 0.1] internally)
 */
void mahony_update(float ax, float ay, float az, float gx, float gy, float gz, float dt);

/**
 * Fill output sample with filtered quaternion and Euler angles
 * Bounded execution time - all paths execute in constant time
 * @param out Output sample structure
 */
void mahony_fill_sample(imu_sample_t *out);