#pragma once

#include <stdint.h>
#include <stdbool.h>



typedef struct {
    uint8_t node_id;      
    uint32_t seq;
    uint32_t timestamp_ms;
    float ax;             // [g]
    float ay;             // [g]
    float az;             // [g]
    float gx;             // [deg/s]
    float gy;             // [deg/s]
    float gz;             // [deg/s]
    float qw;             // [unitless]
    float qx;             // [unitless]
    float qy;             // [unitless]
    float qz;             // [unitless]
    float roll;           // [deg]
    float pitch;          // [deg]
    float yaw;            // [deg]
} imu_sample_t;
