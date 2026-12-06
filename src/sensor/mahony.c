#include "mahony.h"
#include <stdio.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "mpu6050_imu.h"
#include "esp_log.h"

static const char *TAG = "MAHONY";

#define NUMBER_OF_CALIBRATION_SAMPLES  200
#define STILL_WINDOW_SAMPLES           40     // np. 0.4 s bezruchu przy 100 Hz
#define MAX_CAL_ATTEMPTS               1500   // limit próbek przed błędem

#define ACC_NORM_MIN                   0.92f
#define ACC_NORM_MAX                   1.08f
#define GYRO_STILL_MAX_DPS             4.0f

#define DEG_TO_RAD                     0.017453292519943295f
#define RAD_TO_DEG                     57.29577951308232f
#define MAHONY_KP                      2.5f
#define MAHONY_KI                      0.05f

typedef struct { float w, x, y, z; } quaternion_t;
typedef struct { float x, y, z; } vec3_t;

typedef struct {
    uint8_t id;
    vec3_t gyro_bias_dps;
    vec3_t prev_gyro_rad;
    vec3_t integral_fb;

    quaternion_t q;
    quaternion_t q_cal_inv;
    quaternion_t q_segment;

    mahony_cal_state_t cal_state;
    bool cal_require_stationary;
    int still_count;
    int collected_count;
    int total_attempts;
    vec3_t a_sum;
    vec3_t g_sum;
} imu_state_t;

static imu_state_t s_imu;

// kwaterniony

static quaternion_t quat_multiply(quaternion_t a, quaternion_t b)
{
    return (quaternion_t){
        .w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        .x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        .y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        .z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w
    };
}

static quaternion_t quat_conjugate(quaternion_t q)
{
    return (quaternion_t){ q.w, -q.x, -q.y, -q.z };
}

static void quat_to_euler_deg(quaternion_t q, float* roll, float* pitch, float* yaw)
{
    *roll = atan2f(2.0f * (q.w * q.x + q.y * q.z), 1.0f - 2.0f * (q.x * q.x + q.y * q.y)) * RAD_TO_DEG;
    float sinp = 2.0f * (q.w * q.y - q.z * q.x);
    *pitch = (fabsf(sinp) >= 1.0f) ? copysignf(90.0f, sinp) : asinf(sinp) * RAD_TO_DEG;
    *yaw = atan2f(2.0f * (q.w * q.z + q.x * q.y), 1.0f - 2.0f * (q.y * q.y + q.z * q.z)) * RAD_TO_DEG;
}

// kalibracja+filtr

static void imu_calibrate_from_sums(imu_state_t* imu, uint8_t id, vec3_t a_sum, vec3_t g_sum, int count)
{
    imu->id = id;

    imu->gyro_bias_dps.x = g_sum.x / count;
    imu->gyro_bias_dps.y = g_sum.y / count;
    imu->gyro_bias_dps.z = g_sum.z / count;

    imu->prev_gyro_rad = (vec3_t){ 0.0f, 0.0f, 0.0f };
    imu->integral_fb   = (vec3_t){ 0.0f, 0.0f, 0.0f };

    float ax = a_sum.x / count;
    float ay = a_sum.y / count;
    float az = a_sum.z / count;
    float norm = sqrtf(ax * ax + ay * ay + az * az);

    if (norm > 0.0001f)
    {
        ax /= norm;
        ay /= norm;
        az /= norm;
    }
    else
    {
        ax = 0.0f; ay = 0.0f; az = 1.0f;
    }

    // obrot osi z do orientacji zmierzonej przez akcelerometr
    if (az < -0.9999f)
    {
        imu->q = (quaternion_t){ 0.0f, 1.0f, 0.0f, 0.0f };
    }
    else
    {
        float qw = 1.0f + az;
        float qx = ay;
        float qy = -ax;
        float qz = 0.0f;

        float q_norm = sqrtf(qw * qw + qx * qx + qy * qy + qz * qz);
        imu->q.w = qw / q_norm;
        imu->q.x = qx / q_norm;
        imu->q.y = qy / q_norm;
        imu->q.z = qz / q_norm;
    }

    imu->q_cal_inv = quat_conjugate(imu->q);
    imu->q_segment = (quaternion_t){ 1.0f, 0.0f, 0.0f, 0.0f };
}

static void imu_update(imu_state_t* imu, vec3_t accel_g, vec3_t gyro_dps, float dt)
{
    float gx_dps = gyro_dps.x - imu->gyro_bias_dps.x;
    float gy_dps = gyro_dps.y - imu->gyro_bias_dps.y;
    float gz_dps = gyro_dps.z - imu->gyro_bias_dps.z;

    // pozbycie się szumu w spoczynku
    if (fabsf(gx_dps) < 0.25f) gx_dps = 0.0f;
    if (fabsf(gy_dps) < 0.25f) gy_dps = 0.0f;
    if (fabsf(gz_dps) < 0.25f) gz_dps = 0.0f;

    float gx = gx_dps * DEG_TO_RAD;
    float gy = gy_dps * DEG_TO_RAD;
    float gz = gz_dps * DEG_TO_RAD;

    // calkowanie zyro
    float gx_avg = 0.5f * (imu->prev_gyro_rad.x + gx);
    float gy_avg = 0.5f * (imu->prev_gyro_rad.y + gy);
    float gz_avg = 0.5f * (imu->prev_gyro_rad.z + gz);

    imu->prev_gyro_rad.x = gx;
    imu->prev_gyro_rad.y = gy;
    imu->prev_gyro_rad.z = gz;

    float ax = accel_g.x, ay = accel_g.y, az = accel_g.z;
    float q0 = imu->q.w, q1 = imu->q.x, q2 = imu->q.y, q3 = imu->q.z;
    float norm = sqrtf(ax * ax + ay * ay + az * az);

    // wylaczenie korekcji akcelerometrem przy większych przyspieszeniach
    if (norm > 0.85f && norm < 1.15f)
    {
        ax /= norm; ay /= norm; az /= norm;

        float vx = 2.0f * (q1 * q3 - q0 * q2);
        float vy = 2.0f * (q0 * q1 + q2 * q3);
        float vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

        float ex = (ay * vz - az * vy);
        float ey = (az * vx - ax * vz);
        float ez = (ax * vy - ay * vx);

        //douczanie biasu
        imu->integral_fb.x += MAHONY_KI * ex * dt;
        imu->integral_fb.y += MAHONY_KI * ey * dt;
        imu->integral_fb.z += MAHONY_KI * ez * dt;

        gx_avg += MAHONY_KP * ex + imu->integral_fb.x;
        gy_avg += MAHONY_KP * ey + imu->integral_fb.y;
        gz_avg += MAHONY_KP * ez + imu->integral_fb.z;
    }

    float half_dt = 0.5f * dt;
    float qa = q0, qb = q1, qc = q2;
    q0 += (-qb * gx_avg - qc * gy_avg - q3 * gz_avg) * half_dt;
    q1 += ( qa * gx_avg + qc * gz_avg - q3 * gy_avg) * half_dt;
    q2 += ( qa * gy_avg - qb * gz_avg + q3 * gx_avg) * half_dt;
    q3 += ( qa * gz_avg + qb * gy_avg - qc * gx_avg) * half_dt;

    float q_norm = sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    if (q_norm > 0.0001f)
    {
        imu->q.w = q0 / q_norm;
        imu->q.x = q1 / q_norm;
        imu->q.y = q2 / q_norm;
        imu->q.z = q3 / q_norm;
    }
    else
    {
        imu->q = (quaternion_t){ 1.0f, 0.0f, 0.0f, 0.0f };
    }

    imu->q_segment = quat_multiply(imu->q, imu->q_cal_inv);
}

// API

bool mahony_is_stationary(float ax, float ay, float az, float gx, float gy, float gz)
{
    float acc_norm = sqrtf(ax * ax + ay * ay + az * az);
    float gyro_norm = sqrtf(gx * gx + gy * gy + gz * gz);

    bool acc_ok = (acc_norm >= ACC_NORM_MIN) && (acc_norm <= ACC_NORM_MAX);
    bool gyro_ok = (gyro_norm <= GYRO_STILL_MAX_DPS);
    return acc_ok && gyro_ok;
}

void mahony_request_calibration(uint8_t node_id, bool require_stationary)
{
    s_imu.id = node_id;
    s_imu.cal_require_stationary = require_stationary;
    s_imu.still_count = 0;
    s_imu.collected_count = 0;
    s_imu.total_attempts = 0;
    s_imu.a_sum = (vec3_t){ 0.0f, 0.0f, 0.0f };
    s_imu.g_sum = (vec3_t){ 0.0f, 0.0f, 0.0f };

    s_imu.cal_state = require_stationary ? MAHONY_CAL_WAIT_STILL : MAHONY_CAL_COLLECTING;
    ESP_LOGI(TAG, "Żądanie kalibracji (node=%u, wait_still=%d)",
             (unsigned)node_id, (int)require_stationary);
}

mahony_cal_state_t mahony_step_calibration(uint8_t node_id, float ax, float ay, float az,
                                           float gx, float gy, float gz)
{
    if (s_imu.cal_state != MAHONY_CAL_WAIT_STILL && s_imu.cal_state != MAHONY_CAL_COLLECTING) {
        return s_imu.cal_state;
    }

    s_imu.total_attempts++;
    if (s_imu.total_attempts > MAX_CAL_ATTEMPTS) {
        s_imu.cal_state = MAHONY_CAL_FAILED;
        ESP_LOGW(TAG, "Kalibracja nieudana - przekroczono limit prób");
        return s_imu.cal_state;
    }

    bool still = mahony_is_stationary(ax, ay, az, gx, gy, gz);

    if (s_imu.cal_state == MAHONY_CAL_WAIT_STILL) {
        if (still) {
            s_imu.still_count++;
            if (s_imu.still_count >= STILL_WINDOW_SAMPLES) {
                s_imu.collected_count = 0;
                s_imu.a_sum = (vec3_t){ 0.0f, 0.0f, 0.0f };
                s_imu.g_sum = (vec3_t){ 0.0f, 0.0f, 0.0f };
                s_imu.cal_state = MAHONY_CAL_COLLECTING;
                ESP_LOGI(TAG, "Wykryto bezruch - zbieram próbki kalibracji...");
            }
        } else {
            s_imu.still_count = 0;
        }
        return s_imu.cal_state;
    }

    /* MAHONY_CAL_COLLECTING */
    if (s_imu.cal_require_stationary && !still) {
        ESP_LOGW(TAG, "Wykryto ruch w trakcie kalibracji - wracam do oczekiwania na bezruch");
        s_imu.still_count = 0;
        s_imu.collected_count = 0;
        s_imu.cal_state = MAHONY_CAL_WAIT_STILL;
        return s_imu.cal_state;
    }

    s_imu.a_sum.x += ax;
    s_imu.a_sum.y += ay;
    s_imu.a_sum.z += az;
    s_imu.g_sum.x += gx;
    s_imu.g_sum.y += gy;
    s_imu.g_sum.z += gz;
    s_imu.collected_count++;

    if (s_imu.collected_count >= NUMBER_OF_CALIBRATION_SAMPLES) {
        imu_calibrate_from_sums(&s_imu, node_id, s_imu.a_sum, s_imu.g_sum, s_imu.collected_count);
        s_imu.cal_state = MAHONY_CAL_DONE;
        ESP_LOGI(TAG, "Kalibracja OK (n=%d, bias=[%.2f, %.2f, %.2f])",
                 s_imu.collected_count,
                 s_imu.gyro_bias_dps.x, s_imu.gyro_bias_dps.y, s_imu.gyro_bias_dps.z);
    }

    return s_imu.cal_state;
}

mahony_cal_state_t mahony_get_cal_state(void)
{
    return s_imu.cal_state;
}

void mahony_init(void)
{
    s_imu = (imu_state_t){
        .q = { 1.0f, 0.0f, 0.0f, 0.0f },
        .q_cal_inv = { 1.0f, 0.0f, 0.0f, 0.0f },
        .q_segment = { 1.0f, 0.0f, 0.0f, 0.0f }
    };
}

void mahony_calibrate(uint8_t node_id)
{
    printf("Kalibracja... \n");
    vec3_t a_sum = { 0 }, g_sum = { 0 };
    int valid_samples = 0;
    int attempts = 0;

    // zbieramy probki tylko wtedy, gdy czujnik nie drga
    while (valid_samples < NUMBER_OF_CALIBRATION_SAMPLES && attempts < 600)
    {
        imu_sample_t sample;
        if (mpu6050_imu_read(&sample) == ESP_OK)
        {
            vec3_t acc_sample  = { sample.ax, sample.ay, sample.az };
            vec3_t gyro_sample = { sample.gx, sample.gy, sample.gz };

            float gyro_mag = sqrtf(gyro_sample.x * gyro_sample.x +
                                   gyro_sample.y * gyro_sample.y +
                                   gyro_sample.z * gyro_sample.z);
            if (gyro_mag < 8.0f)
            {
                a_sum.x += acc_sample.x; a_sum.y += acc_sample.y; a_sum.z += acc_sample.z;
                g_sum.x += gyro_sample.x; g_sum.y += gyro_sample.y; g_sum.z += gyro_sample.z;
                valid_samples++;
            }
        }
        attempts++;
        vTaskDelay(pdMS_TO_TICKS(5));
    }

    if (valid_samples > 0)
    {
        imu_calibrate_from_sums(&s_imu, node_id, a_sum, g_sum, valid_samples);
        printf("Kalibracja zakonczona (Probek: %d | Bias: %.2f, %.2f, %.2f)\n",
               valid_samples, s_imu.gyro_bias_dps.x, s_imu.gyro_bias_dps.y, s_imu.gyro_bias_dps.z);
    }
    else
    {
        printf("Blad kalibracji - brak odczytow I2C lub ciagly ruch!\n");
    }
}

void mahony_update(float ax, float ay, float az, float gx, float gy, float gz, float dt)
{
    vec3_t acc_g    = { ax, ay, az };
    vec3_t gyro_dps = { gx, gy, gz };
    imu_update(&s_imu, acc_g, gyro_dps, dt);
}

void mahony_fill_sample(imu_sample_t *out)
{
    out->qw = s_imu.q_segment.w;
    out->qx = s_imu.q_segment.x;
    out->qy = s_imu.q_segment.y;
    out->qz = s_imu.q_segment.z;

    quat_to_euler_deg(s_imu.q_segment, &out->roll, &out->pitch, &out->yaw);
}
