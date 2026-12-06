#include "link_rx.h"

#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_log.h"

#define RING_CAP 32U
#define RING_NEAR_FULL_MARGIN 2U
#define DEFAULT_TOLERANCE_MS 4LL

static const char *TAG = "LINK_RX";

typedef struct {
    imu_sample_t buf[RING_CAP];
    size_t head;
    size_t count;
} role_ring_t;

static role_ring_t s_rings[CENTRAL_SENSOR_COUNT];
static SemaphoreHandle_t s_mutex = NULL;
static int64_t s_tol_ms = DEFAULT_TOLERANCE_MS;

static int64_t sample_ts_ms(const imu_sample_t *sample)
{
    return (int64_t)sample->timestamp_ms;
}

static size_t idx_from_oldest(const role_ring_t *r, size_t offset)
{
    size_t oldest = (r->head + RING_CAP - r->count) % RING_CAP;
    return (oldest + offset) % RING_CAP;
}

static void push_ring(role_ring_t *r, const imu_sample_t *s)
{
    r->buf[r->head] = *s;
    r->head = (r->head + 1U) % RING_CAP;
    if (r->count < RING_CAP) {
        r->count++;
    }
}

static void drop_up_to(role_ring_t *r, int64_t cutoff_ms)
{
    while (r->count > 0U) {
        size_t idx = idx_from_oldest(r, 0U);
        if (sample_ts_ms(&r->buf[idx]) <= cutoff_ms) {
            r->count--;
        } else {
            break;
        }
    }
}

static bool match_in_window(const role_ring_t *r, int64_t ref_ts_ms,
                            int64_t tol_ms, imu_sample_t *out)
{
    bool found = false;
    int64_t best_diff = tol_ms + 1;

    for (size_t i = 0; i < r->count; ++i) {
        const imu_sample_t *s = &r->buf[idx_from_oldest(r, i)];
        int64_t diff = llabs(sample_ts_ms(s) - ref_ts_ms);
        if (diff <= tol_ms && diff < best_diff) {
            best_diff = diff;
            *out = *s;
            found = true;
        }
    }
    return found;
}

static bool find_oldest_candidate_ts(int64_t *out_ts_ms)
{
    bool found = false;
    int64_t min_ts = 0;

    for (size_t i = 0; i < CENTRAL_SENSOR_COUNT; ++i) {
        if (s_rings[i].count == 0U) {
            continue;
        }
        int64_t oldest = sample_ts_ms(&s_rings[i].buf[idx_from_oldest(&s_rings[i], 0U)]);
        if (!found || oldest < min_ts) {
            min_ts = oldest;
            found = true;
        }
    }

    if (found) {
        *out_ts_ms = min_ts;
    }
    return found;
}

static bool any_ring_near_full(void)
{
    for (size_t i = 0; i < CENTRAL_SENSOR_COUNT; ++i) {
        if (s_rings[i].count >= (RING_CAP - RING_NEAR_FULL_MARGIN)) {
            return true;
        }
    }
    return false;
}

static uint8_t collect_window_matches(int64_t ref_ts_ms, central_synced_frame_t *frame)
{
    uint8_t matched = 0U;
    frame->ref_ts_ms = ref_ts_ms;
    frame->present_mask = 0U;

    for (size_t i = 0; i < CENTRAL_SENSOR_COUNT; ++i) {
        if (match_in_window(&s_rings[i], ref_ts_ms, s_tol_ms, &frame->samples[i])) {
            frame->present_mask |= (uint8_t)(1U << i);
            matched++;
        }
    }
    return matched;
}

esp_err_t link_rx_init(int64_t tolerance_ms)
{
    if (tolerance_ms <= 0) {
        return ESP_ERR_INVALID_ARG;
    }

    s_tol_ms = tolerance_ms;
    memset(s_rings, 0, sizeof(s_rings));

    if (s_mutex == NULL) {
        s_mutex = xSemaphoreCreateMutex();
        if (s_mutex == NULL) {
            return ESP_ERR_NO_MEM;
        }
    }
    return ESP_OK;
}

esp_err_t link_rx_push_sample(const imu_sample_t *sample)
{
    if (sample == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (sample->node_id < 1U || sample->node_id > CENTRAL_SENSOR_COUNT) {
        ESP_LOGW(TAG, "Invalid node_id=%u", (unsigned)sample->node_id);
        return ESP_ERR_INVALID_ARG;
    }

    xSemaphoreTake(s_mutex, portMAX_DELAY);
    push_ring(&s_rings[sample->node_id - 1U], sample);
    xSemaphoreGive(s_mutex);
    return ESP_OK;
}

esp_err_t link_rx_pop_frame(central_synced_frame_t *out_frame, bool require_all)
{
    if (out_frame == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t status = ESP_ERR_NOT_FOUND;
    xSemaphoreTake(s_mutex, portMAX_DELAY);

    int64_t ref_ts_ms = 0;
    if (find_oldest_candidate_ts(&ref_ts_ms)) {
        central_synced_frame_t frame;
        memset(&frame, 0, sizeof(frame));
        uint8_t matched = collect_window_matches(ref_ts_ms, &frame);
        bool full_set = (matched == CENTRAL_SENSOR_COUNT);
        bool near_full = any_ring_near_full();

        if (full_set || (!require_all && near_full)) {
            for (size_t i = 0; i < CENTRAL_SENSOR_COUNT; ++i) {
                drop_up_to(&s_rings[i], ref_ts_ms + s_tol_ms);
            }
            *out_frame = frame;
            status = ESP_OK;
        } else if (near_full) {
            ESP_LOGW(TAG, "Window overflow (mask=0x%X), advancing", (unsigned)frame.present_mask);
            for (size_t i = 0; i < CENTRAL_SENSOR_COUNT; ++i) {
                drop_up_to(&s_rings[i], ref_ts_ms);
            }
        }
    }

    xSemaphoreGive(s_mutex);
    return status;
}
