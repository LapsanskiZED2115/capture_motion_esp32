#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include "imu_types.h"

#define MOCAP_SYNC_0 0xAAU
#define MOCAP_SYNC_1 0x55U

typedef enum {
    MOCAP_PKT_DATA      = 0x01, // Payload: imu_sample_t
    MOCAP_PKT_SYNC_REQ  = 0x02, // Payload: mocap_sync_payload_t (Centrala -> Sensor)
    MOCAP_PKT_SYNC_RESP = 0x03, // Payload: mocap_sync_payload_t (Sensor -> Centrala)
    MOCAP_PKT_CMD       = 0x04, // Payload: uint8_t cmd (np. 'C' = kalibracja)
} mocap_pkt_type_t;

typedef struct __attribute__((packed)) {
    int64_t t1_central_ms;
    int64_t t2_sensor_ms;
} mocap_sync_payload_t;

#define MOCAP_MAX_PAYLOAD 72U
_Static_assert(sizeof(imu_sample_t) <= MOCAP_MAX_PAYLOAD, "imu_sample_t przekracza MOCAP_MAX_PAYLOAD");

typedef struct __attribute__((packed)) {
    uint8_t sync0;
    uint8_t sync1;
    uint8_t type;
    uint8_t payload_len;
    uint8_t payload[MOCAP_MAX_PAYLOAD];
    uint8_t checksum;
} mocap_wire_packet_t;

static inline uint8_t mocap_calc_xor(const uint8_t *data, size_t len)
{
    uint8_t acc = 0U;
    for (size_t i = 0; i < len; ++i) {
        acc ^= data[i];
    }
    return acc;
}

static inline void mocap_build_packet(mocap_wire_packet_t *pkt, uint8_t type,
                                      const void *payload, uint8_t payload_len)
{
    memset(pkt, 0, sizeof(*pkt));
    pkt->sync0 = MOCAP_SYNC_0;
    pkt->sync1 = MOCAP_SYNC_1;
    pkt->type = type;
    pkt->payload_len = payload_len;
    if (payload != NULL && payload_len > 0 && payload_len <= MOCAP_MAX_PAYLOAD) {
        memcpy(pkt->payload, payload, payload_len);
    }
    pkt->checksum = mocap_calc_xor((const uint8_t *)pkt,
                                   sizeof(*pkt) - sizeof(pkt->checksum));
}