#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "esp_bt_defs.h"
#include "esp_spp_api.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    SPP_CORE_ROLE_SERVER = 0, // Centrala: nasłuchuje na połączenia SPP z sensorów
    SPP_CORE_ROLE_CLIENT = 1, // Sensor: łączy się po SPP z centralą
} spp_core_role_t;

typedef void (*spp_core_rx_cb_t)(uint32_t handle, const uint8_t *bda,
                                 const uint8_t *data, size_t len);
typedef void (*spp_core_conn_cb_t)(uint32_t handle, const uint8_t *bda,
                                  bool connected, bool is_server_side);
typedef void (*spp_core_auth_cb_t)(const uint8_t *bda, const char *device_name,
                                  bool success);

typedef struct {
    spp_core_role_t role;
    const char *device_name;         // Nazwa lokalnego urządzenia BT
    const char *service_name;        // Nazwa usługi SPP (serwer lub szukana przez klienta)
    const char *target_remote_name;  // Opcjonalnie dla klienta: nazwa centrali do wykrycia w GAP
    bool auto_accept_ssp;            // Automatyczne potwierdzanie SSP Numeric Comparison w trybie parowania
    spp_core_rx_cb_t on_rx;
    spp_core_conn_cb_t on_conn;
    spp_core_auth_cb_t on_auth;
} spp_core_config_t;

esp_err_t spp_core_init(const spp_core_config_t *cfg);
esp_err_t spp_core_set_discoverable(bool connectable, bool general_discoverable);
esp_err_t spp_core_start_discovery(uint32_t duration_1280ms);
esp_err_t spp_core_connect_bda(const uint8_t *bda);
esp_err_t spp_core_disconnect(uint32_t handle);
esp_err_t spp_core_write(uint32_t handle, const uint8_t *data, size_t len);
void spp_core_set_auto_accept_ssp(bool enable);

#ifdef __cplusplus
}
#endif
