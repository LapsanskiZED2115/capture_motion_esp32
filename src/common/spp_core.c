#include "spp_core.h"

#include <stdio.h>
#include <string.h>

#include "nvs_flash.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_gap_bt_api.h"
#include "esp_bt_device.h"

static const char *TAG = "SPP_CORE";

#define SPP_CORE_MAX_LINKS 4

typedef struct {
    bool active;
    uint32_t handle;
    bool is_server_side;
    uint8_t bda[ESP_BD_ADDR_LEN];
} spp_link_slot_t;

static spp_link_slot_t s_links[SPP_CORE_MAX_LINKS];
static spp_core_role_t s_role = SPP_CORE_ROLE_SERVER;
static char s_device_name[32] = "ESP32_SPP_NODE";
static char s_service_name[32] = "SPP_IMU_LINK";
static char s_target_remote_name[32] = {0};
static bool s_auto_accept_ssp = true;

static bool s_sdp_target_valid = false;
static uint8_t s_sdp_target_bda[ESP_BD_ADDR_LEN] = {0};

static spp_core_rx_cb_t s_on_rx = NULL;
static spp_core_conn_cb_t s_on_conn = NULL;
static spp_core_auth_cb_t s_on_auth = NULL;

static spp_link_slot_t *alloc_link(uint32_t handle, const uint8_t *bda, bool is_server_side)
{
    spp_link_slot_t *free_slot = NULL;
    for (int i = 0; i < SPP_CORE_MAX_LINKS; ++i) {
        if (s_links[i].active && s_links[i].handle == handle) {
            return &s_links[i];
        }
        if (!s_links[i].active && free_slot == NULL) {
            free_slot = &s_links[i];
        }
    }
    if (free_slot != NULL) {
        free_slot->active = true;
        free_slot->handle = handle;
        free_slot->is_server_side = is_server_side;
        if (bda != NULL) {
            memcpy(free_slot->bda, bda, ESP_BD_ADDR_LEN);
        } else {
            memset(free_slot->bda, 0, ESP_BD_ADDR_LEN);
        }
    }
    return free_slot;
}

static spp_link_slot_t *find_link_by_handle(uint32_t handle)
{
    for (int i = 0; i < SPP_CORE_MAX_LINKS; ++i) {
        if (s_links[i].active && s_links[i].handle == handle) {
            return &s_links[i];
        }
    }
    return NULL;
}

static void release_link(uint32_t handle, uint8_t out_bda[ESP_BD_ADDR_LEN], bool *out_srv)
{
    spp_link_slot_t *slot = find_link_by_handle(handle);
    if (slot != NULL) {
        if (out_bda != NULL) {
            memcpy(out_bda, slot->bda, ESP_BD_ADDR_LEN);
        }
        if (out_srv != NULL) {
            *out_srv = slot->is_server_side;
        }
        slot->active = false;
        slot->handle = 0;
    } else {
        if (out_bda != NULL) {
            memset(out_bda, 0, ESP_BD_ADDR_LEN);
        }
        if (out_srv != NULL) {
            *out_srv = (s_role == SPP_CORE_ROLE_SERVER);
        }
    }
}

static void extract_remote_name_from_disc_res(const esp_bt_gap_cb_param_t *param,
                                             char *out_name, size_t out_len)
{
    out_name[0] = '\0';
    if (param == NULL || out_len == 0) {
        return;
    }

    for (int i = 0; i < param->disc_res.num_prop; ++i) {
        esp_bt_gap_dev_prop_t *p = &param->disc_res.prop[i];
        if (p->val == NULL || p->len <= 0) {
            continue;
        }

        if (p->type == ESP_BT_GAP_DEV_PROP_BDNAME) {
            size_t copy_len = ((size_t)p->len < out_len - 1) ? (size_t)p->len : (out_len - 1);
            memcpy(out_name, p->val, copy_len);
            out_name[copy_len] = '\0';
            if (out_name[0] != '\0') {
                return;
            }
        } else if (p->type == ESP_BT_GAP_DEV_PROP_EIR) {
            uint8_t name_len = 0;
            uint8_t *name_ptr = esp_bt_gap_resolve_eir_data((uint8_t *)p->val,
                                                            ESP_BT_EIR_TYPE_CMPL_LOCAL_NAME,
                                                            &name_len);
            if (name_ptr == NULL) {
                name_ptr = esp_bt_gap_resolve_eir_data((uint8_t *)p->val,
                                                       ESP_BT_EIR_TYPE_SHORT_LOCAL_NAME,
                                                       &name_len);
            }
            if (name_ptr != NULL && name_len > 0) {
                size_t copy_len = ((size_t)name_len < out_len - 1) ? (size_t)name_len : (out_len - 1);
                memcpy(out_name, name_ptr, copy_len);
                out_name[copy_len] = '\0';
                return;
            }
        }
    }
}

static void bt_gap_cb(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *param)
{
    switch (event) {
    case ESP_BT_GAP_AUTH_CMPL_EVT: {
        bool ok = (param->auth_cmpl.stat == ESP_BT_STATUS_SUCCESS);
        const char *dev_name = (const char *)param->auth_cmpl.device_name;
        if (ok) {
            ESP_LOGI(TAG, "Parowanie/uwierzytelnianie OK: %s", dev_name);
        } else {
            ESP_LOGW(TAG, "Parowanie/uwierzytelnianie błąd: %d", param->auth_cmpl.stat);
        }
        if (s_on_auth != NULL) {
            s_on_auth(param->auth_cmpl.bda, dev_name, ok);
        }
        break;
    }

    case ESP_BT_GAP_CFM_REQ_EVT:
        ESP_LOGI(TAG, "SSP Numeric Comparison: %lu (auto_accept=%d)",
                 (unsigned long)param->cfm_req.num_val, (int)s_auto_accept_ssp);
        esp_bt_gap_ssp_confirm_reply(param->cfm_req.bda, s_auto_accept_ssp);
        break;

    case ESP_BT_GAP_KEY_NOTIF_EVT:
        ESP_LOGI(TAG, "SSP Passkey: %lu", (unsigned long)param->key_notif.passkey);
        break;

    case ESP_BT_GAP_DISC_RES_EVT: {
        if (s_role == SPP_CORE_ROLE_CLIENT && s_target_remote_name[0] != '\0') {
            char remote_name[32];
            extract_remote_name_from_disc_res(param, remote_name, sizeof(remote_name));
            if (strcmp(remote_name, s_target_remote_name) == 0) {
                ESP_LOGI(TAG, "Znaleziono centralę '%s', zatrzymuję skan i łączę SDP...", remote_name);
                esp_bt_gap_cancel_discovery();
                spp_core_connect_bda(param->disc_res.bda);
            }
        }
        break;
    }

    case ESP_BT_GAP_DISC_STATE_CHANGED_EVT:
        ESP_LOGD(TAG, "Stan skanowania GAP: %d", param->disc_st_chg.state);
        break;

    default:
        break;
    }
}

static void spp_cb(esp_spp_cb_event_t event, esp_spp_cb_param_t *param)
{
    switch (event) {
    case ESP_SPP_INIT_EVT:
        if (param->init.status == ESP_SPP_SUCCESS) {
            esp_bt_gap_set_device_name(s_device_name);
            if (s_role == SPP_CORE_ROLE_SERVER) {
                esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE);
                esp_spp_start_srv(ESP_SPP_SEC_AUTHENTICATE, ESP_SPP_ROLE_SLAVE, 0, s_service_name);
            } else {
                esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);
                ESP_LOGI(TAG, "Klient SPP gotowy (%s)", s_device_name);
            }
        } else {
            ESP_LOGE(TAG, "Błąd inicjalizacji SPP: %d", param->init.status);
        }
        break;

    case ESP_SPP_START_EVT:
        if (param->start.status == ESP_SPP_SUCCESS) {
            ESP_LOGI(TAG, "Serwer SPP uruchomiony (%s / %s)", s_device_name, s_service_name);
        } else {
            ESP_LOGE(TAG, "Błąd startu serwera SPP: %d", param->start.status);
        }
        break;

    case ESP_SPP_SRV_OPEN_EVT: {
        spp_link_slot_t *slot = alloc_link(param->srv_open.handle, param->srv_open.rem_bda, true);
        uint8_t bda_copy[ESP_BD_ADDR_LEN] = {0};
        if (slot != NULL) {
            memcpy(bda_copy, slot->bda, ESP_BD_ADDR_LEN);
        }
        if (s_on_conn != NULL) {
            s_on_conn(param->srv_open.handle, bda_copy, true, true);
        }
        break;
    }

    case ESP_SPP_DISCOVERY_COMP_EVT:
        if (param->disc_comp.status == ESP_SPP_SUCCESS && param->disc_comp.scn_num > 0) {
            if (!s_sdp_target_valid) {
                ESP_LOGW(TAG, "SDP OK, ale brak zapisanego adresu docelowego BDA");
                break;
            }
            ESP_LOGI(TAG, "SDP OK (scn=%d), łączę z usługą SPP...", param->disc_comp.scn[0]);
            esp_spp_connect(ESP_SPP_SEC_AUTHENTICATE, ESP_SPP_ROLE_MASTER,
                            param->disc_comp.scn[0], s_sdp_target_bda);
        } else {
            ESP_LOGW(TAG, "SDP nie znalazło usługi '%s' (status=%d)",
                     s_service_name, param->disc_comp.status);
        }
        break;

    case ESP_SPP_OPEN_EVT: {
        spp_link_slot_t *slot = alloc_link(param->open.handle, param->open.rem_bda, false);
        uint8_t bda_copy[ESP_BD_ADDR_LEN] = {0};
        if (slot != NULL) {
            memcpy(bda_copy, slot->bda, ESP_BD_ADDR_LEN);
        }
        if (s_on_conn != NULL) {
            s_on_conn(param->open.handle, bda_copy, true, false);
        }
        break;
    }

    case ESP_SPP_CLOSE_EVT: {
        uint8_t bda_copy[ESP_BD_ADDR_LEN] = {0};
        bool was_srv = false;
        release_link(param->close.handle, bda_copy, &was_srv);
        if (s_on_conn != NULL) {
            s_on_conn(param->close.handle, bda_copy, false, was_srv);
        }
        break;
    }

    case ESP_SPP_DATA_IND_EVT: {
        spp_link_slot_t *slot = find_link_by_handle(param->data_ind.handle);
        const uint8_t *bda_ptr = (slot != NULL) ? slot->bda : NULL;
        if (s_on_rx != NULL && param->data_ind.data != NULL && param->data_ind.len > 0) {
            s_on_rx(param->data_ind.handle, bda_ptr, param->data_ind.data, (size_t)param->data_ind.len);
        }
        break;
    }

    case ESP_SPP_WRITE_EVT:
        if (param->write.status != ESP_SPP_SUCCESS) {
            ESP_LOGW(TAG, "Błąd zapisu SPP (handle=%lu): %d",
                     (unsigned long)param->write.handle, param->write.status);
        }
        break;

    default:
        break;
    }
}

static esp_err_t ensure_nvs_ready(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    return ret;
}

esp_err_t spp_core_init(const spp_core_config_t *cfg)
{
    if (cfg == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    memset(s_links, 0, sizeof(s_links));
    s_role = cfg->role;
    s_auto_accept_ssp = cfg->auto_accept_ssp;
    s_on_rx = cfg->on_rx;
    s_on_conn = cfg->on_conn;
    s_on_auth = cfg->on_auth;
    s_sdp_target_valid = false;

    if (cfg->device_name != NULL) {
        snprintf(s_device_name, sizeof(s_device_name), "%s", cfg->device_name);
    }
    if (cfg->service_name != NULL) {
        snprintf(s_service_name, sizeof(s_service_name), "%s", cfg->service_name);
    }
    if (cfg->target_remote_name != NULL) {
        snprintf(s_target_remote_name, sizeof(s_target_remote_name), "%s", cfg->target_remote_name);
    } else {
        s_target_remote_name[0] = '\0';
    }

    ESP_RETURN_ON_ERROR(ensure_nvs_ready(), TAG, "NVS init failed");

    esp_err_t ret = esp_bt_controller_mem_release(ESP_BT_MODE_BLE);
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "esp_bt_controller_mem_release: %s", esp_err_to_name(ret));
    }

    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ESP_RETURN_ON_ERROR(esp_bt_controller_init(&bt_cfg), TAG, "bt_controller_init failed");
    ESP_RETURN_ON_ERROR(esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT), TAG, "bt_controller_enable failed");
    ESP_RETURN_ON_ERROR(esp_bluedroid_init(), TAG, "bluedroid_init failed");
    ESP_RETURN_ON_ERROR(esp_bluedroid_enable(), TAG, "bluedroid_enable failed");
    ESP_RETURN_ON_ERROR(esp_bt_gap_register_callback(bt_gap_cb), TAG, "gap_register_callback failed");
    ESP_RETURN_ON_ERROR(esp_spp_register_callback(spp_cb), TAG, "spp_register_callback failed");

    esp_spp_cfg_t spp_cfg = {
        .mode = ESP_SPP_MODE_CB,
        .enable_l2cap_ertm = true,
    };
    ESP_RETURN_ON_ERROR(esp_spp_enhanced_init(&spp_cfg), TAG, "spp_enhanced_init failed");

    esp_bt_sp_param_t param_type = ESP_BT_SP_IOCAP_MODE;
    esp_bt_io_cap_t iocap = ESP_BT_IO_CAP_NONE;
    ESP_RETURN_ON_ERROR(esp_bt_gap_set_security_param(param_type, &iocap, sizeof(uint8_t)),
                        TAG, "set_security_param failed");

    return ESP_OK;
}

esp_err_t spp_core_set_discoverable(bool connectable, bool general_discoverable)
{
    return esp_bt_gap_set_scan_mode(
        connectable ? ESP_BT_CONNECTABLE : ESP_BT_NON_CONNECTABLE,
        general_discoverable ? ESP_BT_GENERAL_DISCOVERABLE : ESP_BT_NON_DISCOVERABLE);
}

esp_err_t spp_core_start_discovery(uint32_t duration_1280ms)
{
    if (duration_1280ms == 0) {
        duration_1280ms = 8; // ok. 10.24 s
    }
    return esp_bt_gap_start_discovery(ESP_BT_INQ_MODE_GENERAL_INQUIRY, (uint8_t)duration_1280ms, 0);
}

esp_err_t spp_core_connect_bda(const uint8_t *bda)
{
    if (bda == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    memcpy(s_sdp_target_bda, bda, ESP_BD_ADDR_LEN);
    s_sdp_target_valid = true;
    return esp_spp_start_discovery((uint8_t *)bda);
}

esp_err_t spp_core_disconnect(uint32_t handle)
{
    if (handle == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    return esp_spp_disconnect(handle);
}

esp_err_t spp_core_write(uint32_t handle, const uint8_t *data, size_t len)
{
    if (handle == 0 || data == NULL || len == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if (find_link_by_handle(handle) == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    return esp_spp_write(handle, (int)len, (uint8_t *)data);
}

void spp_core_set_auto_accept_ssp(bool enable)
{
    s_auto_accept_ssp = enable;
}
