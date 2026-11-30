#include "network_transport.h"

#include <cstring>
#include "sdkconfig.h"
#include "esp_log.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

#ifdef quad
#undef quad
#endif

extern "C" void ble_store_config_init(void);

namespace quad {
namespace {
constexpr char kTag[] = "NETWORK BLE";
constexpr char kName[] = "MiniQuadcopter";
const ble_uuid128_t service_uuid = BLE_UUID128_INIT(
    0x64,0x51,0x69,0x6e,0x69,0x4d,0x32,0x9c,0x16,0x4b,0x9a,0x7e,0x01,0x00,0x8a,0x6f);
const ble_uuid128_t command_uuid = BLE_UUID128_INIT(
    0x64,0x51,0x69,0x6e,0x69,0x4d,0x32,0x9c,0x16,0x4b,0x9a,0x7e,0x02,0x00,0x8a,0x6f);
const ble_uuid128_t telemetry_uuid = BLE_UUID128_INIT(
    0x64,0x51,0x69,0x6e,0x69,0x4d,0x32,0x9c,0x16,0x4b,0x9a,0x7e,0x03,0x00,0x8a,0x6f);
uint32_t session = 0;
uint16_t peer = BLE_HS_CONN_HANDLE_NONE;
uint8_t address_type = 0;
ble_gatt_chr_def characteristics[3]{};
ble_gatt_svc_def services[2]{};

int access(uint16_t handle, uint16_t, ble_gatt_access_ctxt* context, void*) {
    if (handle != peer || !session) return BLE_ATT_ERR_UNLIKELY;
    uint8_t bytes[kNetworkPacketSize];
    if (context->op == BLE_GATT_ACCESS_OP_READ_CHR) {
        network_get_telemetry(bytes);
        return os_mbuf_append(context->om, bytes, sizeof(bytes)) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
    }
    if (context->op != BLE_GATT_ACCESS_OP_WRITE_CHR ||
        OS_MBUF_PKTLEN(context->om) != sizeof(bytes)) return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    if (os_mbuf_copydata(context->om, 0, sizeof(bytes), bytes) != 0)
        return BLE_ATT_ERR_UNLIKELY;
    return network_receive(session, bytes, sizeof(bytes)) ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

int gap_event(ble_gap_event*, void*);

void advertise() {
    ble_hs_adv_fields fields{};
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.uuids128 = const_cast<ble_uuid128_t*>(&service_uuid);
    fields.num_uuids128 = 1;
    fields.uuids128_is_complete = 1;
    int result = ble_gap_adv_set_fields(&fields);
    ble_hs_adv_fields scan{};
    scan.name = reinterpret_cast<const uint8_t*>(kName);
    scan.name_len = std::strlen(kName);
    scan.name_is_complete = 1;
    if (!result) result = ble_gap_adv_rsp_set_fields(&scan);
    ble_gap_adv_params params{};
    params.conn_mode = BLE_GAP_CONN_MODE_UND;
    params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    if (!result) result = ble_gap_adv_start(address_type, nullptr, BLE_HS_FOREVER,
                                           &params, gap_event, nullptr);
    if (result) ESP_LOGE(kTag, "Advertising failed: %d", result);
}

int gap_event(ble_gap_event* event, void*) {
    switch (event->type) {
        case BLE_GAP_EVENT_CONNECT:
            if (event->connect.status) { advertise(); break; }
            {
                const uint32_t candidate = network_open_connection();
                if (!candidate) {
                    (void)ble_gap_terminate(event->connect.conn_handle, BLE_ERR_REM_USER_CONN_TERM);
                    break;
                }
                session = candidate;
            }
            peer = event->connect.conn_handle;
            ESP_LOGI(kTag, "Client connected; awaiting authenticated encryption");
            {
                ble_gap_upd_params params{};
                params.itvl_min = 12;  // 15..30 ms, zero peripheral latency.
                params.itvl_max = 24;
                params.supervision_timeout = 100;
                (void)ble_gap_update_params(peer, &params);
            }
            (void)ble_gap_security_initiate(peer);
            break;
        case BLE_GAP_EVENT_DISCONNECT:
            if (event->disconnect.conn.conn_handle == peer) {
                ESP_LOGI(kTag, "Client disconnected: reason=%d", event->disconnect.reason);
                network_close_connection(session);
                session = 0;
                peer = BLE_HS_CONN_HANDLE_NONE;
                advertise();
            }
            break;
        case BLE_GAP_EVENT_ENC_CHANGE:
            if (event->enc_change.status) {
                ESP_LOGW(kTag, "Pairing/encryption failed: %d", event->enc_change.status);
                (void)ble_gap_terminate(event->enc_change.conn_handle, BLE_ERR_REM_USER_CONN_TERM);
            }
            break;
        case BLE_GAP_EVENT_PASSKEY_ACTION:
            if (event->passkey.params.action == BLE_SM_IOACT_DISP) {
                ble_sm_io key{};
                key.action = BLE_SM_IOACT_DISP;
                key.passkey = CONFIG_QUAD_BLE_PASSKEY;
                (void)ble_sm_inject_io(event->passkey.conn_handle, &key);
            }
            break;
        case BLE_GAP_EVENT_ADV_COMPLETE: advertise(); break;
        default: break;
    }
    return 0;
}

void sync() {
    int error = ble_hs_util_ensure_addr(0);
    if (!error) error = ble_hs_id_infer_auto(0, &address_type);
    if (error) ESP_LOGE(kTag, "Address setup failed: %d", error);
    else advertise();
}

void reset(int reason) {
    network_close_connection(session);
    session = 0;
    peer = BLE_HS_CONN_HANDLE_NONE;
    ESP_LOGE(kTag, "Host reset: %d", reason);
}

void host_task(void*) {
    nimble_port_run();
    nimble_port_freertos_deinit();
}
}  // namespace

esp_err_t start_network_transport() {
    const esp_err_t error = nimble_port_init();
    if (error != ESP_OK) return error;
    ble_svc_gap_init();
    ble_svc_gatt_init();
    characteristics[0].uuid = &command_uuid.u;
    characteristics[0].access_cb = access;
    characteristics[0].flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_ENC |
                                BLE_GATT_CHR_F_WRITE_AUTHEN;
    characteristics[1].uuid = &telemetry_uuid.u;
    characteristics[1].access_cb = access;
    characteristics[1].flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC |
                                BLE_GATT_CHR_F_READ_AUTHEN;
    services[0].type = BLE_GATT_SVC_TYPE_PRIMARY;
    services[0].uuid = &service_uuid.u;
    services[0].characteristics = characteristics;
    int result = ble_svc_gap_device_name_set(kName);
    if (!result) result = ble_gatts_count_cfg(services);
    if (!result) result = ble_gatts_add_svcs(services);
    if (result) {
        (void)nimble_port_deinit();
        return ESP_FAIL;
    }
    ble_hs_cfg.sync_cb = sync;
    ble_hs_cfg.reset_cb = reset;
    ble_hs_cfg.sm_io_cap = BLE_HS_IO_DISPLAY_ONLY;
    ble_hs_cfg.sm_bonding = 1;
    ble_hs_cfg.sm_mitm = 1;
    ble_hs_cfg.sm_sc = 1;
    ble_hs_cfg.sm_our_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;
    ble_store_config_init();
    nimble_port_freertos_init(host_task);
    ESP_LOGI(kTag, "%s: encrypted GATT; pairing passkey is configured in menuconfig", kName);
    return ESP_OK;
}
}  // namespace quad
