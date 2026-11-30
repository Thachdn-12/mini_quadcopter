#include "network_transport.h"

#include <atomic>
#include <cstring>
#include <cstdio>
#include <new>
#include "sdkconfig.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"

#ifdef quad
#undef quad
#endif

extern const uint8_t index_start[] asm("_binary_index_html_start");
extern const uint8_t index_end[] asm("_binary_index_html_end");
extern const uint8_t script_start[] asm("_binary_app_js_start");
extern const uint8_t script_end[] asm("_binary_app_js_end");
extern const uint8_t style_start[] asm("_binary_style_css_start");
extern const uint8_t style_end[] asm("_binary_style_css_end");

namespace quad {
namespace {
constexpr char kTag[] = "NETWORK WIFI";
httpd_handle_t server = nullptr;
std::atomic<int> websocket_fd{-1};
struct Client { uint32_t session; int fd; };

void release_client(void* pointer) {
    auto* client = static_cast<Client*>(pointer);
    network_close_connection(client->session);
    int expected = client->fd;
    websocket_fd.compare_exchange_strong(expected, -1);
    ESP_LOGI("NETWORK WIFI", "Web controller disconnected");
    delete client;
}

esp_err_t asset(httpd_req_t* request) {
    httpd_resp_set_hdr(request, "Cache-Control", "no-store");
    httpd_resp_set_hdr(request, "X-Content-Type-Options", "nosniff");
    const size_t path_size = std::strcspn(request->uri, "?");
    const uint8_t* begin = index_start;
    const uint8_t* end = index_end;
    const char* type = "text/html; charset=utf-8";
    if (path_size == 7 && std::strncmp(request->uri, "/app.js", path_size) == 0) {
        begin = script_start;
        end = script_end;
        type = "text/javascript; charset=utf-8";
    } else if (path_size == 10 && std::strncmp(request->uri, "/style.css", path_size) == 0) {
        begin = style_start;
        end = style_end;
        type = "text/css; charset=utf-8";
    }
    httpd_resp_set_type(request, type);
    const esp_err_t error = httpd_resp_send(request, reinterpret_cast<const char*>(begin), end - begin);
    ESP_LOGI(kTag, "GET %s: %u bytes, %s", request->uri,
             static_cast<unsigned>(end - begin), esp_err_to_name(error));
    return error;
}

esp_err_t health(httpd_req_t* request) {
    httpd_resp_set_type(request, "application/json");
    httpd_resp_set_hdr(request, "Cache-Control", "no-store");
    ESP_LOGI(kTag, "GET /health: HTTP server reachable");
    return httpd_resp_sendstr(request, "{\"status\":\"ok\",\"transport\":\"wifi\"}");
}

esp_err_t header_error(httpd_req_t* request, httpd_err_code_t error) {
    ESP_LOGW(kTag, "HTTP rejected: request headers exceed 4096 bytes");
    (void)httpd_resp_send_err(request, error, "Request headers too large");
    return ESP_FAIL;
}

esp_err_t websocket_handshake(httpd_req_t* request) {
    // In this SDK, the normal WebSocket handler only receives data frames.
    // Validate and allocate here, before the SDK sends 101 Switching Protocols.
    char origin[96]{}, host[64]{}, expected[96]{};
    if (httpd_req_get_hdr_value_str(request, "Origin", origin, sizeof(origin)) != ESP_OK ||
        httpd_req_get_hdr_value_str(request, "Host", host, sizeof(host)) != ESP_OK) {
        ESP_LOGW(kTag, "WebSocket rejected: missing or oversized Origin/Host");
        (void)httpd_resp_send_err(request, HTTPD_403_FORBIDDEN, "Origin required");
        return ESP_FAIL;
    }
    snprintf(expected, sizeof(expected), "http://%s", host);
    if (std::strcmp(origin, expected) != 0) {
        ESP_LOGW(kTag, "WebSocket rejected: Origin does not match device page");
        (void)httpd_resp_send_err(request, HTTPD_403_FORBIDDEN, "Use the device's web page");
        return ESP_FAIL;
    }
    const uint32_t session = network_open_connection();
    if (!session) {
        ESP_LOGW(kTag, "WebSocket rejected: another controller owns the session");
        httpd_resp_set_status(request, "503 Service Unavailable");
        (void)httpd_resp_sendstr(request, "Controller busy");
        return ESP_FAIL;
    }
    auto* client = new (std::nothrow) Client{session, httpd_req_to_sockfd(request)};
    if (!client) {
        network_close_connection(session);
        (void)httpd_resp_send_500(request);
        return ESP_FAIL;
    }
    // SDK cleanup transfers this context to the socket even on handshake error,
    // then invokes free_ctx on close so the single-controller lease is released.
    request->sess_ctx = client;
    request->free_ctx = release_client;
    websocket_fd.store(client->fd);
    ESP_LOGI(kTag, "Web controller accepted (fd=%d)", client->fd);
    return ESP_OK;
}

esp_err_t websocket(httpd_req_t* request) {
    // A plain browser GET is not an upgraded control connection.
    if (request->method == HTTP_GET) {
        (void)httpd_resp_send_err(request, HTTPD_400_BAD_REQUEST, "WebSocket upgrade required");
        return ESP_FAIL;
    }
    auto* client = static_cast<Client*>(request->sess_ctx);
    if (!client) {
        ESP_LOGE(kTag, "WebSocket closed: missing session context");
        return ESP_FAIL;
    }
    httpd_ws_frame_t frame{};
    esp_err_t error = httpd_ws_recv_frame(request, &frame, 0);
    if (error != ESP_OK) {
        ESP_LOGW(kTag, "WebSocket frame read failed: %s", esp_err_to_name(error));
        return error;
    }
    if (frame.type != HTTPD_WS_TYPE_BINARY || !frame.final ||
        (frame.len != kNetworkPacketSize && frame.len != 1)) {
        ESP_LOGW(kTag, "WebSocket rejected frame: type=%d final=%d length=%u",
                 static_cast<int>(frame.type), frame.final, static_cast<unsigned>(frame.len));
        return ESP_FAIL;
    }
    uint8_t bytes[kNetworkPacketSize]{};
    frame.payload = bytes;
    error = httpd_ws_recv_frame(request, &frame, sizeof(bytes));
    if (error != ESP_OK) {
        ESP_LOGW(kTag, "WebSocket payload read failed: %s", esp_err_to_name(error));
        return error;
    }
    if (frame.len == 1) {
        if (bytes[0] != 0x80) return ESP_FAIL;
    } else if (!network_receive(client->session, bytes, frame.len)) {
        ESP_LOGW(kTag, "WebSocket closed: command session ended or receive queue full");
        return ESP_FAIL;  // Backpressure closes the link instead of buffering old commands.
    }
    uint8_t telemetry[kNetworkPacketSize];
    network_get_telemetry(telemetry);
    httpd_ws_frame_t response{};
    response.type = HTTPD_WS_TYPE_BINARY;
    response.final = true;
    response.payload = telemetry;
    response.len = sizeof(telemetry);
    return httpd_ws_send_frame(request, &response);
}

void wifi_event(void*, esp_event_base_t base, int32_t id, void* data) {
    if (base == IP_EVENT && id == IP_EVENT_AP_STAIPASSIGNED) {
        const auto& lease = *static_cast<ip_event_ap_staipassigned_t*>(data);
        ESP_LOGI(kTag, "DHCP assigned client IP=" IPSTR, IP2STR(&lease.ip));
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_AP_STACONNECTED) {
        ESP_LOGI(kTag, "Station associated; waiting for DHCP address");
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_AP_STADISCONNECTED) {
        const auto& station = *static_cast<wifi_event_ap_stadisconnected_t*>(data);
        ESP_LOGW(kTag, "Station disconnected: reason=%u", static_cast<unsigned>(station.reason));
        if (server) {
            const int fd = websocket_fd.load();
            if (fd >= 0) (void)httpd_sess_trigger_close(server, fd);
        }
    }
}
}  // namespace

esp_err_t start_network_transport() {
    esp_err_t error = esp_netif_init();
    if (error != ESP_OK) return error;
    error = esp_event_loop_create_default();
    if (error != ESP_OK && error != ESP_ERR_INVALID_STATE) return error;
    esp_netif_t* netif = esp_netif_create_default_wifi_ap();
    if (!netif) return ESP_ERR_NO_MEM;
    bool initialized = false, started = false;
    esp_event_handler_instance_t event = nullptr;
    esp_event_handler_instance_t ip_event = nullptr;
    const auto setup = [&]() -> esp_err_t {
        wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
        esp_err_t err = esp_wifi_init(&init);
        if (err != ESP_OK) return err;
        initialized = true;
        err = esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                                  wifi_event, nullptr, &event);
        if (err != ESP_OK) return err;
        err = esp_event_handler_instance_register(IP_EVENT, IP_EVENT_AP_STAIPASSIGNED,
                                                  wifi_event, nullptr, &ip_event);
        if (err != ESP_OK) return err;
        wifi_config_t config{};
        static_assert(sizeof(CONFIG_QUAD_WIFI_SSID) > 1 &&
                      sizeof(CONFIG_QUAD_WIFI_SSID) - 1 <= sizeof(config.ap.ssid));
        static_assert(sizeof(CONFIG_QUAD_WIFI_PASSWORD) >= 9 &&
                      sizeof(CONFIG_QUAD_WIFI_PASSWORD) <= sizeof(config.ap.password));
        std::memcpy(config.ap.ssid, CONFIG_QUAD_WIFI_SSID, sizeof(CONFIG_QUAD_WIFI_SSID) - 1);
        config.ap.ssid_len = sizeof(CONFIG_QUAD_WIFI_SSID) - 1;
        std::memcpy(config.ap.password, CONFIG_QUAD_WIFI_PASSWORD, sizeof(CONFIG_QUAD_WIFI_PASSWORD));
        config.ap.channel = 6;
        config.ap.max_connection = 1;
        config.ap.authmode = WIFI_AUTH_WPA2_PSK;
        err = esp_wifi_set_storage(WIFI_STORAGE_RAM);
        if (err != ESP_OK) return err;
        err = esp_wifi_set_mode(WIFI_MODE_AP);
        if (err != ESP_OK) return err;
        err = esp_wifi_set_config(WIFI_IF_AP, &config);
        if (err != ESP_OK) return err;
        err = esp_wifi_start();
        if (err != ESP_OK) return err;
        started = true;
        httpd_config_t http = HTTPD_DEFAULT_CONFIG();
        http.stack_size = 6144;
        // Mobile browser headers can exceed the SDK's 1 KiB default.
        http.max_req_hdr_len = 4096;
        http.max_open_sockets = 4;
        http.recv_wait_timeout = 5;
        http.send_wait_timeout = 5;
        http.lru_purge_enable = true;
        err = httpd_start(&server, &http);
        if (err != ESP_OK) return err;
        err = httpd_register_err_handler(server, HTTPD_431_REQ_HDR_FIELDS_TOO_LARGE, header_error);
        if (err != ESP_OK) return err;
        const char* paths[] = {"/", "/index.html", "/app.js", "/style.css"};
        for (const char* path : paths) {
            httpd_uri_t uri{};
            uri.uri = path;
            uri.method = HTTP_GET;
            uri.handler = asset;
            err = httpd_register_uri_handler(server, &uri);
            if (err != ESP_OK) return err;
        }
        httpd_uri_t health_uri{};
        health_uri.uri = "/health";
        health_uri.method = HTTP_GET;
        health_uri.handler = health;
        err = httpd_register_uri_handler(server, &health_uri);
        if (err != ESP_OK) return err;
        httpd_uri_t ws{};
        ws.uri = "/control";
        ws.method = HTTP_GET;
        ws.handler = websocket;
        ws.is_websocket = true;
        ws.ws_pre_handshake_cb = websocket_handshake;
        return httpd_register_uri_handler(server, &ws);
    };
    error = setup();
    if (error != ESP_OK) {
        ESP_LOGE(kTag, "Wi-Fi/HTTP startup failed: %s", esp_err_to_name(error));
        if (event) (void)esp_event_handler_instance_unregister(WIFI_EVENT, ESP_EVENT_ANY_ID, event);
        if (ip_event) (void)esp_event_handler_instance_unregister(IP_EVENT, IP_EVENT_AP_STAIPASSIGNED, ip_event);
        if (server) { httpd_stop(server); server = nullptr; }
        if (started) (void)esp_wifi_stop();
        if (initialized) (void)esp_wifi_deinit();
        esp_netif_destroy_default_wifi(netif);
        return error;
    }
    esp_netif_ip_info_t ip{};
    error = esp_netif_get_ip_info(netif, &ip);
    if (error == ESP_OK) {
        ESP_LOGI(kTag, "AP=%s; open http://" IPSTR "/ (HTTP port 80)",
                 CONFIG_QUAD_WIFI_SSID, IP2STR(&ip.ip));
    } else {
        ESP_LOGW(kTag, "Cannot read AP IP: %s", esp_err_to_name(error));
    }
    ESP_LOGI(kTag, "HTTP ready: embedded HTML/JS/CSS; one Wi-Fi station allowed; diagnostic /health");
    return ESP_OK;
}
}  // namespace quad
