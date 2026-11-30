#pragma once

#include <cstddef>
#include <cstdint>
#include "esp_err.h"

#ifdef quad
#undef quad
#endif

namespace quad {
constexpr size_t kNetworkPacketSize = 20;

// Backend callbacks: bounded work, no flight calculations in SDK callbacks.
uint32_t network_open_connection();  // Zero means another client owns the link.
void network_close_connection(uint32_t session);
bool network_receive(uint32_t session, const uint8_t* packet, size_t size);
void network_get_telemetry(uint8_t (&packet)[kNetworkPacketSize]);
esp_err_t start_network_transport();  // Exactly one backend is selected by Kconfig.
}  // namespace quad
