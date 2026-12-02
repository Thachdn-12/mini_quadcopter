#pragma once

#include <cstdint>

#include "esp_err.h"
#include "motor_mixer.h"

namespace quad {

struct MixerCommand {
    MixerInput input{};
    bool armed = false;
    // Stamped at submission and preserved through the motor command queue.
    int64_t timestamp_us = 0;
    // Optional absolute source lease, never extended by PID or the mixer.
    int64_t expires_us = 0;
};

// Call after start_tasks succeeds. Copies the latest demand without blocking.
// Submit disarmed zero throttle, call request_arm(), then submit with armed=true.
// Refresh within the motor command's kMotorCommandMaxAgeUs lifetime, including at zero throttle.
// Invalid input queues a disarmed stop and returns ESP_ERR_INVALID_ARG.
// Use this pipeline or the direct motor API, never concurrent producers of both.
esp_err_t submit_mixer_command(const MixerInput& input, bool armed = false);

}  // namespace quad
