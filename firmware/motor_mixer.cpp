#include "motor_mixer.h"

#include <algorithm>
#include <cmath>

namespace quad {

bool mixer_input_is_valid(const MixerInput& input) {
    return std::isfinite(input.throttle) && input.throttle >= 0 && input.throttle <= 1 &&
           std::isfinite(input.roll) && std::fabs(input.roll) <= 1 &&
           std::isfinite(input.pitch) && std::fabs(input.pitch) <= 1 &&
           std::isfinite(input.yaw) && std::fabs(input.yaw) <= 1;
}

esp_err_t mix_motors(const MixerInput& input, MotorDuty& duty) {
    duty = {};
    if (!mixer_input_is_valid(input)) return ESP_ERR_INVALID_ARG;
    if (input.throttle == 0) return ESP_OK;

    const std::array<float, 4> mixed{
        input.throttle + input.roll + input.pitch + input.yaw,
        input.throttle - input.roll + input.pitch - input.yaw,
        input.throttle + input.roll - input.pitch - input.yaw,
        input.throttle - input.roll - input.pitch + input.yaw,
    };
    for (size_t index = 0; index < duty.size(); ++index) {
        duty[index] = static_cast<uint16_t>(
            std::lround(std::clamp(mixed[index], 0.0f, 1.0f) * kMotorMaxDuty));
    }
    return ESP_OK;
}

}  // namespace quad
