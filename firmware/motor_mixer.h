#pragma once

#include "esp_err.h"
#include "motor_types.h"

namespace quad {

// Normalized PWM demand, not angles, angular rates or physical torque/thrust.
struct MixerInput {
    float throttle = 0;  // 0..1
    float roll = 0;      // -1..1; positive increases the left motors
    float pitch = 0;     // -1..1; positive increases the front motors
    float yaw = 0;       // -1..1; positive increases M1/M4, decreases M2/M3
};

bool mixer_input_is_valid(const MixerInput& input);

// X layout: M1 front-left, M2 front-right, M3 rear-left, M4 rear-right.
// Clamp each output to 0..1023. Zero throttle or invalid input produces zero duty.
// Verify axis signs and CW/CCW motor mapping on the actual frame before use.
esp_err_t mix_motors(const MixerInput& input, MotorDuty& duty);

}  // namespace quad
