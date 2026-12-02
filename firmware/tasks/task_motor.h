#pragma once

#include "esp_err.h"
#include "motor_types.h"

namespace quad {

// Pilot command lease. Wi-Fi round trips on phones regularly take 50-150 ms, so
// 100 ms expired commands before the next one arrived. Motors still stop within
// this lease after the link drops.
constexpr int64_t kMotorCommandMaxAgeUs = 250000;

struct MotorCommand {
    MotorDuty duty{};
    bool armed = false;
    // Filled at submission by firmware, not by a caller or remote controller.
    int64_t timestamp_us = 0;
    // Zero uses timestamp + kMotorCommandMaxAgeUs; PID supplies the earlier network deadline.
    int64_t expires_us = 0;
};

// Call after start_tasks succeeds. Does not block. Duty is in M1..M4 order.
// Call request_arm() first, then pass armed=true and refresh within kMotorCommandMaxAgeUs.
// A disarmed zero-duty submission is required before request_arm().
// Direct bench interface: do not use concurrently with submit_mixer_command().
esp_err_t submit_motor_command(const MotorDuty& duty, bool armed = false);

inline bool motor_command_is_active(const MotorCommand& command, int64_t now_us) {
    if (!command.armed || command.timestamp_us <= 0 || now_us < command.timestamp_us ||
        now_us - command.timestamp_us >= kMotorCommandMaxAgeUs) return false;
    if (command.expires_us != 0 &&
        (command.expires_us <= command.timestamp_us ||
         command.expires_us - command.timestamp_us > kMotorCommandMaxAgeUs ||
         now_us >= command.expires_us)) return false;
    for (const auto value : command.duty) {
        if (value > kMotorMaxDuty) return false;
    }
    return true;
}

}  // namespace quad
