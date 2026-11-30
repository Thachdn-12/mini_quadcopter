#pragma once

#include <cstdint>

#include "esp_err.h"

namespace quad {

enum class FailsafeState { Disarmed, Ready, Armed, Fault };
enum class FailsafeReason {
    None, ImuUnavailable, AttitudeUnavailable, MotorFault, MotorTimeout,
    InputTimeout, OutputTimeout, InvalidCommand, EmergencyStop
};

struct FailsafeStatus {
    FailsafeState state = FailsafeState::Disarmed;
    FailsafeReason reason = FailsafeReason::None;
    bool imu_ready = false;
    bool attitude_ready = false;
    bool motor_ready = false;
    bool input_fresh = false;
    esp_err_t motor_error = ESP_ERR_INVALID_STATE;
    int64_t armed_since_us = 0;
};

// Task-context APIs, not ISR APIs. Boot never arms automatically.
// Arm requires healthy workers and a fresh disarmed zero-demand submission.
esp_err_t request_arm();
// Explicitly acknowledge a fault. Submit a new zero demand before rearming.
esp_err_t request_disarm();
esp_err_t request_emergency_stop();
esp_err_t get_failsafe_status(FailsafeStatus& status);
const char* failsafe_state_name(FailsafeState state);
const char* failsafe_reason_name(FailsafeReason reason);

// Internal firmware integration; drivers do not access the supervisor.
struct ImuFrame;
struct AttitudeFrame;
struct MotorCommand;
void failsafe_update_imu(const ImuFrame& frame);
void failsafe_update_attitude(const AttitudeFrame& frame);
void failsafe_update_motor(esp_err_t error);
void failsafe_invalid_command();
esp_err_t failsafe_accept_command(bool armed, bool zero_demand, int64_t timestamp_us);
// Network input is independent of PID output; it never implicitly disarms or
// renews an old source timestamp. Motor commands retain this absolute lease.
esp_err_t failsafe_accept_pilot_command(bool zero_demand, int64_t received_us, int64_t expires_us);
bool failsafe_motor_command_allowed(const MotorCommand& command);

}  // namespace quad
