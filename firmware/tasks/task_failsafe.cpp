#include "task_failsafe.h"

#include <cmath>

#include "task_context.h"
#include "task_messages.h"
#include "task_motor.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/task.h"

namespace quad {
namespace {
constexpr int64_t kHealthMaxAgeUs = 100000;
constexpr char kTag[] = "TASK FAILSAFE";
portMUX_TYPE state_mux = portMUX_INITIALIZER_UNLOCKED;

struct Supervisor {
    bool active = false;
    FailsafeState state = FailsafeState::Disarmed;
    FailsafeReason reason = FailsafeReason::None;
    bool imu_streaming = false;
    int64_t imu_us = 0;
    bool attitude_valid = false;
    int64_t attitude_us = 0;
    esp_err_t motor_error = ESP_ERR_INVALID_STATE;
    int64_t motor_us = 0;
    bool zero_demand = false;
    int64_t input_us = 0;
    int64_t input_expires_us = 0;
    int64_t armed_us = 0;
    int64_t armed_input_us = 0;
    int64_t armed_input_expires_us = 0;
    int64_t output_us = 0;
    int64_t output_expires_us = 0;
} supervisor;

class StateLock {
public:
    StateLock() { portENTER_CRITICAL(&state_mux); }
    ~StateLock() { portEXIT_CRITICAL(&state_mux); }
    StateLock(const StateLock&) = delete;
    StateLock& operator=(const StateLock&) = delete;
};

bool fresh(int64_t timestamp, int64_t now, int64_t max_age = kHealthMaxAgeUs) {
    return timestamp > 0 && now >= timestamp && now - timestamp < max_age;
}

FailsafeReason health_reason(int64_t now) {
    if (!supervisor.imu_streaming || !fresh(supervisor.imu_us, now))
        return FailsafeReason::ImuUnavailable;
    if (!supervisor.attitude_valid || !fresh(supervisor.attitude_us, now))
        return FailsafeReason::AttitudeUnavailable;
    if (supervisor.motor_error != ESP_OK) return FailsafeReason::MotorFault;
    if (!fresh(supervisor.motor_us, now)) return FailsafeReason::MotorTimeout;
    return FailsafeReason::None;
}

void trip(FailsafeReason reason) {
    supervisor.state = FailsafeState::Fault;
    supervisor.reason = reason;
    supervisor.armed_us = 0;
}

void refresh(int64_t now) {
    if (!supervisor.active || supervisor.state == FailsafeState::Fault) return;
    const auto reason = health_reason(now);
    if (supervisor.state == FailsafeState::Armed) {
        if (reason != FailsafeReason::None) trip(reason);
        else if (!fresh(supervisor.armed_input_us, now, kMotorCommandMaxAgeUs) ||
                 now >= supervisor.armed_input_expires_us)
            trip(FailsafeReason::InputTimeout);
        else if (!fresh(supervisor.output_us, now, kMotorCommandMaxAgeUs) ||
                 now >= supervisor.output_expires_us)
            trip(FailsafeReason::OutputTimeout);
        return;
    }
    supervisor.reason = reason;

    const bool healthy = reason == FailsafeReason::None;
    const bool input_fresh =
        fresh(supervisor.input_us, now, kMotorCommandMaxAgeUs);
    const bool input_valid =
        input_fresh && now < supervisor.input_expires_us;
    
    supervisor.state = healthy && supervisor.zero_demand && input_valid ? FailsafeState::Ready : FailsafeState::Disarmed;
}    
}  // namespace

esp_err_t request_arm() {
    StateLock lock;
    const int64_t now = esp_timer_get_time();
    refresh(now);
    if (!supervisor.active || supervisor.state != FailsafeState::Ready)
        return ESP_ERR_INVALID_STATE;
    supervisor.state = FailsafeState::Armed;
    supervisor.reason = FailsafeReason::None;
    supervisor.armed_us = now;
    // Allow one command interval for the first post-arm input and output.
    supervisor.armed_input_us = now;
    supervisor.armed_input_expires_us = now + kMotorCommandMaxAgeUs;
    supervisor.output_us = now;
    supervisor.output_expires_us = now + kMotorCommandMaxAgeUs;
    return ESP_OK;
}

esp_err_t request_disarm() {
    StateLock lock;
    if (!supervisor.active) return ESP_ERR_INVALID_STATE;
    supervisor.state = FailsafeState::Disarmed;
    supervisor.reason = FailsafeReason::None;
    supervisor.armed_us = 0;
    supervisor.input_us = 0;
    supervisor.input_expires_us = 0;
    supervisor.zero_demand = false;
    refresh(esp_timer_get_time());
    return ESP_OK;
}

esp_err_t request_emergency_stop() {
    StateLock lock;
    if (!supervisor.active) return ESP_ERR_INVALID_STATE;
    trip(FailsafeReason::EmergencyStop);
    return ESP_OK;
}

esp_err_t get_failsafe_status(FailsafeStatus& status) {
    StateLock lock;
    const int64_t now = esp_timer_get_time();
    refresh(now);
    status = {supervisor.state, supervisor.reason,
              supervisor.imu_streaming && fresh(supervisor.imu_us, now),
              supervisor.attitude_valid && fresh(supervisor.attitude_us, now),
              supervisor.motor_error == ESP_OK && fresh(supervisor.motor_us, now),
              fresh(supervisor.input_us, now, kMotorCommandMaxAgeUs) && now < supervisor.input_expires_us,
              supervisor.motor_error, supervisor.armed_us};
    return supervisor.active ? ESP_OK : ESP_ERR_INVALID_STATE;
}

void failsafe_update_imu(const ImuFrame& frame) {
    StateLock lock;
    const int64_t now = esp_timer_get_time();
    refresh(now);
    supervisor.imu_streaming = frame.state == ImuState::Streaming && frame.error == ESP_OK;
    supervisor.imu_us = frame.sample.timestamp_us;
    refresh(now);
}

void failsafe_update_attitude(const AttitudeFrame& frame) {
    StateLock lock;
    const int64_t now = esp_timer_get_time();
    refresh(now);
    supervisor.attitude_valid = frame.valid && std::isfinite(frame.roll_deg) &&
                                std::isfinite(frame.pitch_deg);
    supervisor.attitude_us = frame.imu.sample.timestamp_us;
    refresh(now);
}

void failsafe_update_motor(esp_err_t error) {
    StateLock lock;
    const int64_t now = esp_timer_get_time();
    refresh(now);
    supervisor.motor_error = error;
    supervisor.motor_us = now;
    refresh(now);
}

void failsafe_invalid_command() {
    StateLock lock;
    supervisor.input_us = 0;
    supervisor.zero_demand = false;
    if (supervisor.state == FailsafeState::Armed) trip(FailsafeReason::InvalidCommand);
    refresh(esp_timer_get_time());
}

esp_err_t failsafe_accept_command(bool armed, bool zero_demand, int64_t timestamp_us) {
    StateLock lock;
    const int64_t now = esp_timer_get_time();
    refresh(now);
    if (!supervisor.active || !fresh(timestamp_us, now, kMotorCommandMaxAgeUs))
        return ESP_ERR_INVALID_STATE;
    if (armed && (supervisor.state != FailsafeState::Armed ||
                  timestamp_us <= supervisor.armed_us)) return ESP_ERR_INVALID_STATE;
    if (!armed && supervisor.state != FailsafeState::Fault) {
        supervisor.state = FailsafeState::Disarmed;
        supervisor.armed_us = 0;
    }
    supervisor.input_us = timestamp_us;
    supervisor.input_expires_us = timestamp_us + kMotorCommandMaxAgeUs;
    supervisor.zero_demand = zero_demand;
    if (armed) {
        supervisor.armed_input_us = timestamp_us;
        supervisor.armed_input_expires_us = supervisor.input_expires_us;
    }
    refresh(now);
    return ESP_OK;
}

esp_err_t failsafe_accept_pilot_command(bool zero_demand, int64_t received_us, int64_t expires_us) {
    StateLock lock;
    const int64_t now = esp_timer_get_time();
    refresh(now);
    if (!supervisor.active || !fresh(received_us, now, kMotorCommandMaxAgeUs) ||
        expires_us <= now || expires_us - received_us > kMotorCommandMaxAgeUs)
        return ESP_ERR_INVALID_STATE;
    if (supervisor.state == FailsafeState::Armed && received_us <= supervisor.armed_us)
        return ESP_ERR_INVALID_STATE;
    supervisor.input_us = received_us;
    supervisor.input_expires_us = expires_us;
    supervisor.zero_demand = zero_demand;
    if (supervisor.state == FailsafeState::Armed) {
        supervisor.armed_input_us = received_us;
        supervisor.armed_input_expires_us = expires_us;
    }
    refresh(now);
    return ESP_OK;
}

bool failsafe_motor_command_allowed(const MotorCommand& command) {
    StateLock lock;
    // Obtain time under the lock so a preempted caller cannot use an older clock.
    const int64_t now = esp_timer_get_time();
    refresh(now);
    if (supervisor.state != FailsafeState::Armed ||
        command.timestamp_us <= supervisor.armed_us ||
        !motor_command_is_active(command, now))
        return false;
    supervisor.output_us = command.timestamp_us;
    supervisor.output_expires_us = command.expires_us != 0
        ? command.expires_us : command.timestamp_us + kMotorCommandMaxAgeUs;
    return true;
}

const char* failsafe_state_name(FailsafeState state) {
    switch (state) {
        case FailsafeState::Disarmed: return "DISARMED";
        case FailsafeState::Ready: return "READY";
        case FailsafeState::Armed: return "ARMED";
        case FailsafeState::Fault: return "FAULT";
    }
    return "unknown";
}

const char* failsafe_reason_name(FailsafeReason reason) {
    switch (reason) {
        case FailsafeReason::None: return "none";
        case FailsafeReason::ImuUnavailable: return "imu_unavailable";
        case FailsafeReason::AttitudeUnavailable: return "attitude_unavailable";
        case FailsafeReason::MotorFault: return "motor_fault";
        case FailsafeReason::MotorTimeout: return "motor_timeout";
        case FailsafeReason::InputTimeout: return "input_timeout";
        case FailsafeReason::OutputTimeout: return "output_timeout";
        case FailsafeReason::InvalidCommand: return "invalid_command";
        case FailsafeReason::EmergencyStop: return "emergency_stop";
    }
    return "unknown";
}

void task_failsafe_init(void*) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    {
        StateLock lock;
        supervisor.active = true;
    }
    TickType_t wake_time = xTaskGetTickCount();
    FailsafeState previous_state = FailsafeState::Fault;
    FailsafeReason previous_reason = FailsafeReason::None;
    while (true) {
        FailsafeStatus status;
        get_failsafe_status(status);
        if (status.state != previous_state || status.reason != previous_reason) {
            const int64_t now = esp_timer_get_time();
                
            bool zero_demand;
            bool input_fresh;
            bool input_valid;
            int64_t age_ms;
                
            {
                StateLock lock;
            
                zero_demand = supervisor.zero_demand;
            
                input_fresh =
                    fresh(supervisor.input_us, now, kMotorCommandMaxAgeUs);
            
                input_valid =
                    input_fresh && now < supervisor.input_expires_us;
            
                age_ms = supervisor.input_us > 0
                             ? (now - supervisor.input_us) / 1000
                             : -1;
            }
        
            ESP_LOGI(kTag,
                     "state=%s reason=%s zero=%d fresh=%d valid=%d age_ms=%lld",
                     failsafe_state_name(status.state),
                     failsafe_reason_name(status.reason),
                     (int)zero_demand,
                     (int)input_fresh,
                     (int)input_valid,
                     (long long)age_ms);
            
            previous_state = status.state;
            previous_reason = status.reason;
        }
        vTaskDelayUntil(&wake_time, pdMS_TO_TICKS(10));
    }
}

}  // namespace quad
