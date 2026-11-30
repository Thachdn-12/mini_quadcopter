#include "task_pid.h"

#include <algorithm>
#include <cmath>

#include "sdkconfig.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "task_context.h"
#include "task_failsafe.h"
#include "task_messages.h"
#include "task_mixer.h"
#include "task_network.h"

namespace {
bool gains_valid(float kp, float ki, float kd) {
    return std::isfinite(kp) && std::isfinite(ki) && std::isfinite(kd) &&
           kp >= 0 && ki >= 0 && kd >= 0;
}

bool config_valid(const PID_Config_t& c) {
    return gains_valid(c.kp, c.ki, c.kd) &&
           std::isfinite(c.output_min) && std::isfinite(c.output_max) &&
           c.output_min <= 0 && c.output_max >= 0 && c.output_min < c.output_max &&
           std::isfinite(c.integral_min) && std::isfinite(c.integral_max) &&
           c.integral_min <= 0 && c.integral_max >= 0 &&
           std::isfinite(c.d_filter_hz) && c.d_filter_hz >= 0;
}
}  // namespace

void PID_Init(PID_t* pid, const PID_Config_t* config) {
    if (!pid) return;
    // Copy first, so PID_Init(&pid, &pid.config) is also valid.
    const PID_Config_t copy = config ? *config : PID_Config_t{};
    *pid = {};
    pid->config = copy;
}

void PID_Reset(PID_t* pid) {
    if (!pid) return;
    const auto config = pid->config;
    const bool enabled = pid->enabled;
    *pid = {};
    pid->config = config;
    pid->enabled = enabled;
}

void PID_Enable(PID_t* pid, bool enable) {
    if (!pid) return;
    const bool next = enable && config_valid(pid->config);
    if (pid->enabled != next || !next) PID_Reset(pid);
    pid->enabled = next;
}

void PID_SetGains(PID_t* pid, float kp, float ki, float kd) {
    if (!pid) return;
    if (!gains_valid(kp, ki, kd)) {
        PID_Enable(pid, false);
        return;
    }
    pid->config.kp = kp;
    pid->config.ki = ki;
    pid->config.kd = kd;
    PID_Reset(pid);
}

float PID_Update(PID_t* pid, float setpoint, float measurement, float dt) {
    if (!pid) return 0;
    if (!pid->enabled || !config_valid(pid->config) || !std::isfinite(setpoint) ||
        !std::isfinite(measurement) || !std::isfinite(dt) || dt <= 0) {
        PID_Reset(pid);
        return 0;
    }
    const auto& c = pid->config;
    const float error = setpoint - measurement;
    const float derivative = pid->initialized ? -(measurement - pid->prev_measurement) / dt : 0;
    const float alpha = c.d_filter_hz > 0
        ? (6.28318530718f * c.d_filter_hz * dt) / (1 + 6.28318530718f * c.d_filter_hz * dt)
        : 1;
    const float filtered = pid->filtered_derivative + alpha * (derivative - pid->filtered_derivative);
    const float p = c.kp * error;
    const float d = c.kd * filtered;
    const float integral = pid->integral + c.ki * error * dt;
    const float candidate = std::clamp(integral,
                                     c.integral_min, c.integral_max);
    const float sum = p + candidate + d;
    if (!std::isfinite(error) || !std::isfinite(filtered) || !std::isfinite(integral) ||
        !std::isfinite(p) || !std::isfinite(d) || !std::isfinite(sum)) {
        PID_Enable(pid, false);
        return 0;
    }
    // Conditional integration: allow integration out of saturation, not into it.
    const float change = candidate - pid->integral;
    if (!((sum > c.output_max && change > 0) || (sum < c.output_min && change < 0)))
        pid->integral = candidate;
    pid->error = error;
    pid->p_term = p;
    pid->i_term = pid->integral;
    pid->d_term = d;
    pid->output = std::clamp(p + pid->integral + d, c.output_min, c.output_max);
    pid->prev_measurement = measurement;
    pid->filtered_derivative = filtered;
    pid->initialized = true;
    return pid->output;
}

namespace quad {
namespace {
constexpr char kTag[] = "TASK PID";
// Bench starting values only. Rate gains: normalized PWM per degree/s.
// Angle outputs: degrees/s. These values must be tuned for the actual airframe.
constexpr PID_Config_t kAngleConfig{4.0f, 0, 0, -180, 180, 0, 0, 0};
constexpr PID_Config_t kRollPitchRateConfig{0.002f, 0.001f, 0.00002f, -0.25f, 0.25f, -0.10f, 0.10f, 30};
constexpr PID_Config_t kYawRateConfig{0.002f, 0.001f, 0, -0.25f, 0.25f, -0.10f, 0.10f, 30};
portMUX_TYPE heartbeat_mux = portMUX_INITIALIZER_UNLOCKED;
int64_t heartbeat_us = 0;

struct Controller {
    PID_t roll_angle{}, pitch_angle{}, roll_rate{}, pitch_rate{}, yaw_rate{};
    Controller() {
        PID_Init(&roll_angle, &kAngleConfig);
        PID_Init(&pitch_angle, &kAngleConfig);
        PID_Init(&roll_rate, &kRollPitchRateConfig);
        PID_Init(&pitch_rate, &kRollPitchRateConfig);
        PID_Init(&yaw_rate, &kYawRateConfig);
    }
    void enable(bool enabled) {
        for (auto* pid : {&roll_angle, &pitch_angle, &roll_rate, &pitch_rate, &yaw_rate})
            PID_Enable(pid, enabled);
    }
};

void stop_output(const TaskContext& context) {
    const MixerCommand stop{};
    xQueueOverwrite(context.mixer_commands, &stop);
}
}  // namespace

bool pid_controller_available() {
    portENTER_CRITICAL(&heartbeat_mux);
    const int64_t heartbeat = heartbeat_us;
    const int64_t now = esp_timer_get_time();
    portEXIT_CRITICAL(&heartbeat_mux);
    return heartbeat > 0 && now >= heartbeat && now - heartbeat < kSampleMaxAgeUs;
}

void task_pid_init(void* argument) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
#ifndef CONFIG_QUAD_PID_ENABLED
    ESP_LOGI(kTag, "Network PID disabled; local bench command APIs available");
    vTaskDelete(nullptr);
    return;
#endif
    const auto& context = *static_cast<TaskContext*>(argument);
    Controller controller;
    int64_t previous_sample_us = 0;
    int64_t previous_arm_us = 0;
    ESP_LOGW(kTag, "Bench PID enabled; gains and sensor/motor signs require hardware validation");
    while (true) {
        AttitudeFrame frame{};
        const bool received = xQueueReceive(context.pid_frames, &frame, pdMS_TO_TICKS(10)) == pdTRUE;
        const int64_t now = esp_timer_get_time();
        portENTER_CRITICAL(&heartbeat_mux);
        heartbeat_us = now;
        portEXIT_CRITICAL(&heartbeat_mux);
        PilotCommand pilot{};
        FailsafeStatus safety{};
        const bool healthy = received && frame.valid && frame.imu.state == ImuState::Streaming &&
            frame.imu.error == ESP_OK && sample_is_fresh(frame.imu.sample, now) &&
            std::isfinite(frame.roll_deg) && std::isfinite(frame.pitch_deg) &&
            std::isfinite(frame.imu.sample.gyro_dps.x) &&
            std::isfinite(frame.imu.sample.gyro_dps.y) &&
            std::isfinite(frame.imu.sample.gyro_dps.z);
        const bool fresh_input = get_network_pilot_command(pilot) == ESP_OK;
        const bool armed = get_failsafe_status(safety) == ESP_OK && safety.state == FailsafeState::Armed;
        if (!armed || safety.armed_since_us != previous_arm_us) {
            controller.enable(false);
            previous_arm_us = armed ? safety.armed_since_us : 0;
        }
        const int64_t sample_us = frame.imu.sample.timestamp_us;
        const int64_t delta_us = sample_us - previous_sample_us;
        const bool timing_valid = healthy && (previous_sample_us == 0 ||
            (delta_us > 0 && delta_us <= 20000));
        const float dt = previous_sample_us == 0 ? 0.005f : delta_us * 1e-6f;
        previous_sample_us = healthy ? sample_us : 0;
        if (!healthy || !timing_valid || !fresh_input || !armed ||
            pilot.received_us <= safety.armed_since_us) {
            controller.enable(false);
            stop_output(context);
            continue;
        }

        MixerCommand output{};
        output.armed = true;
        // Keep the network source timestamp/absolute lease all the way to PWM.
        // Pre-arm packets fail task_motor's post-arm timestamp check.
        output.timestamp_us = pilot.received_us;
        output.expires_us = std::min(pilot.expires_us, sample_us + kSampleMaxAgeUs);
        output.input.throttle = pilot.throttle;
        controller.enable(pilot.throttle > 0);
        if (pilot.throttle > 0) {
            // Sensor mounting: X forward, Y left, Z up. Control: FRD body axes.
            const float roll = frame.roll_deg;
            const float pitch = -frame.pitch_deg;
            const float roll_target = roll + std::remainder(pilot.roll_deg - roll, 360.0f);
            const float pitch_target = pitch + std::remainder(pilot.pitch_deg - pitch, 360.0f);
            const float roll_rate = PID_Update(&controller.roll_angle, roll_target, roll, dt);
            const float pitch_rate = PID_Update(&controller.pitch_angle, pitch_target, pitch, dt);
            output.input.roll = PID_Update(&controller.roll_rate, roll_rate, frame.imu.sample.gyro_dps.x, dt);
            output.input.pitch = PID_Update(&controller.pitch_rate, pitch_rate, -frame.imu.sample.gyro_dps.y, dt);
            output.input.yaw = PID_Update(&controller.yaw_rate, pilot.yaw_rate_dps, -frame.imu.sample.gyro_dps.z, dt);
            if (!controller.roll_angle.enabled || !controller.pitch_angle.enabled ||
                !controller.roll_rate.enabled || !controller.pitch_rate.enabled || !controller.yaw_rate.enabled) {
                failsafe_invalid_command();
                controller.enable(false);
                stop_output(context);
                continue;
            }
        }
        if (!mixer_input_is_valid(output.input)) {
            failsafe_invalid_command();
            controller.enable(false);
            stop_output(context);
            continue;
        }
        xQueueOverwrite(context.mixer_commands, &output);
    }
}
}  // namespace quad
