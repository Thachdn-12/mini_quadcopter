#include "task_context.h"
#include "task_messages.h"
#include "task_failsafe.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/task.h"

constexpr char kTag[] = "TASK TELEMETRY";

namespace quad {
namespace {
const char* state_name(ImuState state) {
    switch (state) {
        case ImuState::Initializing: return "initializing";
        case ImuState::Calibrating: return "calibrating";
        case ImuState::Streaming: return "streaming";
        case ImuState::Fault: return "fault";
    }
    return "unknown";
}
}  // namespace

void task_telemetry_init(void* argument) {
    
    ESP_LOGI(kTag, "INITIALIZE TASK TELEMETRY\n");
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    const auto& context = *static_cast<TaskContext*>(argument);
    TickType_t wake_time = xTaskGetTickCount();
    int64_t last_log_us = esp_timer_get_time();
    uint32_t last_samples = 0;
    uint32_t last_errors = 0;
    bool bias_logged = false;
    ESP_LOGI(kTag, "IMU bench: SDA=6 SCL=7, 200 Hz; keep level/still, +Z up for calibration");
    while (true) {
        vTaskDelayUntil(&wake_time, pdMS_TO_TICKS(1000));
        FailsafeStatus safety;
        if (get_failsafe_status(safety) == ESP_OK) {
            ESP_LOGI(kTag, "safety=%s reason=%s imu=%d attitude=%d motor=%d input=%d",
                     failsafe_state_name(safety.state), failsafe_reason_name(safety.reason),
                     safety.imu_ready, safety.attitude_ready, safety.motor_ready, safety.input_fresh);
        }
        AttitudeFrame frame{};
        const int64_t now = esp_timer_get_time();
        if (xQueuePeek(context.attitude_frames, &frame, 0) != pdTRUE) {
            ESP_LOGW(kTag, "Waiting for IMU task status");
            last_log_us = now;
            continue;
        }
        const auto& imu = frame.imu;
        const double rate = (imu.sample_count - last_samples) * 1000000.0 /
                            static_cast<double>(now - last_log_us);
        const uint32_t errors = imu.read_error_count - last_errors;
        last_samples = imu.sample_count;
        last_errors = imu.read_error_count;
        last_log_us = now;
        if (!bias_logged && imu.state == ImuState::Streaming) {
            const auto& b = imu.bias;
            ESP_LOGI(kTag, "Bias accel[g]=%.4f,%.4f,%.4f gyro[dps]=%.3f,%.3f,%.3f",
                     b.accel_g.x, b.accel_g.y, b.accel_g.z,
                     b.gyro_dps.x, b.gyro_dps.y, b.gyro_dps.z);
            bias_logged = true;
        }
        if (!frame.valid || !sample_is_fresh(imu.sample, now)) {
            ESP_LOGW(kTag, "state=%s error=%s rate=%.1f Hz errors=%lu skipped=%lu attitude unavailable",
                     state_name(imu.state), esp_err_to_name(imu.error), rate,
                     static_cast<unsigned long>(errors), static_cast<unsigned long>(frame.skipped_samples));
            continue;
        }
        const auto& s = imu.sample;
        ESP_LOGI(kTag, "rate=%.1f Hz errors=%lu skipped=%lu accel[g]=%.3f,%.3f,%.3f "
                 "gyro[dps]=%.2f,%.2f,%.2f temp=%.2f C roll=%.2f pitch=%.2f",
                 rate, static_cast<unsigned long>(errors), static_cast<unsigned long>(frame.skipped_samples),
                 s.accel_g.x, s.accel_g.y, s.accel_g.z, s.gyro_dps.x, s.gyro_dps.y,
                 s.gyro_dps.z, s.temperature_c, frame.roll_deg, frame.pitch_deg);
    }
}

}  // namespace quad
