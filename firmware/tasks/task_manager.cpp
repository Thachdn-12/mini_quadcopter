#include "task_manager.h"

#include "task_motor.h"
#include "task_mixer.h"
#include "task_failsafe.h"
#include "task_network.h"
#include "task_context.h"
#include "task_messages.h"

#include "esp_timer.h"
#include "freertos/task.h"
#include "esp_log.h"

namespace quad {
namespace {
TaskContext context;
bool started = false;
constexpr char kTag[] = "TASK MANAGER";
struct Worker {
    TaskFunction_t entry;
    const char* name;
    UBaseType_t priority;
};

constexpr Worker kWorkers[] = {
    {task_failsafe_init, "task_failsafe", 6},
    {task_mpu6050_init, "task_mpu6050", 5},
    {task_motor_init, "task_motor", 5},
    {task_mixer_init, "task_mixer", 5},
    {task_attitude_init, "task_attitude", 4},
    {task_pid_init, "task_pid", 4},
    {task_network_init, "task_network", 3},
    {task_telemetry_init, "task_telemetry", 1},
};
constexpr uint32_t kStackBytes = 4096;
constexpr size_t kWorkerCount = sizeof(kWorkers) / sizeof(kWorkers[0]);

void cleanup_startup(TaskHandle_t (&handles)[kWorkerCount]) {
    ESP_LOGI(kTag,"CLEAN STARTUP");
    // Workers are still waiting for their first notification: no driver is live.
    for (auto handle : handles) {
        if (handle != nullptr) vTaskDelete(handle);
    }
    if (context.imu_frames != nullptr) vQueueDelete(context.imu_frames);
    if (context.attitude_frames != nullptr) vQueueDelete(context.attitude_frames);
    if (context.pid_frames != nullptr) vQueueDelete(context.pid_frames);
    if (context.mixer_commands != nullptr) vQueueDelete(context.mixer_commands);
    if (context.motor_commands != nullptr) vQueueDelete(context.motor_commands);
    context = {};
}
}  // namespace

esp_err_t start_tasks() {
    if (started) return ESP_ERR_INVALID_STATE;

    TaskHandle_t handles[kWorkerCount]{};
    context.imu_frames = xQueueCreate(1, sizeof(ImuFrame));
    context.attitude_frames = xQueueCreate(1, sizeof(AttitudeFrame));
    context.pid_frames = xQueueCreate(1, sizeof(AttitudeFrame));
    context.mixer_commands = xQueueCreate(1, sizeof(MixerCommand));
    context.motor_commands = xQueueCreate(1, sizeof(MotorCommand));
    if (context.imu_frames == nullptr || context.attitude_frames == nullptr ||
        context.pid_frames == nullptr || context.mixer_commands == nullptr || context.motor_commands == nullptr) {
        cleanup_startup(handles);
        return ESP_ERR_NO_MEM;
    }

    for (size_t index = 0; index < kWorkerCount; ++index) {
        const auto& worker = kWorkers[index];
        if (xTaskCreate(worker.entry, worker.name, kStackBytes, &context,
                        worker.priority, &handles[index]) != pdPASS) {
            cleanup_startup(handles);
            return ESP_ERR_NO_MEM;
        }
    }

    started = true;
    for (auto handle : handles) xTaskNotifyGive(handle);
    return ESP_OK;
}

esp_err_t submit_motor_command(const MotorDuty& duty, bool armed) {
    if (!started) return ESP_ERR_INVALID_STATE;

    bool zero_demand = true;
    for (auto value : duty) {
        if (value > kMotorMaxDuty) {
            failsafe_invalid_command();
            // Reject the command and replace any pending output with a stop.
            const MotorCommand stop{};
            xQueueOverwrite(context.motor_commands, &stop);
            return ESP_ERR_INVALID_ARG;
        }
        zero_demand = zero_demand && value == 0;
    }
    const int64_t timestamp = esp_timer_get_time();
    const esp_err_t error = failsafe_accept_command(armed, zero_demand, timestamp);
    if (error != ESP_OK) {
        const MotorCommand stop{};
        xQueueOverwrite(context.motor_commands, &stop);
        return error;
    }
    const MotorCommand command{duty, armed, timestamp};
    return xQueueOverwrite(context.motor_commands, &command) == pdPASS ? ESP_OK : ESP_FAIL;
}

esp_err_t submit_mixer_command(const MixerInput& input, bool armed) {
    if (!started) return ESP_ERR_INVALID_STATE;

    if (!mixer_input_is_valid(input)) {
        failsafe_invalid_command();
        const MixerCommand stop{};
        xQueueOverwrite(context.mixer_commands, &stop);
        return ESP_ERR_INVALID_ARG;
    }
    const int64_t timestamp = esp_timer_get_time();
    const esp_err_t error = failsafe_accept_command(armed, input.throttle == 0, timestamp);
    if (error != ESP_OK) {
        const MixerCommand stop{};
        xQueueOverwrite(context.mixer_commands, &stop);
        return error;
    }
    const MixerCommand command{input, armed, timestamp};
    return xQueueOverwrite(context.mixer_commands, &command) == pdPASS ? ESP_OK : ESP_FAIL;
}

}  // namespace quad
