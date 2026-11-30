#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

namespace quad {

// Internal worker context. Queues contain copied messages and have length one.
// Owned by task_manager for the lifetime of the running application.
struct TaskContext {
    QueueHandle_t imu_frames = nullptr;
    QueueHandle_t attitude_frames = nullptr;
    QueueHandle_t pid_frames = nullptr;
    QueueHandle_t mixer_commands = nullptr;
    QueueHandle_t motor_commands = nullptr;
};

void task_mpu6050_init(void* context);
void task_failsafe_init(void* context);
void task_motor_init(void* context);
void task_mixer_init(void* context);
void task_attitude_init(void* context);
void task_telemetry_init(void* context);
void task_network_init(void* context);
void task_pid_init(void* context);

}  // namespace quad
