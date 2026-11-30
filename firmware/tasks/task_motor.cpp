#include "task_motor.h"
#include "task_context.h"
#include "task_failsafe.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/task.h"
#include "motor_pwm.h"

constexpr char kTag[] = "TASK MOTOR";

namespace quad {
namespace {
void run_motor(TaskContext& context) {
    ESP_LOGI(kTag, "RUN TASK MOTOR");
    MotorPwm motor;
    esp_err_t error = motor.init();
    failsafe_update_motor(error);
    if (error != ESP_OK) {
        ESP_LOGE(kTag, "PWM init failed: %s", esp_err_to_name(error));
        return;
    }
    ESP_LOGI(kTag, "PWM ready: GPIO3/4/5/10, 20 kHz, 10-bit; disarmed");
    MotorCommand latest{};
    bool running = false;
    while (true) {
        MotorCommand incoming{};
        const bool received = xQueueReceive(context.motor_commands, &incoming,
                                            pdMS_TO_TICKS(10)) == pdTRUE;
        if (received) latest = incoming;
        failsafe_update_motor(ESP_OK);
        if (failsafe_motor_command_allowed(latest)) {
            if (!received) continue;
            error = motor.write(latest.duty);
            running = true;
        } else {
            if (!running) continue;
            error = motor.stop();
            running = false;
        }
        if (error != ESP_OK) {
            failsafe_update_motor(error);
            ESP_LOGE(kTag, "PWM update failed: %s; motor task stopping", esp_err_to_name(error));
            return;
        }
    }
}
}  // namespace

void task_motor_init(void* context) {
    ESP_LOGI(kTag, "INITIALIZE TASK MOTOR");
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    run_motor(*static_cast<TaskContext*>(context));
    // Destruction attempts to stop every configured channel before task deletion.
    vTaskDelete(nullptr);
}

}  // namespace quad
