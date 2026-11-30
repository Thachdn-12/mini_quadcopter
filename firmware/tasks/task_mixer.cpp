#include "task_mixer.h"

#include "task_context.h"
#include "task_motor.h"

#include "esp_timer.h"
#include "freertos/task.h"
#include "esp_log.h"

constexpr char kTag[] = "TASK MIXER";

namespace quad {

void task_mixer_init(void* argument) {
    ESP_LOGI(kTag, "INITIALIZE TASK MIXER");
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    const auto& context = *static_cast<TaskContext*>(argument);
    while (true) {
        MixerCommand command{};
        if (xQueueReceive(context.mixer_commands, &command, portMAX_DELAY) != pdTRUE) continue;

        MotorCommand output{};
        if (command.armed &&
            mix_motors(command.input, output.duty) == ESP_OK) {
            output.armed = true;
            output.timestamp_us = command.timestamp_us;
            output.expires_us = command.expires_us;
            if (!motor_command_is_active(output, esp_timer_get_time())) output = {};
        }
        // Forward once per input. Never refresh an old demand's timestamp.
        // task_motor independently stops output when this command expires.
        xQueueOverwrite(context.motor_commands, &output);
    }
}

}  // namespace quad
