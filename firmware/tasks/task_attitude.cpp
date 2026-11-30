#include "attitude_processor.h"
#include "task_context.h"
#include "task_failsafe.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/task.h"

constexpr char kTag[] = "TASK ATTITUDE";

namespace quad {

void task_attitude_init(void* argument) {
    ESP_LOGI(kTag, "INITIALIZE TASK ATTITUDE\n");
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    const auto& context = *static_cast<TaskContext*>(argument);
    AttitudeProcessor processor;
    while (true) {
        ImuFrame input{};
        const bool received = xQueueReceive(context.imu_frames, &input,
                                            pdMS_TO_TICKS(100)) == pdTRUE;
        const auto& output = received ? processor.process(input, esp_timer_get_time())
                                      : processor.invalidate();
        failsafe_update_attitude(output);
        xQueueOverwrite(context.attitude_frames, &output);
        xQueueOverwrite(context.pid_frames, &output);
    }
}

}  // namespace quad
