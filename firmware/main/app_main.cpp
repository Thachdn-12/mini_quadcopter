#include "tasks/task_manager.h"

#include "esp_log.h"

extern "C" void app_main() {
    const esp_err_t error = quad::start_tasks();
    if (error != ESP_OK) {
        ESP_LOGE("app", "Task startup failed: %s", esp_err_to_name(error));
    }
}
