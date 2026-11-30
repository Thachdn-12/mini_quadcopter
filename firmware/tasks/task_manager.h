#pragma once

#include "esp_err.h"

namespace quad {

// Call from app_main before submitting commands. Starts each worker once.
// Success means tasks were created; peripheral initialization happens in workers.
esp_err_t start_tasks();

}  // namespace quad
