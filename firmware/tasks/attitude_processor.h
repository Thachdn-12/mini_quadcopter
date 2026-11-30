#pragma once

#include "attitude_estimator.h"
#include "task_messages.h"

namespace quad {

// Handles dropped messages and sensor faults independently of FreeRTOS scheduling.
class AttitudeProcessor {
public:
    const AttitudeFrame& process(const ImuFrame& frame, int64_t now_us);
    const AttitudeFrame& invalidate();

private:
    AttitudeEstimator estimator_;
    AttitudeFrame output_{};
    uint32_t last_sample_count_ = 0;
    uint32_t last_error_count_ = 0;
};

}  // namespace quad
