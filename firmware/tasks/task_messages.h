#pragma once

#include "esp_err.h"
#include "imu_types.h"

namespace quad {

constexpr int64_t kSampleMaxAgeUs = 100000;

enum class ImuState { Initializing, Calibrating, Streaming, Fault };

// Value types copied through queues. Counters survive overwritten messages.
struct ImuFrame {
    ImuState state = ImuState::Initializing;
    esp_err_t error = ESP_OK;
    ImuSample sample{};
    ImuBias bias{};
    uint32_t sample_count = 0;
    uint32_t read_error_count = 0;
};

struct AttitudeFrame {
    ImuFrame imu{};
    float roll_deg = 0;
    float pitch_deg = 0;
    uint32_t skipped_samples = 0;
    bool valid = false;
};

inline bool sample_is_fresh(const ImuSample& sample, int64_t now_us) {
    return sample.timestamp_us > 0 && now_us >= sample.timestamp_us &&
           now_us - sample.timestamp_us <= kSampleMaxAgeUs;
}

}  // namespace quad
