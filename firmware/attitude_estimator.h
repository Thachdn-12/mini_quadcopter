#pragma once

#include "imu_types.h"

namespace quad {

// Bench complementary filter in sensor axes. Not a full 3D flight estimator.
class AttitudeEstimator {
public:
    void reset();
    // Rejects invalid data/timing, reseeds after a gap >100 ms.
    bool update(const ImuSample& sample);
    float roll_deg() const { return roll_deg_; }
    float pitch_deg() const { return pitch_deg_; }

private:
    float roll_deg_ = 0;
    float pitch_deg_ = 0;
    int64_t last_timestamp_us_ = 0;
    bool initialized_ = false;
};

}  // namespace quad
