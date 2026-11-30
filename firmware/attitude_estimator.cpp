#include "attitude_estimator.h"

#include <cmath>

namespace quad {
namespace {
constexpr float kRadToDeg = 57.295779513f;
float wrap_degrees(float angle) { return std::remainder(angle, 360.0f); }
}

void AttitudeEstimator::reset() {
    roll_deg_ = pitch_deg_ = 0;
    last_timestamp_us_ = 0;
    initialized_ = false;
}

bool AttitudeEstimator::update(const ImuSample& sample) {
    const auto& a = sample.accel_g;
    const auto& g = sample.gyro_dps;
    if (!std::isfinite(a.x) || !std::isfinite(a.y) || !std::isfinite(a.z) ||
        !std::isfinite(g.x) || !std::isfinite(g.y) || !std::isfinite(g.z) ||
        sample.timestamp_us <= 0 ||
        (initialized_ && sample.timestamp_us <= last_timestamp_us_)) return false;

    const float norm = std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z);
    const bool gravity_valid = std::isfinite(norm) && norm >= 0.8f && norm <= 1.2f;
    const float accel_roll = std::atan2(a.y, a.z) * kRadToDeg;
    const float accel_pitch = std::atan2(-a.x, std::hypot(a.y, a.z)) * kRadToDeg;
    if (!initialized_ || sample.timestamp_us - last_timestamp_us_ > 100000) {
        // Never integrate a long sensor outage as one angular-rate sample.
        initialized_ = false;
        if (!gravity_valid) return false;
        roll_deg_ = accel_roll;
        pitch_deg_ = accel_pitch;
        initialized_ = true;
    } else {
        const float dt = static_cast<float>(sample.timestamp_us - last_timestamp_us_) * 1e-6f;
        roll_deg_ = wrap_degrees(roll_deg_ + g.x * dt);
        pitch_deg_ = wrap_degrees(pitch_deg_ + g.y * dt);
        if (gravity_valid) {
            constexpr float kTimeConstantSeconds = 0.5f;
            const float correction = dt / (kTimeConstantSeconds + dt);
            roll_deg_ = wrap_degrees(roll_deg_ + correction * wrap_degrees(accel_roll - roll_deg_));
            pitch_deg_ = wrap_degrees(pitch_deg_ + correction * wrap_degrees(accel_pitch - pitch_deg_));
        }
    }
    last_timestamp_us_ = sample.timestamp_us;
    return true;
}

}  // namespace quad
