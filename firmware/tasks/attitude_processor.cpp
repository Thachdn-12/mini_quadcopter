#include "attitude_processor.h"

namespace quad {

const AttitudeFrame& AttitudeProcessor::invalidate() {
    estimator_.reset();
    output_.valid = false;
    output_.roll_deg = output_.pitch_deg = 0;
    return output_;
}

const AttitudeFrame& AttitudeProcessor::process(const ImuFrame& frame, int64_t now_us) {
    output_.imu = frame;
    const uint32_t received = frame.sample_count - last_sample_count_;
    if (received > 1) output_.skipped_samples += received - 1;
    last_sample_count_ = frame.sample_count;
    if (frame.read_error_count != last_error_count_) {
        // A later successful sample may overwrite the error message in the mailbox.
        estimator_.reset();
        last_error_count_ = frame.read_error_count;
    }
    if (frame.state != ImuState::Streaming || frame.error != ESP_OK ||
        !sample_is_fresh(frame.sample, now_us)) return invalidate();

    if (!estimator_.update(frame.sample)) return invalidate();
    output_.valid = true;
    output_.roll_deg = estimator_.roll_deg();
    output_.pitch_deg = estimator_.pitch_deg();
    return output_;
}

}  // namespace quad
