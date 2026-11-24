#include <mosas/runtime/frame_timing.hpp>

namespace mosas::runtime {

bool validate_camera_timestamp(TimestampNs timestamp_ns,
                               TimestampNs received_timestamp_ns,
                               TimestampNs previous_timestamp_ns,
                               TimestampNs max_future_ns,
                               TimestampNs max_age_ns) noexcept {
    if (timestamp_ns < 0 || received_timestamp_ns < 0 ||
        max_future_ns < 0 || max_age_ns < 0 ||
        (previous_timestamp_ns >= 0 &&
         timestamp_ns <= previous_timestamp_ns)) {
        return false;
    }
    if (timestamp_ns > received_timestamp_ns &&
        timestamp_ns - received_timestamp_ns > max_future_ns) {
        return false;
    }
    if (received_timestamp_ns > timestamp_ns &&
        received_timestamp_ns - timestamp_ns > max_age_ns) {
        return false;
    }
    return true;
}

}  // namespace mosas::runtime
