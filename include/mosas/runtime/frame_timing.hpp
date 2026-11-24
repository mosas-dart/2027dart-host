/** @file frame_timing.hpp @brief 对齐后的相机时间有效性检查。 */
#ifndef MOSAS_RUNTIME_FRAME_TIMING_HPP
#define MOSAS_RUNTIME_FRAME_TIMING_HPP
#include <mosas/runtime/clock.hpp>
namespace mosas::runtime {
/**
 * @brief 检查对齐时间的递增性及相对当前注入时钟的帧龄。
 * @param timestamp_ns 对齐后的曝光中点时间。
 * @param received_timestamp_ns 同域的当前时间，不是 SDK 原始时间。
 * @param previous_timestamp_ns 上次输出时间；负数表示尚无输出。
 * @param max_future_ns 允许的超前量。 @param max_age_ns 允许的最大年龄。
 * @return 输入时间和差值均满足约束时为 true。
 */
bool validate_camera_timestamp(TimestampNs timestamp_ns,
                               TimestampNs received_timestamp_ns,
                               TimestampNs previous_timestamp_ns,
                               TimestampNs max_future_ns,
                               TimestampNs max_age_ns) noexcept;
} // namespace mosas::runtime
#endif
