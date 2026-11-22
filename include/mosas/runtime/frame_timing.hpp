/**
 * @file    frame_timing.hpp
 * @brief   定义相机时间戳的来源、时钟域和映射接口。
 * @details 区分相机时间与主机时间，供采集端解释帧时间。
 */

#ifndef MOSAS_RUNTIME_FRAME_TIMING_HPP
#define MOSAS_RUNTIME_FRAME_TIMING_HPP

#include <mosas/runtime/clock.hpp>

#include <cstdint>
#include <optional>

namespace mosas::runtime {

enum class CameraTimestampDomain {
    unknown,
    monotonic,
    realtime,
};

enum class CameraTimestampSource {
    unknown,
    sdk_monotonic,
    sdk_realtime_converted,
    simulation,
    hardware_sync,
};

struct CameraClockMapping {
    TimestampNs realtime_now_ns = -1;
    TimestampNs monotonic_now_ns = -1;
};

/** @brief 应用固定相机时间补偿，不允许回绕、钳位或负时间戳。
 * @param timestamp_ns 非负且未经补偿的单调时间戳。
 * @param bias_ns 有符号的固定补偿量，仅应用一次。
 * @return 补偿后的时间戳；输入时间无效或结果无法表示时返回空值。
 */
std::optional<TimestampNs> apply_camera_timestamp_bias(TimestampNs timestamp_ns,
                                                     TimestampNs bias_ns) noexcept;

/** @brief 将 SDK 的 timeval 转换到相机补偿后的单调时钟域。
 * @param seconds SDK 时间戳的秒部分。 @param microseconds SDK 时间戳的小数微秒部分。
 * @param domain 显式指定的 SDK 时钟域。 @param mapping 实时时钟到单调时钟的映射。
 * @param bias_ns 固定补偿量；为零时获取未补偿的 SDK 原始时间。
 * @return 转换后的非负时间戳；时间、时钟域或算术运算无效时返回空值。
 */
std::optional<TimestampNs> convert_camera_timeval(
    std::int64_t seconds, std::int64_t microseconds,
    CameraTimestampDomain domain, const CameraClockMapping& mapping,
    TimestampNs bias_ns) noexcept;

/** @brief 以主机原始且未补偿的接收时间校验已发布的采集时间。
 * @param timestamp_ns 已发布的采集时间，包含相机时间补偿。
 * @param received_timestamp_ns 主机原始回调时间；不得平移此安全边界。
 * @param previous_timestamp_ns 上一次采集时间；不可用时为负值。
 * @param max_future_ns 允许的最大未来超前量。 @param max_age_ns 允许的最大数据年龄。
 * @return 时间戳非负、递增且同时满足两项配置边界时返回 true。
 */
bool validate_camera_timestamp(TimestampNs timestamp_ns,
                               TimestampNs received_timestamp_ns,
                               TimestampNs previous_timestamp_ns,
                               TimestampNs max_future_ns,
                               TimestampNs max_age_ns) noexcept;

}  // namespace mosas::runtime

#endif  // MOSAS_RUNTIME_FRAME_TIMING_HPP
