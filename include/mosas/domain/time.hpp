/**
 * @file    time.hpp
 * @brief   定义传感器时间及其元数据。
 * @details 用时钟域、时间来源和质量标记区分不同来源的时间戳。
 */

#ifndef MOSAS_DOMAIN_TIME_HPP
#define MOSAS_DOMAIN_TIME_HPP

#include <cstdint>

namespace mosas::domain {

enum class ClockDomain { unknown, monotonic, realtime, device, simulation };
enum class TimestampSource {
    unknown,
    camera_sdk_capture,
    host_callback_receive,
    imu_uart_receive_estimate,
    sequence_fixed_period,
    hardware_sync,
    simulation,
};
enum class TimestampQuality {
    unknown,
    estimated,
    calibrated,
    hardware_synchronized,
    simulation,
};

struct SensorTime {
    std::int64_t monotonic_ns = -1;
    std::int64_t source_time_ns = -1;
    std::int64_t uncertainty_ns = -1;
    ClockDomain source_domain = ClockDomain::unknown;
    TimestampSource source = TimestampSource::unknown;
    TimestampQuality quality = TimestampQuality::unknown;

    bool is_valid() const noexcept { return monotonic_ns >= 0; }
};

/** @brief 未经转换的会话本地仿真采集时间，不代表硬件同步。
 * @param timestamp_ns 仿真纳秒时间；负值仍视为无效。
 * @return 显式标记为仿真来源、时钟域及质量的元数据，转换不确定度为零。
 */
inline SensorTime make_simulation_time(std::int64_t timestamp_ns) noexcept {
    return {timestamp_ns, timestamp_ns, 0, ClockDomain::simulation,
            TimestampSource::simulation, TimestampQuality::simulation};
}

}  // namespace mosas::domain

#endif  // MOSAS_DOMAIN_TIME_HPP
