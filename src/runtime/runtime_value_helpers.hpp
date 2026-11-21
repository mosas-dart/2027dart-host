/**
 * @file    runtime_value_helpers.hpp
 * @brief   定义运行时内部的状态和时间值辅助函数。
 * @details 统一数据源状态的文本表示以及传感器时间元数据的一致性检查。
 */

#ifndef MOSAS_RUNTIME_VALUE_HELPERS_HPP
#define MOSAS_RUNTIME_VALUE_HELPERS_HPP

#include <mosas/runtime/runtime_interfaces.hpp>

#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>

namespace mosas::runtime::detail {

inline std::string format_source_error(const char* source_name,
                                       const char* operation,
                                       const SourceResult& result) {
    std::string message = std::string(source_name) + " " + operation + " " +
                          source_status_name(result.status);
    if (!result.message.empty()) {
        message += ": ";
        message += result.message;
    } else if (result.status == SourceStatus::fatal) {
        message += ": source returned fatal without details";
    }
    return message;
}

inline domain::SensorTime make_monotonic_time(TimestampNs timestamp_ns) {
    domain::SensorTime time{};
    time.monotonic_ns = timestamp_ns;
    time.source_domain = domain::ClockDomain::monotonic;
    return time;
}

/** @brief 保留传入的采集元数据，拒绝不一致或伪装的时间信息。
 * @throws std::invalid_argument 时间戳不匹配或混用仿真与硬件标签时抛出。
 */
inline domain::SensorTime resolve_sensor_time(
    TimestampNs timestamp_ns, const std::optional<domain::SensorTime>& supplied) {
    if (!supplied) return make_monotonic_time(timestamp_ns);
    const auto& time = *supplied;
    if (!time.is_valid() || time.monotonic_ns != timestamp_ns)
        throw std::invalid_argument("sensor timestamp and metadata disagree");
    const bool simulation = time.source == domain::TimestampSource::simulation ||
        time.source_domain == domain::ClockDomain::simulation ||
        time.quality == domain::TimestampQuality::simulation;
    if (simulation && (time.source != domain::TimestampSource::simulation ||
        time.source_domain != domain::ClockDomain::simulation ||
        time.quality != domain::TimestampQuality::simulation ||
        time.source_time_ns != timestamp_ns || time.uncertainty_ns != 0))
        throw std::invalid_argument("simulation time must not claim hardware or host timing");
    return time;
}

/**
 * @brief 构造无效的零过载命令，同时保留状态标志。
 * @param source_time 需要保留的采集元数据。
 * @param generation 当前起飞代际。
 * @param launched 当前起飞状态，与制导有效性无关。
 * @param target_found 当前帧检测结果；故障或跳过检测时为 false。
 * @return 保留传入元数据和状态标志的中性命令。
 */
inline GuidanceCommand make_neutral_command(const domain::SensorTime& source_time,
                                            std::uint64_t generation,
                                            bool launched, bool target_found) {
    GuidanceCommand command{};
    command.generation = generation;
    command.source_time = source_time;
    command.invalid_reason = domain::GuidanceInvalidReason::stale_input;
    command.launched = launched;
    command.target_found = target_found;
    return command;
}

/** @overload
 * @param timestamp_ns 不含采集元数据的命令所使用的主机单调时间戳。
 */
inline GuidanceCommand make_neutral_command(TimestampNs timestamp_ns,
                                            std::uint64_t generation,
                                            bool launched, bool target_found) {
    return make_neutral_command(make_monotonic_time(timestamp_ns), generation,
                                launched, target_found);
}

} // namespace mosas::runtime::detail

#endif // MOSAS_RUNTIME_VALUE_HELPERS_HPP
