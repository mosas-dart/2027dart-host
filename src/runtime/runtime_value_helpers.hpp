/**
 * @file    runtime_value_helpers.hpp
 * @brief   定义运行时内部的状态和时间值辅助函数。
 * @details 格式化数据源错误，并用明确来源时间构造中性命令。
 */

#ifndef MOSAS_RUNTIME_VALUE_HELPERS_HPP
#define MOSAS_RUNTIME_VALUE_HELPERS_HPP

#include <mosas/runtime/runtime_interfaces.hpp>

#include <cstdint>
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

} // namespace mosas::runtime::detail

#endif // MOSAS_RUNTIME_VALUE_HELPERS_HPP
