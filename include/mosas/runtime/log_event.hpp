/**
 * @file    log_event.hpp
 * @brief   定义运行时信息日志事件。
 * @details 为异步日志记录器提供事件类别和可入队的事件数据。
 */

#ifndef MOSAS_RUNTIME_LOG_EVENT_HPP
#define MOSAS_RUNTIME_LOG_EVENT_HPP

#include <array>
#include <cstdint>

namespace mosas::runtime {

enum class RuntimeLogEventKind {
    guidance_command,
    diagnostic,
    text,
};

// 生产者与异步日志适配器共享的固定大小载荷。
struct RuntimeLogEvent {
    RuntimeLogEventKind kind = RuntimeLogEventKind::diagnostic;
    std::int64_t timestamp_ns = -1;
    std::uint64_t count = 0;
    double value0 = 0.0;
    double value1 = 0.0;
    double value2 = 0.0;
    std::array<char, 192> text{};
};

}  // namespace mosas::runtime

#endif  // MOSAS_RUNTIME_LOG_EVENT_HPP
