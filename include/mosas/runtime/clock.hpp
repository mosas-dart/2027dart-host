/**
 * @file    clock.hpp
 * @brief   声明运行时的系统时钟和时间辅助接口。
 * @details 提供纳秒时间戳类型，以及单调时钟和实时时钟读取接口。
 */

#ifndef MOSAS_RUNTIME_CLOCK_HPP
#define MOSAS_RUNTIME_CLOCK_HPP

#include <mosas/ports/clock.hpp>

#include <cstdint>
#include <optional>

namespace mosas::runtime {

/** @brief 纳秒时间戳；时间原点由所属时钟域决定。 */
using TimestampNs = std::int64_t;

/**
 * @brief 读取主机单调时间，适用于超时判断和时间间隔测量。
 * @return 非负纳秒读数；读取失败、读数非法或溢出时为 -1。
 * @note 不受系统时间跳变影响，不可与实时时钟读数直接比较。
 */
TimestampNs monotonic_timestamp_ns() noexcept;

/**
 * @brief 读取自 Unix 纪元起的系统实时时间。
 * @return 非负纳秒时间戳；读取失败、读数非法或溢出时为 -1。
 * @note 可能因系统校时而跳变，不用于控制超时判断。
 */
TimestampNs realtime_timestamp_ns() noexcept;

/**
 * @brief 将秒和微秒分量转换为纳秒，不改变时间原点或时钟域。
 * @param seconds 非负秒数。
 * @param microseconds 秒内微秒分量，范围 [0, 1'000'000)。
 * @return 换算后的纳秒值；参数非法或结果溢出时为 std::nullopt。
 */
std::optional<TimestampNs> timeval_to_nanoseconds(
    std::int64_t seconds, std::int64_t microseconds) noexcept;

/** @brief 可注入运行时的主机单调时钟实现。 */
class SystemMonotonicClock final : public ports::IMonotonicClock {
public:
    /** @brief 读取主机单调时间。 @return 非负纳秒读数；失败时为 -1。 */
    TimestampNs now_ns() const noexcept override;

    /** @brief 标识读数所属时钟域。 @return 主机单调时钟域。 */
    domain::ClockDomain clock_domain() const noexcept override {
        return domain::ClockDomain::monotonic;
    }
};

}  // namespace mosas::runtime

#endif  // MOSAS_RUNTIME_CLOCK_HPP
