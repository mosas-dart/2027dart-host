/**
 * @file acquisition_sequence.hpp
 * @brief 展开设备的 32 位采集序号，不建立主机采样时钟。
 */
#ifndef MOSAS_DOMAIN_ACQUISITION_SEQUENCE_HPP
#define MOSAS_DOMAIN_ACQUISITION_SEQUENCE_HPP
#include <cstdint>
#include <optional>
namespace mosas::domain {
/** @brief 单写者计数展开器；重复、倒退和半序号空间以上的跳变无效。 */
class AcquisitionSequence final {
public:
    /** @brief 清除当前采集分段。 */
    void reset() noexcept { initialized_ = false; unwrapped_ = 0; }
    /** @param raw 原始设备计数。 @return 若接受本次计数将展开的槽位；顺序无效时为空，不修改状态。 */
    std::optional<std::uint64_t> peek(std::uint32_t raw) const noexcept {
        if (!initialized_) return unwrapped_;
        const std::uint32_t delta = raw - previous_;
        if (delta == 0 || delta >= 0x80000000u || unwrapped_ > UINT64_MAX - delta) return std::nullopt;
        return unwrapped_ + delta;
    }
    /** @param raw 原始设备计数。 @return 从首个设备计数起展开的槽位；顺序无效时为空。 */
    std::optional<std::uint64_t> push(std::uint32_t raw) noexcept {
        const auto next = peek(raw);
        if (!next) return std::nullopt;
        initialized_ = true;
        previous_ = raw;
        unwrapped_ = *next;
        return unwrapped_;
    }
private:
    bool initialized_ = false;
    std::uint32_t previous_ = 0;
    std::uint64_t unwrapped_ = 0;
};
} // namespace mosas::domain
#endif
