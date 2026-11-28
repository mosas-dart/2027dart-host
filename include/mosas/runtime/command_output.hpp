/**
 * @file    command_output.hpp
 * @brief   声明运行时命令输出处理器与发送凭据。
 * @details 连接映射端口与输出端，保存发送状态快照供观测方查询。
 */

#ifndef MOSAS_RUNTIME_COMMAND_OUTPUT_HPP
#define MOSAS_RUNTIME_COMMAND_OUTPUT_HPP

#include <mosas/ports/command_output_mapper.hpp>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <vector>

namespace mosas::runtime {

/**
 * @brief 单个来源请求的首次实际输出凭据。
 * @note 共享给观测 worker，不保存后续重发结果。
 */
class CommandEmissionReceipt final {
public:
    /**
     * @brief 获取可独立持有的共享结果 future。
     * @return 首次匹配输出的 future；请求被跳过或重置时，结果为 std::nullopt。
     */
    std::shared_future<std::optional<domain::CommandEmissionSnapshot>>
    result() const noexcept {
        return result_;
    }

    /**
     * @brief 获取观测 worker 的等待截止时刻，不影响控制请求有效期。
     * @return 基于单调时钟的观测等待截止时刻。
     */
    std::chrono::steady_clock::time_point deadline() const noexcept {
        return deadline_;
    }

    /**
     * @return 空回执的实际原因，区分被更新请求覆盖与会话/代际重置。
     * @pre result() 已就绪且为空；future 的就绪同步保证原因在读取前已发布。
     */
    domain::GuidanceInvalidReason missing_reason() const noexcept {
        return missing_reason_;
    }

private:
    friend class CommandOutputProcessor;

    CommandEmissionReceipt(const domain::GuidanceCommand& request,
                           std::chrono::steady_clock::duration maximum_wait)
        : request_(request),
          result_(completion_.get_future().share()),
          deadline_(std::chrono::steady_clock::now() + maximum_wait) {}

    domain::GuidanceCommand request_;
    std::promise<std::optional<domain::CommandEmissionSnapshot>> completion_;
    std::shared_future<std::optional<domain::CommandEmissionSnapshot>> result_;
    std::chrono::steady_clock::time_point deadline_;
    domain::GuidanceInvalidReason missing_reason_ = domain::GuidanceInvalidReason::output_not_submitted;
};

/**
 * @brief 输出端必需的映射、状态和时钟依赖。
 * @note 仅在启动前绑定，状态源生命周期须覆盖输出线程。
 */
struct CommandOutputBinding {
    std::unique_ptr<ports::ICommandOutputMapper> mapper;

    std::function<std::optional<domain::FlightStateSnapshot>()> latest_state;
    std::function<std::int64_t()> now_ns;
    std::function<bool()> output_enabled;
};

/**
 * @brief 所有输出适配器共享的上下文采集与诊断处理器。
 * @note 不执行 I/O，也不保存重发请求。
 */
class CommandOutputProcessor {
public:
    /**
     * @brief 绑定输出依赖并重置运行状态。
     * @param binding 完整的映射、状态和时钟依赖。
     * @return 依赖完整且合法时为 true。
     * @note 运行中不得重新绑定。
     */
    bool bind(CommandOutputBinding binding);

    /**
     * @brief 查询输出依赖是否已绑定。
     * @return 已绑定完整依赖时为 true。
     */
    bool configured() const noexcept;

    /**
     * @brief 为新一轮运行清空触发状态、快照及尝试编号，保留绑定。
     * @note 未完成凭据以空结果结束。调用方须保证旧输出已结束且新输出尚未开始；
     *       允许重复使用同一个 generation。
     */
    void reset() noexcept;

    /**
     * @brief 切代时清空触发状态及快照，将未完成凭据置为空。
     * @note 不重用本次运行的尝试编号；必须在输出端发送屏障内调用，
     *       排除 prepare()/complete() 在途尝试。
     */
    void invalidate() noexcept;

    /**
     * @brief 采集本次输出上下文并执行命令映射。
     * @param request 最新弹道请求。
     * @param active_generation 发送屏障内的当前代际。
     * @param overload_step_g 输出过载量化步长；0 保留连续值，串口传入协议步长。
     * @return 本次映射尝试；最终命令与诊断采用相同精度，不代表输出已成功。
     */
    domain::CommandEmissionSnapshot prepare(
        const domain::GuidanceCommand& request, std::uint64_t active_generation,
        double overload_step_g = 0.0) noexcept;

    /**
     * @brief 在提交前登记同帧输出凭据，不等待发送，也不重算控制。
     * @param request 即将提交的来源请求。
     * @param maximum_wait 观测延后的时间上限；同步输出使用零等待。
     * @return 由处理帧持有的凭据；处理器只保留弱引用，丢帧不积压历史。
     */
    std::shared_ptr<CommandEmissionReceipt> track_emission(
        const domain::GuidanceCommand& request,
        std::chrono::steady_clock::duration maximum_wait);

    /**
     * @brief 发布快照并完成同帧凭据，跳过的旧来源置为空。
     * @param snapshot 已完成的映射尝试。
     * @param disposition 实际 I/O 或排队处置。
     * @note 不改变请求有效期。
     */
    void complete(domain::CommandEmissionSnapshot snapshot,
                  domain::CommandEmissionDisposition disposition) noexcept;

    /**
     * @brief 读取最近完成的输出尝试，不推进时钟或重算控制。
     * @return 最近完成的输出快照；没有可用快照时为 std::nullopt。
     */
    std::optional<domain::CommandEmissionSnapshot> latest_emission() const noexcept;

private:
    CommandOutputBinding binding_;
    std::atomic<std::uint64_t> next_attempt_{0};
    mutable std::mutex mutex_;
    std::optional<domain::CommandEmissionSnapshot> latest_;
    std::vector<std::weak_ptr<CommandEmissionReceipt>> pending_emissions_;
};

}  // namespace mosas::runtime

#endif  // MOSAS_RUNTIME_COMMAND_OUTPUT_HPP
