/**
 * @file    launch_generation_coordinator.hpp
 * @brief   定义运行时代际切换协调器。
 * @details 同步代际更新与命令输出端的有效代际状态。
 */

#ifndef MOSAS_RUNTIME_LAUNCH_GENERATION_COORDINATOR_HPP
#define MOSAS_RUNTIME_LAUNCH_GENERATION_COORDINATOR_HPP

#include <mosas/runtime/runtime_interfaces.hpp>

#include <atomic>
#include <cstdint>
#include <mutex>
#include <utility>

namespace mosas::runtime {

class LaunchGenerationCoordinator final {
public:
    std::uint64_t current() const noexcept {
        return generation_.load(std::memory_order_acquire);
    }

    void reset(CommandSink& command_sink,
               std::uint64_t generation = 0) {
        std::lock_guard<std::mutex> lock(mutex_);
        command_sink.set_active_generation(generation);
        generation_.store(generation, std::memory_order_release);
    }

    /**
     * @brief 当前轮保存完成后切入下一代，并等待旧代在途输出结束。
     * @param command_sink 持有实际发送屏障的输出端。
     * @param completed_generation 已共同保存成功的代际。
     * @return 该通知仍属于当前代并完成切换时为 true；旧通知不重复切代。
     */
    bool advance(CommandSink& command_sink, std::uint64_t completed_generation) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (generation_.load(std::memory_order_relaxed) != completed_generation) return false;
        const auto next = completed_generation + 1;
        command_sink.set_active_generation(next);
        generation_.store(next, std::memory_order_release);
        return true;
    }

    template <typename Function>
    decltype(auto) with_generation(Function&& function) {
        std::lock_guard<std::mutex> lock(mutex_);
        return std::forward<Function>(function)(
            generation_.load(std::memory_order_relaxed));
    }

private:
    mutable std::mutex mutex_;
    std::atomic<std::uint64_t> generation_{0};
};

}  // namespace mosas::runtime

#endif  // MOSAS_RUNTIME_LAUNCH_GENERATION_COORDINATOR_HPP
