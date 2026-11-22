#include <mosas/adapters/host_adapters.hpp>
#include "command_adapter.hpp"
#include <serial_package/serial_protocol.hpp>

#include <array>
#include <chrono>
#include <cstdint>
#include <utility>

namespace mosas::app {

SerialCommandSink::SerialCommandSink(
    std::shared_ptr<serial_package::SerialPort> port,
    const CommandAppConfig& config, std::ostream& output)
    : port_(std::move(port)), config_(config), output_(&output) {}

SerialCommandSink::~SerialCommandSink() { stop(); }

bool SerialCommandSink::start() {
    if (!command_output_.configured()) {
        return fail("输出映射依赖未绑定");
    }
    if (port_ == nullptr) {
        return fail("串口对象为空");
    }
    if (!port_->is_open()) {
        return fail("串口未打开");
    }
    if (config_.send_rate_hz <= 0 || config_.send_rate_hz > 1000 ||
        config_.command_timeout_ms <= 0) {
        return fail("串口周期发送参数无效");
    }
    std::unique_lock<std::mutex> lock(mutex_);
    if (worker_.joinable()) {
        return true;
    }
    last_error_.clear();
    mailbox_.reset();
    command_output_.reset();
    stop_requested_.store(false, std::memory_order_release);
    cancel_requested_.store(false, std::memory_order_release);
    running_.store(true, std::memory_order_release);
    try {
        worker_ = std::thread(&SerialCommandSink::worker_loop, this);
    } catch (...) {
        running_.store(false, std::memory_order_release);
        lock.unlock();
        return fail("启动异步串口发送线程失败");
    }
    return true;
}

bool SerialCommandSink::try_submit(
    const runtime::GuidanceCommand& command) noexcept {
    if (!running_.load(std::memory_order_acquire) ||
        cancel_requested_.load(std::memory_order_acquire) ||
        command.generation !=
            active_generation_.load(std::memory_order_acquire)) {
        return false;
    }
    if (!mailbox_.try_publish({command, std::chrono::steady_clock::now()})) {
        return false;
    }
    submitted_count_.fetch_add(1, std::memory_order_relaxed);
    return true;
}

std::shared_ptr<runtime::CommandEmissionReceipt> SerialCommandSink::track_emission(
    const runtime::GuidanceCommand& command) {
    const auto period =
        std::chrono::nanoseconds(1'000'000'000 / config_.send_rate_hz);
    // 提交可能撞上旧帧的在途写入；为旧写入和本次写入各留一个写超时。
    const auto write_timeout =
        std::chrono::milliseconds(port_->config().write_timeout_ms);
    return command_output_.track_emission(command, period + 2 * write_timeout);
}

void SerialCommandSink::set_active_generation(
    std::uint64_t generation) noexcept {
    // 与串口写入共用屏障，返回后旧周期的在途写入也已结束。
    std::lock_guard<std::mutex> lock(send_mutex_);
    active_generation_.store(generation, std::memory_order_release);
    command_output_.invalidate();
}

void SerialCommandSink::cancel() noexcept {
    {
        std::lock_guard<std::mutex> lock(wait_mutex_);
        cancel_requested_.store(true, std::memory_order_release);
    }
    wait_condition_.notify_all();
}

void SerialCommandSink::stop() noexcept {
    {
        std::lock_guard<std::mutex> lock(wait_mutex_);
        cancel_requested_.store(true, std::memory_order_release);
        stop_requested_.store(true, std::memory_order_release);
    }
    mailbox_.close();
    wait_condition_.notify_all();
    if (worker_.joinable()) {
        worker_.join();
    }
    running_.store(false, std::memory_order_release);
}

runtime::CommandSink::Diagnostics SerialCommandSink::diagnostics() const noexcept {
    return {true, submitted_count_.load(std::memory_order_relaxed),
            mailbox_.dropped_count(),
            send_failure_count_.load(std::memory_order_relaxed)};
}

void SerialCommandSink::worker_loop() noexcept {
    using Clock = std::chrono::steady_clock;
    const auto period =
        std::chrono::nanoseconds(1'000'000'000 / config_.send_rate_hz);
    const auto command_timeout =
        std::chrono::milliseconds(config_.command_timeout_ms);
    constexpr double overload_step_g = 1.0 / serial_package::kControlOverloadScale;
    auto next_send_at = Clock::now();
    PendingCommand latest{};
    const auto cancelled = [this] {
        return stop_requested_.load(std::memory_order_acquire) ||
               cancel_requested_.load(std::memory_order_acquire);
    };

    while (true) {
        {
            std::unique_lock<std::mutex> lock(wait_mutex_);
            if (wait_condition_.wait_until(lock, next_send_at, cancelled)) {
                return;
            }
        }
        {
            // 切代必须等待映射、写入和凭据发布全部完成，避免发布旧代际结果。
            std::lock_guard<std::mutex> send_lock(send_mutex_);
            if (cancelled()) {
                return;
            }
            const auto generation =
                active_generation_.load(std::memory_order_acquire);
            if (latest.command.generation != generation) {
                latest = {};
                latest.command.generation = generation;
            }
            PendingCommand pending{};
            if (mailbox_.try_consume(&pending) &&
                pending.command.generation == generation) {
                latest = pending;
            }

            // 周期重发不刷新提交时间；从未收到命令时也按过期处理。
            const bool expired =
                latest.submitted_at == Clock::time_point{} ||
                Clock::now() - latest.submitted_at >= command_timeout;
            auto attempt = command_output_.prepare(
                latest.command, generation, expired, overload_step_g);
            if (cancelled()) {
                return;
            }

            const bool written = send_command(attempt.mapping.command);
            const auto disposition =
                written ? domain::CommandEmissionDisposition::serial_written
                        : domain::CommandEmissionDisposition::io_rejected;
            command_output_.complete(std::move(attempt), disposition);
        }

        next_send_at += period;
        const auto now = Clock::now();
        if (next_send_at <= now) {
            // 维持周期相位，跳过已错过的时隙，不在阻塞恢复后突发补发。
            const auto missed_periods = (now - next_send_at) / period + 1;
            next_send_at += period * missed_periods;
        }
    }
}

bool SerialCommandSink::send_command(
    const domain::MappedGuidanceCommand& command) noexcept {
    std::array<std::uint8_t, serial_package::kControlFrameSize> frame{};
    std::string error;
    const auto values = detail::make_control_frame_values(command);
    if (!serial_package::encode_control_frame(values, &frame, &error) ||
        !port_->write_all(frame.data(), frame.size())) {
        send_failure_count_.fetch_add(1, std::memory_order_relaxed);
        const std::string port_error = port_->last_error();
        if (error.empty()) {
            error = port_error;
        }
        if (error.empty()) {
            error = "控制帧发送失败";
        }
        fail(error);
        return false;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    last_error_.clear();
    return true;
}

bool SerialCommandSink::fail(const std::string& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    last_error_ = message;
    if (output_ != nullptr) {
        *output_ << "[串口发送失败] " << message << '\n';
    }
    return false;
}

std::string SerialCommandSink::last_error() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return last_error_;
}

}  // mosas::app 命名空间结束
